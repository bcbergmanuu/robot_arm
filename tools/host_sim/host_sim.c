/* host_sim.c - runs the firmware's own test sequences (main/joint_seq.c, main/joint_ctrl.c and the
 * real pid_ctrl) on a PC against a simulated motor, and prints exactly what the ESP32 prints.
 *
 *   ./host_sim ident   > ident.txt && python ../fit_plant.py ident.txt
 *   ./host_sim control > moves.txt && python ../plot_moves.py moves.txt
 *
 * Settings start from main/joint_config.h. Options change the simulated motor and the controller
 * separately, so you can preview new gains, or see what a wrong model or a fault does:
 *   motor:      --K= --tau= --theta= (dead time, s) --fric= --bias= (constant load, ticks) --noise=
 *   controller: --model-K= --model-tau= --wc= --kp-pos= --u-fric= --vel-tf=
 *   moves:      --dist= --vmax= --amax= --repeats=
 *   faults:     --sign-flip (encoder counts the wrong way) --stall-ms=T (joint blocked from T)
 *               --encoder-dead-ms=T (count stops changing at T, the motor still turns)
 *               --adc-stale-ms=T (current reading stops at T) --seed=N
 *
 * The motor: speed follows K*(PWM - friction - load) with time constant tau, after the dead time;
 * friction holds it at rest until the drive exceeds it. The encoder rounds down to whole counts.
 * The current reading is approximate: 12082 * duty * |duty - speed/top speed| codes, clipped at 2047
 * (it matches the locked-rotor reading at 35% PWM in current5.csv). */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "joint_config.h"
#include "joint_seq.h"

#define H        1e-5                 /* simulation step [s]: 100 per control tick */
#define SUBSTEPS (JOINT_TS_US / 10)
#define MAX_DELAY_STEPS 10000         /* dead time up to 0.1 s */

typedef struct {
    double K, tau, theta, fric, bias, noise;
    int sign_flip;
    double stall_t, adc_stale_t;      /* < 0: off */
    double enc_dead_t;                /* < 0: off */
    int32_t enc_frozen;               /* the count from enc_dead_t on */
    int enc_is_frozen;
    double v, p;                      /* speed [counts/s], position [counts] */
    double ubuf[MAX_DELAY_STEPS];
    int nd, head;
    uint64_t rng;
} motor_t;

static double opt(int argc, char **argv, const char *name, double def)
{
    const size_t n = strlen(name);
    for (int i = 2; i < argc; i++) {
        if (strncmp(argv[i], name, n) == 0 && argv[i][n] == '=') {
            return atof(argv[i] + n + 1);
        }
    }
    return def;
}

static int flag(int argc, char **argv, const char *name)
{
    for (int i = 2; i < argc; i++) {
        if (strcmp(argv[i], name) == 0) {
            return 1;
        }
    }
    return 0;
}

static double gauss(uint64_t *s)      /* xorshift64 + Box-Muller */
{
    double u[2];
    for (int i = 0; i < 2; i++) {
        *s ^= *s << 13; *s ^= *s >> 7; *s ^= *s << 17;
        u[i] = ((*s >> 11) + 0.5) / 9007199254740992.0;
    }
    return sqrt(-2.0 * log(u[0])) * cos(6.283185307179586 * u[1]);
}

/* Advance the motor by one control tick with PWM u (signed ticks) applied. */
static void motor_tick(motor_t *m, double u, double t)
{
    const double a = 1.0 - exp(-H / m->tau);
    const double dist = m->noise > 0 ? m->noise * gauss(&m->rng) : 0.0;
    for (int i = 0; i < SUBSTEPS; i++) {
        m->ubuf[m->head] = u;                                   /* dead time: delay line */
        const double ud = m->ubuf[(m->head + MAX_DELAY_STEPS - m->nd) % MAX_DELAY_STEPS];
        m->head = (m->head + 1) % MAX_DELAY_STEPS;
        if (m->stall_t >= 0 && t + i * H >= m->stall_t) {
            m->v = 0;                                           /* blocked joint */
            continue;
        }
        const double drive = ud - m->bias + dist;
        const double v0 = m->v;
        if (v0 == 0 && fabs(drive) <= m->fric) {
            continue;                                           /* static friction holds it */
        }
        const double dir = (v0 != 0) ? (v0 > 0 ? 1 : -1) : (drive > 0 ? 1 : -1);
        double v1 = v0 + (m->K * (drive - m->fric * dir) - v0) * a;
        if (v0 != 0 && (v1 > 0) != (v0 > 0) && fabs(drive) <= m->fric) {
            v1 = 0;                                             /* stops and sticks */
        }
        m->p += 0.5 * (v0 + v1) * H;
        m->v = v1;
    }
}

static int32_t motor_count(motor_t *m, double t)
{
    int32_t c = (int32_t)floor(m->p);
    c = m->sign_flip ? -c : c;
    if (m->enc_dead_t >= 0 && t >= m->enc_dead_t) {           /* unplugged encoder */
        if (!m->enc_is_frozen) {
            m->enc_frozen = c;
            m->enc_is_frozen = 1;
        }
        return m->enc_frozen;
    }
    return c;
}

static uint16_t motor_adc(const motor_t *m, double u)
{
    const double d = u / JOINT_DUTY_MAX, top = m->K * JOINT_DUTY_MAX;
    double r = 12082.0 * fabs(d) * fabs(d - m->v / top);
    return (uint16_t)(r > 2047 ? 2047 : r);
}

static uint32_t adc_age_us(const motor_t *m, double t)
{
    if (m->adc_stale_t >= 0 && t > m->adc_stale_t) {
        return (uint32_t)((t - m->adc_stale_t) * 1e6) + 300;
    }
    return 300;                                                 /* 3300 samples/s */
}

static const joint_safety_t safety = {
    .travel_limit = JOINT_TRAVEL_LIMIT,
    .follow_max = JOINT_FOLLOW_MAX,
    .adc_trip = JOINT_ADC_TRIP,
    .adc_trip_ticks = (uint32_t)JOINT_ADC_TRIP_MS * 1000u / JOINT_TS_US,
    .adc_stale_us = (uint32_t)JOINT_ADC_STALE_MS * 1000u,
};

static double apply_limits(float u)   /* what motor_apply() does: clamp and round to whole ticks */
{
    double d = fabs((double)u);
    if (d > JOINT_DUTY_MAX) {
        d = JOINT_DUTY_MAX;
    }
    d = floor(d + 0.5);
    return u >= 0 ? d : -d;
}

static int run_ident(motor_t *m)
{
    static const int8_t steps[] = JOINT_IDENT_STEPS_PCT;
    const joint_ident_cfg_t cfg = {
        .steps_pct = steps,
        .n_steps = (int)(sizeof steps / sizeof steps[0]),
        .lead_ticks = (uint32_t)JOINT_IDENT_LEAD_MS * 1000u / JOINT_TS_US,
        .on_ticks = (uint32_t)JOINT_IDENT_ON_MS * 1000u / JOINT_TS_US,
        .off_ticks = (uint32_t)JOINT_IDENT_OFF_MS * 1000u / JOINT_TS_US,
        .duty_max = JOINT_DUTY_MAX,
        .encoder_sign = JOINT_ENCODER_SIGN,
    };
    const uint32_t n = joint_ident_ticks(&cfg);
    joint_ident_sample_t *log = malloc(n * sizeof *log);
    joint_ident_t s;
    joint_ident_init(&s, &cfg, &safety, log, n);
    double u = 0;
    for (uint32_t k = 0; !s.done; k++) {
        const double t = k * JOINT_TS;
        u = apply_limits(joint_ident_tick(&s, k * JOINT_TS_US, motor_count(m, t), motor_adc(m, u), adc_age_us(m, t)));
        if (s.done) {
            u = 0;
        }
        motor_tick(m, u, t);
    }
    joint_ident_print(&s);
    free(log);
    return s.fault == JOINT_FAULT_NONE ? 0 : 3;
}

static int run_control(motor_t *m, const joint_ctrl_cfg_t *cc, const joint_run_cfg_t *rc)
{
    static joint_run_t r;
    joint_move_sample_t *log = malloc(JOINT_LOG_CAPACITY * sizeof *log);
    if (joint_run_init(&r, cc, rc, &safety, log, JOINT_LOG_CAPACITY) != ESP_OK) {
        fprintf(stderr, "invalid settings\n");
        return 2;
    }
    double u = 0;
    int tail = -1;                    /* ticks left after the sequence ended or tripped */
    for (uint32_t k = 0; k < 600000 && tail != 0; k++, tail -= tail > 0) {
        const double t = k * JOINT_TS;
        const float uc = joint_run_tick(&r, motor_count(m, t), motor_adc(m, u), adc_age_us(m, t));
        const uint32_t ev = joint_run_take_events(&r);
        u = (ev & JOINT_EVT_FAULT) || r.fault ? 0 : apply_limits(uc);
        motor_tick(m, u, t);
        if (ev & JOINT_EVT_MOVE_LOGGED) {
            joint_run_print_move(&r);
            joint_run_release_log(&r);
        }
        if (ev & JOINT_EVT_FAULT) {
            joint_run_print_fault(&r);
            printf("E (sim) joint: FAULT, motor off until reset: %s\n", joint_fault_text(r.fault));
            tail = 100;
        }
        if (ev & JOINT_EVT_SEQ_DONE) {
            printf("I (sim) joint: all %d moves done; holding position\n", rc->n_moves);
            tail = 100;
        }
    }
    free(log);
    return r.fault == JOINT_FAULT_NONE ? 0 : 3;
}

int main(int argc, char **argv)
{
    if (argc < 2 || (strcmp(argv[1], "ident") && strcmp(argv[1], "control"))) {
        fprintf(stderr, "usage: %s ident|control [--option=value ...]  (see the top of host_sim.c)\n", argv[0]);
        return 1;
    }
    static motor_t m;
    m.K = opt(argc, argv, "--K", JOINT_PLANT_K);
    m.tau = opt(argc, argv, "--tau", JOINT_PLANT_TAU);
    m.theta = opt(argc, argv, "--theta", JOINT_PLANT_DEADTIME);
    m.fric = opt(argc, argv, "--fric", 0);
    m.bias = opt(argc, argv, "--bias", 0);
    m.noise = opt(argc, argv, "--noise", 0);
    m.sign_flip = flag(argc, argv, "--sign-flip");
    m.stall_t = opt(argc, argv, "--stall-ms", -1) * 1e-3;
    m.adc_stale_t = opt(argc, argv, "--adc-stale-ms", -1) * 1e-3;
    m.enc_dead_t = opt(argc, argv, "--encoder-dead-ms", -1) * 1e-3;
    m.nd = (int)lround(m.theta / H);
    m.rng = (uint64_t)opt(argc, argv, "--seed", 1) * 0x9E3779B97F4A7C15ull + 1;
    if (m.nd < 0 || m.nd >= MAX_DELAY_STEPS || !(m.K > 0) || !(m.tau > 0)) {
        fprintf(stderr, "motor: need K > 0, tau > 0 and 0 <= theta < 0.1 s\n");
        return 1;
    }
    printf("I (sim) motor: K %.3f counts/s per tick, tau %.2f ms, dead time %.2f ms, friction %.1f ticks, "
           "load %.1f ticks, noise %.1f ticks%s\n", m.K, m.tau * 1e3, m.theta * 1e3, m.fric, m.bias, m.noise,
           m.sign_flip ? ", encoder sign WRONG" : "");
    if (strcmp(argv[1], "ident") == 0) {
        return run_ident(&m);
    }
    const joint_ctrl_cfg_t cc = {
        .K = (float)opt(argc, argv, "--model-K", JOINT_PLANT_K),
        .tau = (float)opt(argc, argv, "--model-tau", JOINT_PLANT_TAU),
        .wc = (float)opt(argc, argv, "--wc", JOINT_WC),
        .kp_pos = (float)opt(argc, argv, "--kp-pos", JOINT_KP_POS),
        .duty_max = JOINT_DUTY_MAX,
        .vel_tf = (float)opt(argc, argv, "--vel-tf", JOINT_VEL_TF),
        .u_fric = (float)opt(argc, argv, "--u-fric", JOINT_U_FRICTION),
    };
    const joint_run_cfg_t rc = {
        .dist = (int32_t)opt(argc, argv, "--dist", JOINT_MOVE_DIST),
        .vmax = (float)opt(argc, argv, "--vmax", JOINT_MOVE_VMAX),
        .amax = (float)opt(argc, argv, "--amax", JOINT_MOVE_AMAX),
        .n_moves = 2 * (int)opt(argc, argv, "--repeats", JOINT_MOVE_REPEATS),
        .hold_ticks = (uint32_t)JOINT_HOLD_MS * 1000u / JOINT_TS_US,
        .settle_ticks = (uint32_t)JOINT_SETTLE_MS * 1000u / JOINT_TS_US,
        .settle_band = JOINT_SETTLE_BAND,
        .log_every = JOINT_LOG_EVERY,
    };
    printf("I (sim) controller: model K %.3f, tau %.2f ms; wc %.0f rad/s, kp_pos %.1f 1/s, friction ff %.1f ticks\n",
           cc.K, cc.tau * 1e3, cc.wc, cc.kp_pos, cc.u_fric);
    return run_control(&m, &cc, &rc);
}
