/* test_joint.c - unit tests for the firmware's portable control code (main/joint_seq.c,
 * main/joint_ctrl.c), run on a PC:  make test   (or see the Makefile for the compile line).
 *
 * The plant here is a small first-order motor with dead time and Coulomb friction. It is test
 * scaffolding only; host_sim.c has the fuller simulator. Exit code 0 = all tests passed. */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "joint_config.h"
#include "joint_seq.h"

static int g_failed, g_checks;

#define CHECK(cond, ...) do {                                              \
        g_checks++;                                                        \
        if (!(cond)) {                                                     \
            g_failed++;                                                    \
            printf("  FAIL %s:%d: ", __func__, __LINE__);                  \
            printf(__VA_ARGS__);                                           \
            printf("\n");                                                  \
        }                                                                  \
    } while (0)

/* ---- test plant -------------------------------------------------------------------------------- */

typedef struct {
    double K, tau, theta, fric, load;   /* load: constant drive against +counts [ticks] */
    int sign_flip;                      /* encoder counts the wrong way */
    double v, p;
    double ubuf[2000];               /* dead time in 10 us steps, up to 20 ms */
    int nd, head;
} plant_t;

static void plant_init(plant_t *m, double K, double tau, double theta, double fric)
{
    memset(m, 0, sizeof *m);
    m->K = K; m->tau = tau; m->theta = theta; m->fric = fric;
    m->nd = (int)lround(theta / 1e-5);
}

static void plant_tick(plant_t *m, double u)     /* one 1 ms control tick, 100 substeps */
{
    const double h = 1e-5, a = 1.0 - exp(-h / m->tau);
    for (int i = 0; i < 100; i++) {
        m->ubuf[m->head] = u;
        const double ud = m->ubuf[(m->head + 2000 - m->nd) % 2000];
        m->head = (m->head + 1) % 2000;
        const double v0 = m->v, d = ud - m->load;
        if (v0 == 0 && fabs(d) <= m->fric) {
            continue;
        }
        const double dir = (v0 != 0) ? (v0 > 0 ? 1 : -1) : (d > 0 ? 1 : -1);
        double v1 = v0 + (m->K * (d - m->fric * dir) - v0) * a;
        if (v0 != 0 && (v1 > 0) != (v0 > 0) && fabs(d) <= m->fric) {
            v1 = 0;
        }
        m->p += 0.5 * (v0 + v1) * h;
        m->v = v1;
    }
}

static int32_t plant_count(const plant_t *m) { const int32_t c = (int32_t)floor(m->p); return m->sign_flip ? -c : c; }

/* ---- helpers ------------------------------------------------------------------------------------ */

static const joint_safety_t k_safety = {
    .travel_limit = 6000,
    .follow_max = 1000,
    .adc_trip = 0,                  /* the test plant has no current reading */
    .adc_stale_us = 0,
    .sat_trip_ticks = 200,
    .stall_pwm_pct = 50, .stall_ticks = 50,
    .reversed_pwm_pct = 50, .reversed_ticks = 30,
};

static joint_ctrl_cfg_t ctrl_cfg(float wc, float kp_pos)
{
    const joint_ctrl_cfg_t c = { .K = 20.7f, .tau = 0.0103f, .wc = wc, .kp_pos = kp_pos,
                                 .duty_max = 624, .vel_tf = 0.002f, .u_fric = 0 };
    return c;
}

static joint_run_cfg_t run_cfg(void)
{
    const joint_run_cfg_t r = { .dist = 2000, .vmax = 3000, .amax = 30000, .n_moves = 6,
                                .hold_ticks = 500, .settle_ticks = 500, .settle_band = 10, .log_every = 1 };
    return r;
}

static joint_move_sample_t g_log[4000];

/* Runs the closed-loop sequence against the plant for at most max_ticks, then `extra` ticks more
 * after the sequence ends (the endless hold). Returns the fault (JOINT_FAULT_NONE if none). */
static joint_fault_t run_closed_loop(joint_run_t *r, plant_t *m, uint32_t max_ticks, uint32_t extra)
{
    double u = 0;
    int32_t left = -1;
    for (uint32_t k = 0; k < max_ticks && left != 0; k++) {
        const float uc = joint_run_tick(r, plant_count(m), JOINT_TS, 0, 0);
        const uint32_t ev = joint_run_take_events(r);
        u = r->fault ? 0 : uc;
        plant_tick(m, u);
        if (ev & JOINT_EVT_MOVE_LOGGED) {
            joint_run_release_log(r);
        }
        if (ev & JOINT_EVT_FAULT) {
            return r->fault;
        }
        if (ev & JOINT_EVT_SEQ_DONE) {
            left = (int32_t)extra;
        }
        if (left > 0) {
            left--;
        }
    }
    return r->fault;
}

/* ---- tests -------------------------------------------------------------------------------------- */

/* The review's oscillating case: 8 ms dead time with wc 160 and kp_pos 40. Before the fix every
 * move reported status=ok with the PWM at its limit for over half the time, and the hold after
 * the sequence sat at full PWM for ever. */
static void test_unstable_loop_trips(void)
{
    static joint_run_t r;
    plant_t m;
    plant_init(&m, 20.7, 0.0103, 0.008, 15);
    joint_ctrl_cfg_t c = ctrl_cfg(160, 40);
    joint_run_cfg_t rc = run_cfg();
    CHECK(joint_run_init(&r, &c, &rc, &k_safety, g_log, 4000) == ESP_OK, "init");
    const joint_fault_t f = run_closed_loop(&r, &m, 60000, 5000);
    CHECK(f == JOINT_FAULT_SATURATED, "an oscillating loop at the PWM limit must trip 'saturated', got %s",
          joint_fault_name(f));
    CHECK(!r.fault_in_move, "this trip comes while holding after move 1, not during it");
}

/* The default first-run settings on a matching plant never touch the PWM limit: no trip, all six
 * moves done, and the hold afterwards stays quiet. */
static void test_good_tune_does_not_trip(void)
{
    static joint_run_t r;
    plant_t m;
    plant_init(&m, 20.7, 0.0103, 0.001, 5);
    joint_ctrl_cfg_t c = ctrl_cfg(40, 10);
    joint_run_cfg_t rc = run_cfg();
    CHECK(joint_run_init(&r, &c, &rc, &k_safety, g_log, 4000) == ESP_OK, "init");
    const joint_fault_t f = run_closed_loop(&r, &m, 60000, 5000);
    CHECK(f == JOINT_FAULT_NONE, "a good tune must not trip, got %s", joint_fault_name(f));
    CHECK(r.move == 5, "all six moves must run, got %d", r.move + 1);
}

/* Anti-windup. The joint is stuck while the position error asks for full speed, so the PWM sits at
 * its limit. The integral must stop growing once the output saturates: when the error is then
 * removed, the PWM drops to what the integral had reached at that point (about 425 ticks here),
 * not to the full-scale 624 a fully wound-up integral leaves behind. */
static void test_no_windup_while_saturated(void)
{
    joint_ctrl_t c;
    const joint_ctrl_cfg_t cfg = ctrl_cfg(40, 10);
    CHECK(joint_ctrl_init(&c, &cfg) == ESP_OK, "init");
    float u = 0;
    for (int k = 0; k < 2000; k++) {
        u = joint_ctrl_tick(&c, 0, JOINT_TS, 1000, 0, 0);     /* stuck at 0, reference 1000 counts away */
    }
    CHECK(u >= 623.5f, "the test needs a saturated output, got %.1f", u);
    u = joint_ctrl_tick(&c, 0, JOINT_TS, 0, 0, 0);            /* error gone */
    const float kp_e = 40 * 0.0103f / 20.7f * 10 * 1000;   /* the P part at saturation, ~199 */
    CHECK(u <= 624 - kp_e + 5, "integral wound up: PWM %.1f with no error left (expected <= %.0f)", u, 624 - kp_e + 5);
}

/* Speed comes from the measured time between ticks. esp_timer skips a late tick (skip_unhandled_
 * events), so a tick can cover 2 ms: assuming 1 ms doubled the speed estimate and jolted the PWM. */
static void test_speed_uses_measured_dt(void)
{
    joint_ctrl_t c;
    const joint_ctrl_cfg_t cfg = ctrl_cfg(40, 10);
    CHECK(joint_ctrl_init(&c, &cfg) == ESP_OK, "init");
    for (int k = 0; k < 200; k++) {
        joint_ctrl_tick(&c, 2, 0.002f, 0, 0, 0);    /* 2 counts every 2 ms = 1000 counts/s */
    }
    CHECK(fabsf(c.vel - 1000) < 10, "speed %.0f counts/s, expected 1000", c.vel);
}

/* A joint that needs more than half PWM just to hold against gravity. With the stall threshold fixed
 * at 50% it tripped "stalled" while holding still; JOINT_STALL_PWM_PCT now moves the threshold. */
static void test_stall_threshold_configurable(void)
{
    static joint_run_t r;
    plant_t m;
    plant_init(&m, 20.7, 0.0103, 0.001, 5);
    m.load = 330;                                   /* 53% of full PWM to hold */
    joint_ctrl_cfg_t c = ctrl_cfg(40, 10);
    joint_run_cfg_t rc = run_cfg();
    rc.n_moves = 0;                                 /* hold only */
    joint_safety_t s = k_safety;
    CHECK(joint_run_init(&r, &c, &rc, &s, g_log, 4000) == ESP_OK, "init");
    joint_fault_t f = run_closed_loop(&r, &m, 5000, 2000);
    CHECK(f == JOINT_FAULT_STALLED, "at the 50%% default a 53%% hold should trip stalled, got %s", joint_fault_name(f));

    s.stall_pwm_pct = 80;
    plant_init(&m, 20.7, 0.0103, 0.001, 5);
    m.load = 330;
    CHECK(joint_run_init(&r, &c, &rc, &s, g_log, 4000) == ESP_OK, "init");
    f = run_closed_loop(&r, &m, 5000, 2000);
    CHECK(f == JOINT_FAULT_NONE, "with the threshold at 80%% a 53%% hold must not trip, got %s", joint_fault_name(f));
}

/* Regression: a reversed encoder still trips "reversed" with the thresholds now from the config. */
static void test_reversed_encoder_trips(void)
{
    static joint_run_t r;
    plant_t m;
    plant_init(&m, 20.7, 0.0103, 0.001, 5);
    m.sign_flip = 1;
    joint_ctrl_cfg_t c = ctrl_cfg(40, 10);
    joint_run_cfg_t rc = run_cfg();
    CHECK(joint_run_init(&r, &c, &rc, &k_safety, g_log, 4000) == ESP_OK, "init");
    const joint_fault_t f = run_closed_loop(&r, &m, 20000, 0);
    CHECK(f == JOINT_FAULT_REVERSED, "a reversed encoder must trip 'reversed', got %s", joint_fault_name(f));
    CHECK(r.fault_in_move, "a reversed encoder trips during move 1");
}

/* Arming: after any reset the motor waits for a deliberate action, never for a stray byte or a
 * short (or bouncing) button contact. 'g' on the console, or the button held for 1 s. */
static void test_arming(void)
{
    joint_arm_t a = {0};
    CHECK(!joint_arm_update(&a, -1, false, 10), "nothing pressed must not arm");
    CHECK(!joint_arm_update(&a, '\n', false, 10), "Enter must not arm");
    CHECK(!joint_arm_update(&a, 'x', false, 10), "another key must not arm");
    CHECK(joint_arm_update(&a, 'g', false, 10), "'g' must arm");

    joint_arm_t b = {0};
    bool armed = false;
    for (int t = 0; t < 900; t += 10) armed |= joint_arm_update(&b, -1, true, 10);
    CHECK(!armed, "0.9 s on the button must not arm");
    armed |= joint_arm_update(&b, -1, false, 10);          /* released: starts over */
    for (int t = 0; t < 900; t += 10) armed |= joint_arm_update(&b, -1, true, 10);
    CHECK(!armed, "a release must restart the 1 s count");
    for (int t = 0; t < 100; t += 10) armed |= joint_arm_update(&b, -1, true, 10);
    CHECK(armed, "1 s held must arm");

    /* A button that reads pressed from the start (stuck, shorted, a floating pin, or QEMU, which reads
     * GPIO 0 low) must never arm: a press only counts once the button has been seen released. */
    joint_arm_t c = {0};
    armed = false;
    for (int t = 0; t < 3000; t += 10) armed |= joint_arm_update(&c, -1, true, 10);
    CHECK(!armed, "a button held since boot must not arm");
    armed |= joint_arm_update(&c, -1, false, 10);
    for (int t = 0; t < 1000; t += 10) armed |= joint_arm_update(&c, -1, true, 10);
    CHECK(armed, "after a release, 1 s held must arm");
}

int main(void)
{
    test_unstable_loop_trips();
    test_good_tune_does_not_trip();
    test_no_windup_while_saturated();
    test_speed_uses_measured_dt();
    test_stall_threshold_configurable();
    test_reversed_encoder_trips();
    test_arming();
    printf("%d checks, %d failed\n", g_checks, g_failed);
    return g_failed ? 1 : 0;
}
