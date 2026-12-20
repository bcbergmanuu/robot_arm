#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "joint_seq.h"

static int32_t iabs32(int32_t x) { return x < 0 ? -x : x; }
static int32_t round32(float x)  { return (int32_t)lroundf(x); }
static uint32_t ticks_to_ms(uint32_t ticks) { return (uint32_t)((uint64_t)ticks * JOINT_TS_US / 1000); }

/* ---- Safety trips ------------------------------------------------------------------------------ */

joint_fault_t joint_safety_check(joint_safety_t *s, int32_t pos, const float *follow_err,
                                 uint16_t adc, uint32_t adc_age_us)
{
    if (s->adc_stale_us && adc_age_us > s->adc_stale_us) {
        return JOINT_FAULT_ADC_STALE;
    }
    if (s->travel_limit && (pos > s->travel_limit || pos < -s->travel_limit)) {
        return JOINT_FAULT_TRAVEL;
    }
    if (s->follow_max && follow_err && fabsf(*follow_err) > (float)s->follow_max) {
        return JOINT_FAULT_FOLLOWING;
    }
    if (s->adc_trip) {
        if (adc >= s->adc_trip) {
            if (++s->oc_ticks >= (s->adc_trip_ticks ? s->adc_trip_ticks : 1)) {
                return JOINT_FAULT_OVERCURRENT;
            }
        } else {
            s->oc_ticks = 0;
        }
    }
    return JOINT_FAULT_NONE;
}

const char *joint_fault_name(joint_fault_t f)
{
    switch (f) {
    case JOINT_FAULT_NONE:        return "ok";
    case JOINT_FAULT_ADC_STALE:   return "adc_stale";
    case JOINT_FAULT_TRAVEL:      return "travel";
    case JOINT_FAULT_FOLLOWING:   return "following";
    case JOINT_FAULT_OVERCURRENT: return "overcurrent";
    case JOINT_FAULT_REVERSED:    return "reversed";
    case JOINT_FAULT_STALLED:     return "stalled";
    case JOINT_FAULT_SATURATED:   return "saturated";
    }
    return "unknown";
}

const char *joint_fault_text(joint_fault_t f)
{
    switch (f) {
    case JOINT_FAULT_NONE:
        return "no fault";
    case JOINT_FAULT_ADC_STALE:
        return "the current reading stopped updating: check the ADS1015 wiring and its ALERT/RDY pin "
               "(or set JOINT_ADC_STALE_MS 0 to run without it)";
    case JOINT_FAULT_TRAVEL:
        return "the joint went past JOINT_TRAVEL_LIMIT from its start position";
    case JOINT_FAULT_FOLLOWING:
        return "position and reference drifted more than JOINT_FOLLOW_MAX apart: wrong JOINT_ENCODER_SIGN "
               "(the joint runs away), blocked joint, or a move faster than the motor can follow";
    case JOINT_FAULT_OVERCURRENT:
        return "the current reading stayed at or above JOINT_ADC_TRIP for JOINT_ADC_TRIP_MS: stalled or blocked";
    case JOINT_FAULT_REVERSED:
        return "the joint ran fast against a large PWM: JOINT_ENCODER_SIGN or the motor wires are reversed "
               "(run the identification), or something forced the joint";
    case JOINT_FAULT_STALLED:
        return "JOINT_STALL_PWM_PCT or more PWM for JOINT_STALL_MS and the encoder count hardly moved: motor "
               "supply off, motor or encoder unplugged, the joint is blocked (end stop), or it needs that much "
               "PWM just to hold against gravity (then raise JOINT_STALL_PWM_PCT)";
    case JOINT_FAULT_SATURATED:
        return "the PWM sat at its limit for longer than JOINT_SAT_TRIP_MS (or for over 20% of the time): "
               "the loop is unstable or the move asks for more than the motor can give. Lower JOINT_WC and "
               "JOINT_KP_POS, or JOINT_MOVE_VMAX and JOINT_MOVE_AMAX";
    }
    return "unknown fault";
}

/* ---- Arming ------------------------------------------------------------------------------------- */

bool joint_arm_update(joint_arm_t *a, int ch, bool button_down, uint32_t dt_ms)
{
    if (ch == JOINT_ARM_KEY) {
        return true;
    }
    if (!button_down) {
        a->seen_released = true;
        a->held_ms = 0;
        return false;
    }
    if (!a->seen_released) {
        return false;                   /* pressed since boot: stuck, shorted or floating */
    }
    a->held_ms += dt_ms;
    return a->held_ms >= JOINT_ARM_HOLD_MS;
}

/* ---- Identification: open-loop PWM steps -------------------------------------------------------- */

uint32_t joint_ident_ticks(const joint_ident_cfg_t *cfg)
{
    return cfg->lead_ticks + (uint32_t)cfg->n_steps * (cfg->on_ticks + cfg->off_ticks) + 1;
}

void joint_ident_init(joint_ident_t *s, const joint_ident_cfg_t *cfg, const joint_safety_t *safety,
                      joint_ident_sample_t *log, uint32_t log_cap)
{
    memset(s, 0, sizeof *s);
    s->cfg = *cfg;
    s->safety = *safety;
    s->safety.oc_ticks = 0;
    s->log = log;
    s->log_cap = log ? log_cap : 0;
    s->total_ticks = joint_ident_ticks(cfg);
}

static float ident_pwm(const joint_ident_t *s, uint32_t k)
{
    const uint32_t period = s->cfg.on_ticks + s->cfg.off_ticks;
    if (k < s->cfg.lead_ticks || period == 0) {
        return 0;
    }
    const uint32_t i = (k - s->cfg.lead_ticks) / period;
    const uint32_t r = (k - s->cfg.lead_ticks) % period;
    if (i >= (uint32_t)s->cfg.n_steps || r >= s->cfg.on_ticks) {
        return 0;
    }
    float u = roundf(s->cfg.steps_pct[i] * 0.01f * s->cfg.duty_max);
    if (u > s->cfg.duty_max)  u = s->cfg.duty_max;
    if (u < -s->cfg.duty_max) u = -s->cfg.duty_max;
    return u;
}

float joint_ident_tick(joint_ident_t *s, uint32_t t_us, int32_t count, uint16_t adc, uint32_t adc_age_us)
{
    if (s->done) {
        return 0;
    }
    if (s->k == 0) {
        s->pos0 = count;
    }
    const int32_t pos = count - s->pos0;
    float u = 0;
    const joint_fault_t f = joint_safety_check(&s->safety, pos, NULL, adc, adc_age_us);
    if (f != JOINT_FAULT_NONE) {
        s->fault = f;
        s->done = true;
    } else if (s->k + 1 >= s->total_ticks) {
        s->done = true;                  /* the last sample is logged with PWM 0 */
    } else {
        u = ident_pwm(s, s->k);
    }
    if (s->n_logged < s->log_cap) {
        joint_ident_sample_t *e = &s->log[s->n_logged++];
        e->t_us = t_us;
        e->pos = pos;
        e->pwm = (int16_t)u;
        e->adc = adc;
    }
    s->k++;
    return u;
}

static void maybe_pause(void (*pause)(void), uint32_t line)
{
    if (pause != NULL && line % JOINT_PRINT_PAUSE_LINES == JOINT_PRINT_PAUSE_LINES - 1) {
        pause();
    }
}

void joint_ident_print(const joint_ident_t *s)
{
    printf("#IDENT_BEGIN,ts_us=%d,duty_max=%.0f,encoder_sign=%d,lead_ms=%" PRIu32 ",on_ms=%" PRIu32
           ",off_ms=%" PRIu32 ",steps_pct=", JOINT_TS_US, s->cfg.duty_max, s->cfg.encoder_sign,
           ticks_to_ms(s->cfg.lead_ticks), ticks_to_ms(s->cfg.on_ticks), ticks_to_ms(s->cfg.off_ticks));
    for (int i = 0; i < s->cfg.n_steps; i++) {
        printf("%s%d", i ? "/" : "", s->cfg.steps_pct[i]);
    }
    printf("\nt_us,pwm,pos,adc\n");
    for (uint32_t i = 0; i < s->n_logged; i++) {
        const joint_ident_sample_t *e = &s->log[i];
        printf("%" PRIu32 ",%d,%" PRId32 ",%u\n", e->t_us, e->pwm, e->pos, (unsigned)e->adc);
        maybe_pause(s->cfg.print_pause, i);
    }
    printf("#IDENT_END,samples=%" PRIu32 ",status=%s\n", s->n_logged, joint_fault_name(s->fault));
}

/* ---- Closed-loop moves --------------------------------------------------------------------------- */

enum { RUN_HOLD = 0, RUN_MOVE, RUN_DONE, RUN_FAULT };

/* Reversed-drive check (defaults: PWM at >= 50% one way while the measured speed is >= 20% of top
 * speed the other way, for 30 ms). A correctly wired joint cannot do that: decelerating from 20% of
 * top speed with half PWM against it takes less than 10 ms. A reversed encoder (positive feedback)
 * does it within tens of milliseconds of reaching full PWM, long before the following error trips. */
#define REVERSED_SPEED 0.2f

static bool running_reversed(joint_run_t *r, float u)
{
    if (r->safety.reversed_pwm_pct == 0) {
        return false;
    }
    const float top = r->ccfg.K * r->ctrl.duty_max, pwm = r->safety.reversed_pwm_pct * 0.01f * r->ctrl.duty_max;
    const bool against = (u >= pwm && r->ctrl.vel <= -REVERSED_SPEED * top) ||
                         (u <= -pwm && r->ctrl.vel >= REVERSED_SPEED * top);
    r->reversed_ticks = against ? r->reversed_ticks + 1 : 0;
    return r->reversed_ticks >= (r->safety.reversed_ticks ? r->safety.reversed_ticks : 1);
}

/* Stall check (defaults: PWM at >= 50% either way while the measured speed stays below 5% of top
 * speed, for 50 ms). A joint that needs more than that to hold against gravity needs a higher
 * JOINT_STALL_PWM_PCT. A joint that can turn gets far faster than that within 50 ms at half PWM (unless tau is
 * over ~0.25 s), and a locked rotor at half PWM reads above the over-current trip anyway. So this
 * catches what the current reading can't: motor supply off, motor or encoder unplugged. Without it
 * those run until the following error trips, at full PWM for a few hundred milliseconds. */
#define STALLED_SPEED  0.05f

static bool stalled(joint_run_t *r, float u)
{
    if (r->safety.stall_pwm_pct == 0) {
        return false;
    }
    const float top = r->ccfg.K * r->ctrl.duty_max;
    const bool stuck = fabsf(u) >= r->safety.stall_pwm_pct * 0.01f * r->ctrl.duty_max &&
                       fabsf(r->ctrl.vel) < STALLED_SPEED * top;
    r->stalled_ticks = stuck ? r->stalled_ticks + 1 : 0;
    return r->stalled_ticks >= (r->safety.stall_ticks ? r->safety.stall_ticks : 1);
}

/* Saturation check: a leaky count, +4 for each tick at the PWM limit and -1 for each tick below it.
 * It trips after sat_trip_ticks in a row at the limit, or later when the PWM is at the limit more
 * than 20% of the time: an oscillating loop, which no other trip catches because its following
 * error stays small and its current and direction keep changing. A good tune never saturates. */
static bool saturated(joint_run_t *r, float u)
{
    if (r->safety.sat_trip_ticks == 0) {
        return false;
    }
    if (fabsf(u) >= r->ctrl.duty_max - 0.5f) {
        r->sat_level += 4;
    } else if (r->sat_level > 0) {
        r->sat_level--;
    }
    return r->sat_level >= 4u * r->safety.sat_trip_ticks;
}

esp_err_t joint_run_init(joint_run_t *r, const joint_ctrl_cfg_t *ccfg, const joint_run_cfg_t *cfg,
                         const joint_safety_t *safety, joint_move_sample_t *log, uint32_t log_cap)
{
    if (!(cfg->vmax > 0) || !(cfg->amax > 0) || cfg->n_moves < 0 || cfg->settle_band < 0) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(r, 0, sizeof *r);
    r->ccfg = *ccfg;
    r->cfg = *cfg;
    if (r->cfg.log_every == 0) {
        r->cfg.log_every = 1;
    }
    r->safety = *safety;
    r->safety.oc_ticks = 0;
    r->log = log;
    r->log_cap = log ? log_cap : 0;
    atomic_init(&r->log_busy, 0);
    r->state = RUN_HOLD;
    r->move = -1;
    return joint_ctrl_init(&r->ctrl, ccfg);
}

static void start_move(joint_run_t *r)
{
    r->move++;
    const float from = r->target;
    const float to = (r->move % 2 == 0) ? (float)r->cfg.dist : 0.0f;
    joint_traj_plan(&r->traj, from, to, r->cfg.vmax, r->cfg.amax);
    r->traj_ticks = (uint32_t)ceilf(r->traj.T / JOINT_TS);
    r->target = to;
    r->k = 0;
    r->n_logged = 0;
    r->log_truncated = false;
    memset(&r->m, 0, sizeof r->m);
    r->state = RUN_MOVE;
}

static void log_sample(joint_run_t *r, float p_ref, int32_t pos, float v_ref, float u, uint16_t adc)
{
    if (r->k % r->cfg.log_every != 0) {
        return;
    }
    if (r->n_logged >= r->log_cap) {
        r->log_truncated = true;
        return;
    }
    joint_move_sample_t *e = &r->log[r->n_logged++];
    e->t_ms = (int32_t)ticks_to_ms(r->k);
    e->p_ref = round32(p_ref);
    e->pos = pos;
    e->v_ref = round32(v_ref);
    e->vel = round32(r->ctrl.vel);
    e->u = (int16_t)round32(u);
    e->adc = adc;
}

static void update_metrics(joint_run_t *r, float p_ref, int32_t pos, float u, uint16_t adc)
{
    joint_move_metrics_t *m = &r->m;
    if (r->k < r->traj_ticks) {
        const int32_t e = round32(fabsf(p_ref - (float)pos));
        if (e > m->max_follow) {
            m->max_follow = e;
        }
    } else {
        const int32_t off = pos - round32(r->target);
        const int32_t over = (r->traj.dir > 0) ? off : -off;
        if (over > m->overshoot) {
            m->overshoot = over;
        }
        if (iabs32(off) > r->cfg.settle_band) {
            m->outside_ticks = r->k - r->traj_ticks + 1;
        }
    }
    const int32_t au = round32(fabsf(u));
    if (au > m->max_u) {
        m->max_u = au;
    }
    if (fabsf(u) >= r->ctrl.duty_max - 0.5f) {
        m->sat_ticks++;
    }
    if (adc > m->max_adc) {
        m->max_adc = adc;
    }
}

static void finish_metrics(joint_run_t *r, int32_t pos, float u)
{
    joint_move_metrics_t *m = &r->m;
    m->final_err = pos - round32(r->target);
    m->settled = iabs32(m->final_err) <= r->cfg.settle_band;
    m->settle_ms = ticks_to_ms(m->outside_ticks);
    m->sat_ms = ticks_to_ms(m->sat_ticks);
    m->rest_u = round32(u);
}

float joint_run_tick(joint_run_t *r, int32_t count, float dt, uint16_t adc, uint32_t adc_age_us)
{
    if (!r->started) {
        r->count_prev = count;
        r->started = true;
    }
    const int32_t delta = count - r->count_prev;
    r->count_prev = count;
    r->ticks++;
    if (r->state == RUN_FAULT) {
        r->ctrl.pos += delta;            /* keep tracking where the joint is, PWM stays 0 */
        return 0;
    }

    float p_ref = r->target, v_ref = 0, a_ref = 0;   /* hold the last target ...        */
    if (r->state == RUN_MOVE) {                       /* ... or follow the trajectory    */
        joint_traj_sample(&r->traj, (float)r->k * JOINT_TS, &p_ref, &v_ref, &a_ref);
    }
    float u = joint_ctrl_tick(&r->ctrl, delta, dt, p_ref, v_ref, a_ref);
    const int32_t pos = r->ctrl.pos;
    const float err = p_ref - (float)pos;

    joint_fault_t f = joint_safety_check(&r->safety, pos, &err, adc, adc_age_us);
    if (f == JOINT_FAULT_NONE && running_reversed(r, u)) {
        f = JOINT_FAULT_REVERSED;
    }
    if (f == JOINT_FAULT_NONE && stalled(r, u)) {
        f = JOINT_FAULT_STALLED;
    }
    if (f == JOINT_FAULT_NONE && saturated(r, u)) {
        f = JOINT_FAULT_SATURATED;
    }
    if (f != JOINT_FAULT_NONE) {
        u = 0;
        r->fault = f;
        r->fault_pos = pos;
        r->fault_ref = round32(p_ref);
        r->fault_adc = adc;
        r->fault_in_move = (r->state == RUN_MOVE);
        /* The log shows what led up to the trip, during a move or the first hold (a reversed
         * encoder runs away there). Between later moves the log belongs to the printing task. */
        r->fault_logged = (r->state == RUN_MOVE) || (r->state == RUN_HOLD && r->move < 0);
        if (r->fault_logged) {
            if (r->state == RUN_MOVE) {
                update_metrics(r, p_ref, pos, u, adc);
            }
            log_sample(r, p_ref, pos, v_ref, u, adc);
            finish_metrics(r, pos, u);
            atomic_store(&r->log_busy, 1);
        }
        r->state = RUN_FAULT;
        r->events |= JOINT_EVT_FAULT;
        return 0;
    }

    switch (r->state) {
    case RUN_MOVE:
        update_metrics(r, p_ref, pos, u, adc);
        log_sample(r, p_ref, pos, v_ref, u, adc);
        if (++r->k >= r->traj_ticks + r->cfg.settle_ticks) {
            finish_metrics(r, pos, u);
            atomic_store(&r->log_busy, 1);      /* the printing task owns the log now */
            r->events |= JOINT_EVT_MOVE_LOGGED;
            r->state = RUN_HOLD;
            r->k = 0;
        }
        break;
    case RUN_HOLD:
        if (r->move < 0) {
            log_sample(r, p_ref, pos, v_ref, u, adc);   /* first hold; discarded when move 1 starts */
        }
        if (++r->k >= r->cfg.hold_ticks && atomic_load(&r->log_busy) == 0) {
            if (r->move + 1 < r->cfg.n_moves) {
                start_move(r);
            } else {
                r->state = RUN_DONE;            /* keep holding the last target */
                r->events |= JOINT_EVT_SEQ_DONE;
            }
        }
        break;
    default:
        break;
    }
    return u;
}

uint32_t joint_run_take_events(joint_run_t *r)
{
    const uint32_t e = r->events;
    r->events = 0;
    return e;
}

void joint_run_release_log(joint_run_t *r)
{
    atomic_store(&r->log_busy, 0);
}

static void print_log(const joint_run_t *r)
{
    const joint_ctrl_cfg_t *c = &r->ccfg;
    printf("#MOVE_BEGIN,n=%d,from=%" PRId32 ",to=%" PRId32 ",vmax=%.0f,amax=%.0f,traj_ms=%" PRIu32
           ",K=%.3f,tau=%.5f,wc=%.1f,kp_pos=%.2f,vel_tf=%.4f,u_fric=%.1f,duty_max=%.0f\n",
           r->move + 1, round32(r->traj.p0), round32(r->target), r->traj.vmax, r->traj.amax,
           ticks_to_ms(r->traj_ticks), c->K, c->tau, c->wc, c->kp_pos, c->vel_tf, c->u_fric, c->duty_max);
    printf("t_ms,p_ref,pos,v_ref,vel,u,adc\n");
    for (uint32_t i = 0; i < r->n_logged; i++) {
        const joint_move_sample_t *e = &r->log[i];
        printf("%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%" PRId32 ",%d,%u\n",
               e->t_ms, e->p_ref, e->pos, e->v_ref, e->vel, e->u, (unsigned)e->adc);
        maybe_pause(r->cfg.print_pause, i);
    }
    printf("#MOVE_END,n=%d,samples=%" PRIu32 ",truncated=%d\n", r->move + 1, r->n_logged, r->log_truncated ? 1 : 0);
}

static void print_summary(const joint_run_t *r)
{
    const joint_move_metrics_t *m = &r->m;
    printf("#MOVE_SUMMARY,n=%d,max_follow=%" PRId32 ",overshoot=%" PRId32 ",settle_ms=%" PRIu32 ",settled=%d"
           ",final_err=%" PRId32 ",max_u=%" PRId32 ",sat_ms=%" PRIu32 ",rest_u=%" PRId32 ",max_adc=%u,status=%s\n",
           r->move + 1, m->max_follow, m->overshoot, m->settle_ms, m->settled ? 1 : 0, m->final_err, m->max_u,
           m->sat_ms, m->rest_u, (unsigned)m->max_adc, joint_fault_name(r->fault));
}

void joint_run_print_move(const joint_run_t *r)
{
    print_log(r);
    print_summary(r);
}

void joint_run_print_fault(const joint_run_t *r)
{
    if (r->fault_logged) {
        print_log(r);
        print_summary(r);
    }
    printf("#FAULT,reason=%s,move=%d,during=%s,t_ms=%" PRIu32 ",pos=%" PRId32 ",p_ref=%" PRId32 ",adc=%u\n",
           joint_fault_name(r->fault), r->move + 1, r->fault_in_move ? "move" : "hold", ticks_to_ms(r->ticks),
           r->fault_pos, r->fault_ref, (unsigned)r->fault_adc);
}
