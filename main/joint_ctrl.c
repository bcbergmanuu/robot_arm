#include <math.h>
#include "joint_ctrl.h"

esp_err_t joint_ctrl_init(joint_ctrl_t *c, const joint_ctrl_cfg_t *cfg)
{
    if (!c || !cfg || !(cfg->K > 0) || !(cfg->tau > 0) || !(cfg->wc > 0) || !(cfg->duty_max > 0) ||
        !(cfg->kp_pos >= 0) || !(cfg->vel_tf >= 0) || !(cfg->u_fric >= 0)) {
        return ESP_ERR_INVALID_ARG;
    }
    /* PI zero on the plant pole (IMC): kp = wc*tau/K, ki = wc/K.  pid_ctrl sums raw errors, so
     * ki is scaled by the period, and the error sum MUST get limits: left at 0 they clamp the
     * integral to zero and the PI silently becomes a P controller. */
    const float ki = cfg->wc / cfg->K * JOINT_TS;
    pid_ctrl_config_t pc = { .init_param = {
        .kp = cfg->wc * cfg->tau / cfg->K,
        .ki = ki,
        .kd = 0,
        .max_output = cfg->duty_max,
        .min_output = -cfg->duty_max,
        .max_integral = cfg->duty_max / ki,     /* windup bounded to one full-scale output */
        .min_integral = -cfg->duty_max / ki,
        .cal_type = PID_CAL_TYPE_POSITIONAL,
    } };
    c->kp_vel = pc.init_param.kp;
    c->ki_vel = cfg->wc / cfg->K;
    c->kp_pos = cfg->kp_pos;
    c->kv_ff = 1.0f / cfg->K;                   /* PWM needed to hold a speed             */
    c->ka_ff = cfg->tau / cfg->K;               /* extra PWM needed to accelerate          */
    c->u_fric = cfg->u_fric;
    c->duty_max = cfg->duty_max;
    c->lpf_a = JOINT_TS / (cfg->vel_tf + JOINT_TS);
    c->vel = 0; c->pos = 0;
    return pid_new_control_block(&pc, &c->vel_pi);
}

float joint_ctrl_tick(joint_ctrl_t *c, int32_t delta_counts, float p_ref, float v_ref, float a_ref)
{
    c->pos += delta_counts;
    c->vel += c->lpf_a * ((float)delta_counts / JOINT_TS - c->vel);      /* counts/s */
    const float v_cmd = v_ref + c->kp_pos * (p_ref - (float)c->pos);
    float u = 0;
    pid_compute(c->vel_pi, v_cmd - c->vel, &u);
    u += c->kv_ff * v_ref + c->ka_ff * a_ref;
    if (v_ref > 0)      u += c->u_fric;          /* the trajectory gives v_ref = 0 exactly at rest, */
    else if (v_ref < 0) u -= c->u_fric;          /* so this never chatters while holding            */
    if (u > c->duty_max)  u = c->duty_max;
    if (u < -c->duty_max) u = -c->duty_max;
    return u;      /* signed: u >= 0 -> bdc_motor_forward(), else reverse(); speed = fabsf(u) */
}

void joint_traj_plan(joint_traj_t *t, float p0, float p1, float vmax, float amax)
{
    t->p0 = p0; t->dist = fabsf(p1 - p0); t->dir = (p1 >= p0) ? 1.0f : -1.0f;
    t->amax = amax; t->ta = vmax / amax;
    if (amax * t->ta * t->ta > t->dist) {       /* too short to reach vmax: triangle */
        t->ta = sqrtf(t->dist / amax); vmax = amax * t->ta; t->tc = 0;
    } else {
        t->tc = (t->dist - amax * t->ta * t->ta) / vmax;
    }
    t->vmax = vmax; t->T = 2 * t->ta + t->tc;
}

void joint_traj_sample(const joint_traj_t *t, float s, float *p, float *v, float *a)
{
    float x, xv, xa;
    if (s <= 0)                 { x = 0; xv = 0; xa = 0; }
    else if (s < t->ta)         { x = 0.5f * t->amax * s * s; xv = t->amax * s; xa = t->amax; }
    else if (s < t->ta + t->tc) { x = 0.5f * t->amax * t->ta * t->ta + t->vmax * (s - t->ta); xv = t->vmax; xa = 0; }
    else if (s < t->T)          { float r = t->T - s; x = t->dist - 0.5f * t->amax * r * r; xv = t->amax * r; xa = -t->amax; }
    else                        { x = t->dist; xv = 0; xa = 0; }
    *p = t->p0 + t->dir * x; *v = t->dir * xv; *a = t->dir * xa;
}
