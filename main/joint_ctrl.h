/* joint_ctrl.h - position -> velocity -> PWM controller for one axis.
 * Call joint_ctrl_tick() every JOINT_TS seconds from ONE periodic context (esp_timer, 1 kHz),
 * with the encoder counts read since the previous call. Units: counts, counts/s, PWM ticks.
 * Plain C, so tools/host_sim runs the same file on a PC. */
#pragma once
#include <stdint.h>
#include "esp_err.h"

#define JOINT_TS_US 1000                    /* control period [us]: the esp_timer period        */
#define JOINT_TS    (JOINT_TS_US * 1e-6f)   /* control period [s]                               */

typedef struct {
    float K;          /* plant gain  [counts/s per PWM tick], from a step test               */
    float tau;        /* plant time constant [s], from the same step test                    */
    float wc;         /* velocity-loop bandwidth [rad/s]. Phase margin is about               */
                      /* 90 - 57*wc*(dead time + vel_tf + JOINT_TS) degrees: keep it above 50 */
    float kp_pos;     /* position gain [1/s]; at most wc/4                                    */
    float duty_max;   /* PWM limit [ticks]: BDC_MCPWM_DUTY_TICK_MAX - 1 (624 at 16 kHz)      */
    float vel_tf;     /* velocity low-pass time constant [s]; 0.002                          */
    float u_fric;     /* Coulomb friction feed-forward [ticks], added in the direction of    */
                      /* the reference speed; 0 = off                                        */
} joint_ctrl_cfg_t;

typedef struct {
    float kp_vel, ki_vel;  /* velocity PI gains: ticks per count/s, ticks per count          */
    float integ;      /* integral term [ticks], within +-duty_max                            */
    float kp_pos, kv_ff, ka_ff, u_fric, duty_max, vel_tf;
    float vel;        /* filtered measured velocity [counts/s]                               */
    int32_t pos;      /* measured position [counts]                                          */
} joint_ctrl_t;

typedef struct {      /* trapezoidal move from p0 to p1                                      */
    float p0, dir, vmax, amax, ta, tc, T, dist;
} joint_traj_t;

/* Returns ESP_ERR_INVALID_ARG unless K, tau, wc, duty_max > 0 and kp_pos, vel_tf, u_fric >= 0:
 * a negative K (wrong encoder sign) would turn the loop into positive feedback. */
esp_err_t joint_ctrl_init(joint_ctrl_t *c, const joint_ctrl_cfg_t *cfg);
/* dt: measured time since the previous tick [s] (normally JOINT_TS; 2*JOINT_TS after a skipped
 * tick). Limited to 0.25..5 x JOINT_TS, so a bad clock reading can't produce a huge speed. */
float     joint_ctrl_tick(joint_ctrl_t *c, int32_t delta_counts, float dt, float p_ref, float v_ref, float a_ref);
void      joint_traj_plan(joint_traj_t *t, float p0, float p1, float vmax, float amax);
void      joint_traj_sample(const joint_traj_t *t, float time, float *p, float *v, float *a);
