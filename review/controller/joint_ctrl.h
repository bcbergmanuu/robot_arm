/* joint_ctrl.h - position -> velocity -> PWM controller for one axis.
 * Call joint_ctrl_tick() every JOINT_TS seconds from ONE periodic context (esp_timer, 1 kHz),
 * with the encoder counts read since the previous call. Units: counts, counts/s, PWM ticks. */
#pragma once
#include <stdint.h>
#include "pid_ctrl.h"

#define JOINT_TS 0.001f                     /* control period [s], must match the timer      */

typedef struct {
    float K;          /* plant gain  [counts/s per PWM tick], from a step test               */
    float tau;        /* plant time constant [s], from the same step test                    */
    float wc;         /* velocity-loop bandwidth [rad/s]; start at 80. Phase margin is about  */
                      /* 90 - 57*wc*(dead time + 0.003 s) degrees: keep it above 50 degrees  */
    float kp_pos;     /* position gain [1/s]; start at wc/4                                  */
    float duty_max;   /* PWM limit [ticks]: BDC_MCPWM_DUTY_TICK_MAX - 1 (624 at 16 kHz)      */
    float vel_tf;     /* velocity low-pass time constant [s]; 0.002                          */
} joint_ctrl_cfg_t;

typedef struct {
    pid_ctrl_block_handle_t vel_pi;
    float kp_pos, kv_ff, ka_ff, duty_max, lpf_a;
    float vel;        /* filtered measured velocity [counts/s]                               */
    int32_t pos;      /* measured position [counts]                                          */
} joint_ctrl_t;

typedef struct {      /* trapezoidal move from p0 to p1                                      */
    float p0, dir, vmax, amax, ta, tc, T, dist;
} joint_traj_t;

esp_err_t joint_ctrl_init(joint_ctrl_t *c, const joint_ctrl_cfg_t *cfg);
float     joint_ctrl_tick(joint_ctrl_t *c, int32_t delta_counts, float p_ref, float v_ref, float a_ref);
void      joint_traj_plan(joint_traj_t *t, float p0, float p1, float vmax, float amax);
void      joint_traj_sample(const joint_traj_t *t, float time, float *p, float *v, float *a);
