/* In motor_pid.c: one 1 kHz timer replaces executePid() and the ADC-driven loop.
 * PCNT setup (lines 248-258): set .flags.accum_count = true, add watch points at
 * high_limit and low_limit, and turn the glitch filter back on (.max_glitch_ns = 1000). */
#include <math.h>
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "joint_ctrl.h"

static joint_ctrl_t jc;
static joint_traj_t mv;                  /* current move, planned from rest        */
static int64_t mv_start_us;              /* when it started                        */
static portMUX_TYPE mv_lock = portMUX_INITIALIZER_UNLOCKED;
static int last_count;

static void control_tick(void *arg)      /* esp_timer callback, every 1000 us      */
{
    int now = 0;
    pcnt_unit_get_count(motor_ctrl_ctx.pcnt_encoder, &now);    /* read, never clear */
    const int delta = now - last_count;
    last_count = now;

    taskENTER_CRITICAL(&mv_lock);
    const joint_traj_t m = mv;
    const int64_t t0 = mv_start_us;
    taskEXIT_CRITICAL(&mv_lock);

    float p, v, a;
    joint_traj_sample(&m, (esp_timer_get_time() - t0) * 1e-6f, &p, &v, &a);
    const float u = joint_ctrl_tick(&jc, delta, p, v, a);

    if (u >= 0) bdc_motor_forward(motor_ctrl_ctx.motor);
    else        bdc_motor_reverse(motor_ctrl_ctx.motor);
    bdc_motor_set_speed(motor_ctrl_ctx.motor, (uint32_t)fabsf(u));
}

void joint_start(void)
{
    const joint_ctrl_cfg_t cfg = {
        .K = 20.7f,                      /* counts/s per PWM tick: measure per axis */
        .tau = 0.0103f,                  /* s: measure per axis                     */
        .wc = 80.0f,
        .kp_pos = 20.0f,
        .duty_max = BDC_MCPWM_DUTY_TICK_MAX - 1,
        .vel_tf = 0.002f,
    };
    ESP_ERROR_CHECK(joint_ctrl_init(&jc, &cfg));
    joint_traj_plan(&mv, 0, 0, 1, 1);    /* hold position 0 until the first move   */
    mv_start_us = esp_timer_get_time();

    const esp_timer_create_args_t args = { .callback = control_tick, .name = "joint" };
    esp_timer_handle_t timer;
    ESP_ERROR_CHECK(esp_timer_create(&args, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, 1000));
}

/* Start a move once the previous one has finished: the planner starts from rest.
 * Example: joint_move(10000, 8000, 100000) -> counts, counts/s, counts/s^2 */
void joint_move(float to, float vmax, float amax)
{
    joint_traj_t next;
    taskENTER_CRITICAL(&mv_lock);
    const float from = mv.p0 + mv.dir * mv.dist;           /* end of the last move */
    taskEXIT_CRITICAL(&mv_lock);
    joint_traj_plan(&next, from, to, vmax, amax);
    taskENTER_CRITICAL(&mv_lock);
    mv = next;
    mv_start_us = esp_timer_get_time();
    taskEXIT_CRITICAL(&mv_lock);
}
