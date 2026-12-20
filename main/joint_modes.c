#include <inttypes.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "ads1015.h"
#include "joint_config.h"
#include "joint_modes.h"
#include "joint_seq.h"
#include "motor_pid.h"

static const char *TAG = "joint";

#define MS_TO_TICKS(ms) ((uint32_t)(ms) * 1000u / JOINT_TS_US)

static TaskHandle_t s_task;           /* the task that prints the logs     */
static esp_timer_handle_t s_timer;    /* 1 kHz, runs the sequence          */
static int64_t s_t0;

static const joint_safety_t s_safety = {
    .travel_limit = JOINT_TRAVEL_LIMIT,
    .follow_max = JOINT_FOLLOW_MAX,
    .adc_trip = JOINT_ADC_TRIP,
    .adc_trip_ticks = MS_TO_TICKS(JOINT_ADC_TRIP_MS),
    .adc_stale_us = JOINT_ADC_STALE_MS * 1000u,
};

/* Encoder count (sign applied), current reading and its age. The reading is fetched before the
 * clock, so its age is never negative. */
static void read_inputs(int32_t *count, uint16_t *adc, uint32_t *adc_age_us, int64_t *now)
{
    int64_t adc_time;
    ads1015_get_latest(adc, &adc_time);
    *now = esp_timer_get_time();
    *count = JOINT_ENCODER_SIGN * encoder_get_count();
    const int64_t age = *now - adc_time;
    if (adc_time == 0 || age > (int64_t)UINT32_MAX) {
        *adc_age_us = UINT32_MAX;     /* no reading yet */
    } else {
        *adc_age_us = (age < 0) ? 0 : (uint32_t)age;
    }
}

static void start_timer(esp_timer_cb_t cb)
{
    const esp_timer_create_args_t args = {
        .callback = cb,
        .dispatch_method = ESP_TIMER_TASK,   /* high-priority esp_timer task; no logging in the callback */
        .name = "joint_1khz",
        .skip_unhandled_events = true,       /* a late tick is skipped, not run twice in a row */
    };
    ESP_ERROR_CHECK(esp_timer_create(&args, &s_timer));
    s_t0 = esp_timer_get_time();
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_timer, JOINT_TS_US));
}

static void countdown(void)
{
    for (int s = JOINT_START_DELAY_S; s > 0; s--) {
        ESP_LOGW(TAG, "motor starts in %d s: keep clear of the arm (switch the motor supply off to abort)", s);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

static void log_trips(void)
{
    ESP_LOGI(TAG, "trips: travel %d counts, following error %d counts, current >= %d for %d ms, "
             "current reading older than %d ms (0 = off)",
             JOINT_TRAVEL_LIMIT, JOINT_FOLLOW_MAX, JOINT_ADC_TRIP, JOINT_ADC_TRIP_MS, JOINT_ADC_STALE_MS);
}

/* Logs are printed by busy-waiting on the UART (several seconds for a long log). Sleeping one tick
 * every JOINT_PRINT_PAUSE_LINES lines lets the idle task run, so the task watchdog stays quiet. */
static void print_pause(void)
{
    vTaskDelay(1);
}

/* ---- JOINT_MODE_IDENTIFY ----------------------------------------------------------------------- */

static joint_ident_t s_ident;
static const int8_t s_steps[] = JOINT_IDENT_STEPS_PCT;

static void ident_tick_cb(void *arg)
{
    if (s_ident.done) {
        return;
    }
    int32_t count;
    uint16_t adc;
    uint32_t adc_age_us;
    int64_t now;
    read_inputs(&count, &adc, &adc_age_us, &now);
    const float u = joint_ident_tick(&s_ident, (uint32_t)(now - s_t0), count, adc, adc_age_us);
    if (s_ident.done) {
        motor_trip();                 /* finished or tripped: PWM 0 from now on */
        xTaskNotifyGive(s_task);
    } else {
        motor_apply(u);
    }
}

void joint_identify_task(void *arg)
{
    const joint_ident_cfg_t cfg = {
        .steps_pct = s_steps,
        .n_steps = (int)(sizeof s_steps / sizeof s_steps[0]),
        .lead_ticks = MS_TO_TICKS(JOINT_IDENT_LEAD_MS),
        .on_ticks = MS_TO_TICKS(JOINT_IDENT_ON_MS),
        .off_ticks = MS_TO_TICKS(JOINT_IDENT_OFF_MS),
        .duty_max = JOINT_DUTY_MAX,
        .encoder_sign = JOINT_ENCODER_SIGN,
        .print_pause = print_pause,
    };
    const uint32_t n = joint_ident_ticks(&cfg);
    joint_ident_sample_t *log = heap_caps_malloc(n * sizeof *log, MALLOC_CAP_8BIT);
    if (log == NULL) {
        ESP_LOGE(TAG, "no memory for %" PRIu32 " samples: shorten the steps in joint_config.h", n);
    } else {
        ESP_LOGI(TAG, "IDENTIFY: %d PWM steps of %d ms with %d ms at 0 between them, %" PRIu32 " samples at 1 kHz",
                 cfg.n_steps, JOINT_IDENT_ON_MS, JOINT_IDENT_OFF_MS, n);
        log_trips();
        countdown();
        joint_ident_init(&s_ident, &cfg, &s_safety, log, n);
        s_task = xTaskGetCurrentTaskHandle();
        start_timer(ident_tick_cb);

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        ESP_ERROR_CHECK(esp_timer_stop(s_timer));
        if (s_ident.fault != JOINT_FAULT_NONE) {
            ESP_LOGE(TAG, "stopped early, motor off: %s", joint_fault_text(s_ident.fault));
        }
        ESP_LOGI(TAG, "motor off; printing %" PRIu32 " lines (about %" PRIu32 " s at 115200 baud)",
                 s_ident.n_logged, s_ident.n_logged / 450 + 1);
        joint_ident_print(&s_ident);
        ESP_LOGI(TAG, "done. Save this output to a file and run: python tools/fit_plant.py <file>");
    }
    vTaskDelete(NULL);
}

/* ---- JOINT_MODE_CONTROL ------------------------------------------------------------------------ */

static joint_run_t s_run;

static void control_tick_cb(void *arg)
{
    int32_t count;
    uint16_t adc;
    uint32_t adc_age_us;
    int64_t now;
    read_inputs(&count, &adc, &adc_age_us, &now);
    const float u = joint_run_tick(&s_run, count, adc, adc_age_us);
    const uint32_t events = joint_run_take_events(&s_run);
    if (events & JOINT_EVT_FAULT) {
        motor_trip();
    } else {
        motor_apply(u);
    }
    if (events) {
        xTaskNotify(s_task, events, eSetBits);
    }
}

static void control_banner(const joint_ctrl_cfg_t *c, const joint_run_cfg_t *r)
{
    const float top = c->K * c->duty_max;                               /* counts/s at full PWM */
    const float delay = JOINT_PLANT_DEADTIME + c->vel_tf + JOINT_TS;    /* loop delay [s]       */
    const float pm = 90.0f - 57.2958f * c->wc * delay;                  /* degrees              */
    const float u_peak = r->vmax / c->K + r->amax * c->tau / c->K + c->u_fric;

    ESP_LOGI(TAG, "CONTROL: plant K %.2f counts/s per tick, tau %.1f ms, dead time %.1f ms; top speed %.0f counts/s",
             c->K, c->tau * 1e3f, JOINT_PLANT_DEADTIME * 1e3f, top);
    ESP_LOGI(TAG, "gains: wc %.0f rad/s -> velocity PI kp %.4f ticks per count/s, ki %.3f ticks per count; "
             "position kp %.1f 1/s; feed-forward %.4f ticks per count/s, %.6f per count/s^2, friction %.1f ticks",
             c->wc, c->wc * c->tau / c->K, c->wc / c->K, c->kp_pos, 1.0f / c->K, c->tau / c->K, c->u_fric);
    ESP_LOGI(TAG, "estimated velocity-loop phase margin %.0f deg", pm);
    ESP_LOGI(TAG, "moves: %d x out and back by %" PRId32 " counts, %.0f counts/s (%.0f%% of top speed), %.0f counts/s^2",
             r->n_moves / 2, r->dist, r->vmax, 100.0f * r->vmax / top, r->amax);
    log_trips();
    if (pm < 50) {
        ESP_LOGW(TAG, "phase margin below 50 deg: lower JOINT_WC");
    }
    if (c->kp_pos > 0.26f * c->wc) {
        ESP_LOGW(TAG, "JOINT_KP_POS is above JOINT_WC/4: expect overshoot");
    }
    if (r->vmax > 0.6f * top) {
        ESP_LOGW(TAG, "JOINT_MOVE_VMAX is above 60%% of top speed: little PWM left to correct errors");
    }
    if (u_peak > 0.8f * c->duty_max) {
        ESP_LOGW(TAG, "feed-forward alone needs %.0f of %.0f PWM ticks while accelerating: lower vmax or amax",
                 u_peak, c->duty_max);
    }
}

void joint_control_task(void *arg)
{
    const joint_ctrl_cfg_t ccfg = {
        .K = JOINT_PLANT_K,
        .tau = JOINT_PLANT_TAU,
        .wc = JOINT_WC,
        .kp_pos = JOINT_KP_POS,
        .duty_max = JOINT_DUTY_MAX,
        .vel_tf = JOINT_VEL_TF,
        .u_fric = JOINT_U_FRICTION,
    };
    const joint_run_cfg_t rcfg = {
        .dist = JOINT_MOVE_DIST,
        .vmax = JOINT_MOVE_VMAX,
        .amax = JOINT_MOVE_AMAX,
        .n_moves = 2 * JOINT_MOVE_REPEATS,
        .hold_ticks = MS_TO_TICKS(JOINT_HOLD_MS),
        .settle_ticks = MS_TO_TICKS(JOINT_SETTLE_MS),
        .settle_band = JOINT_SETTLE_BAND,
        .log_every = JOINT_LOG_EVERY,
        .print_pause = print_pause,
    };
    control_banner(&ccfg, &rcfg);
    joint_move_sample_t *log = heap_caps_malloc(JOINT_LOG_CAPACITY * sizeof *log, MALLOC_CAP_8BIT);
    if (log == NULL) {
        ESP_LOGE(TAG, "no memory for the move log: lower JOINT_LOG_CAPACITY");
    } else if (joint_run_init(&s_run, &ccfg, &rcfg, &s_safety, log, JOINT_LOG_CAPACITY) != ESP_OK) {
        ESP_LOGE(TAG, "invalid settings in joint_config.h: K, tau, wc, vmax and amax must be > 0");
    } else {
        countdown();
        s_task = xTaskGetCurrentTaskHandle();
        start_timer(control_tick_cb);
        ESP_LOGI(TAG, "holding position, first move in %d ms", JOINT_HOLD_MS);

        for (;;) {
            uint32_t events = 0;
            xTaskNotifyWait(0, UINT32_MAX, &events, portMAX_DELAY);
            if (events & JOINT_EVT_MOVE_LOGGED) {
                joint_run_print_move(&s_run);      /* the joint holds position meanwhile */
                joint_run_release_log(&s_run);
            }
            if (events & JOINT_EVT_FAULT) {
                ESP_ERROR_CHECK(esp_timer_stop(s_timer));
                joint_run_print_fault(&s_run);
                ESP_LOGE(TAG, "FAULT, motor off until reset: %s", joint_fault_text(s_run.fault));
            }
            if (events & JOINT_EVT_SEQ_DONE) {
                ESP_LOGI(TAG, "all %d moves done; holding position (reset to run again)", rcfg.n_moves);
            }
        }
    }
    vTaskDelete(NULL);
}
