/* joint_config.h - everything you change while tuning one joint lives here.
 *
 * Workflow (TUNING.md has the full step-by-step plan):
 *   1. JOINT_MODE_IDENTIFY: open-loop PWM steps, prints a CSV.
 *   2. tools/fit_plant.py on that CSV prints the JOINT_PLANT_* and JOINT_U_FRICTION lines below.
 *   3. JOINT_MODE_CONTROL: closed-loop moves, prints a log and a one-line summary per move.
 *      Raise JOINT_WC, then JOINT_KP_POS, between runs (tools/plot_moves.py plots the log).
 *
 * Units: counts (4x quadrature encoder counts on the motor shaft), counts/s, PWM ticks
 * (0..JOINT_DUTY_MAX), seconds unless the name ends in _MS or _US. */
#pragma once

/* ---- What the firmware does after reset --------------------------------------------------- */
#define JOINT_MODE_LEGACY    0  /* the original experiment: open-loop 35% PWM pulses driven by the
                                   ADC task, log printed after 700 samples. NO safety trips, and the
                                   motor always turns in reverse (the original direction code)     */
#define JOINT_MODE_IDENTIFY  1  /* plant identification: open-loop PWM steps at 1 kHz              */
#define JOINT_MODE_CONTROL   2  /* closed loop: trajectory -> position P -> velocity PI + feed-fwd */
#define JOINT_MODE_IDLE      3  /* motor off: prints the settings and the encoder count. Default,
                                   so a fresh flash never moves the arm                            */

#define JOINT_MODE           JOINT_MODE_IDLE

#if (JOINT_MODE != JOINT_MODE_LEGACY) && (JOINT_MODE != JOINT_MODE_IDENTIFY) && \
    (JOINT_MODE != JOINT_MODE_CONTROL) && (JOINT_MODE != JOINT_MODE_IDLE)
#error "JOINT_MODE must be JOINT_MODE_IDLE, JOINT_MODE_LEGACY, JOINT_MODE_IDENTIFY or JOINT_MODE_CONTROL"
#endif

/* ---- Arming ------------------------------------------------------------------------------------- */
/* In every mode that moves the motor, nothing moves after a reset (flashing, the monitor connecting,
 * a brownout, a crash) until you arm it: type g in the serial monitor, or hold the arm button for
 * 1 s. The countdown below then starts. Travel limits count from where the joint is when armed. */
#define JOINT_ARM_GPIO       0       /* arm button, active low (GPIO 0 = the BOOT button on most
                                        ESP32-S3 boards). -1: console only                           */

/* ---- Hardware ------------------------------------------------------------------------------ */
#define JOINT_DUTY_MAX       624     /* PWM limit [ticks]: 10 MHz / 16 kHz = 625 ticks per period, minus 1 */
#define JOINT_ENCODER_SIGN   (+1)    /* +1 when bdc_motor_forward() makes the encoder count go UP.
                                        The identification run checks this: if fit_plant.py reports a
                                        negative gain, change this to (-1).                          */

/* ---- Plant model: paste the lines tools/fit_plant.py prints --------------------------------- */
/* The two values below are placeholders from the review (a fit to output.txt, whose time column
 * was synthetic). JOINT_MODE_CONTROL refuses to build until JOINT_PLANT_MEASURED is 1, which
 * fit_plant.py prints along with your joint's own values.                                       */
#define JOINT_PLANT_MEASURED 0
#define JOINT_PLANT_K        20.7f   /* speed per PWM tick [counts/s per tick]                      */
#define JOINT_PLANT_TAU      0.0103f /* mechanical time constant [s]                                */
#define JOINT_PLANT_DEADTIME 0.0f    /* pure delay [s]; only used for the phase-margin estimate    */
#define JOINT_U_FRICTION     0.0f    /* PWM ticks added in the direction of motion (Coulomb friction
                                        feed-forward). 0 = off.                                     */

/* ---- Controller gains ------------------------------------------------------------------------ */
#define JOINT_WC             40.0f   /* velocity-loop bandwidth [rad/s]. First run 40, then 80, 120 */
#define JOINT_KP_POS         10.0f   /* position gain [1/s]. Keep it at or below JOINT_WC / 4       */
#define JOINT_VEL_TF         0.002f  /* low-pass on the measured speed [s]                          */

/* ---- Closed-loop test moves (JOINT_MODE_CONTROL) ------------------------------------------- */
/* The joint holds where it is after the countdown, then moves out by JOINT_MOVE_DIST and back,
 * REPEATS times. Positions in the log are relative to that start position.                     */
#define JOINT_MOVE_DIST      2000    /* counts; negative moves the other way first                  */
#define JOINT_MOVE_VMAX      3000.0f /* cruise speed [counts/s]. At most 60% of K * JOINT_DUTY_MAX  */
#define JOINT_MOVE_AMAX      30000.0f/* acceleration [counts/s^2]                                   */
#define JOINT_MOVE_REPEATS   3
#define JOINT_HOLD_MS        500     /* hold at least this long between moves (printing adds time)  */
#define JOINT_SETTLE_MS      500     /* how long each move is logged after the trajectory ends      */
#define JOINT_SETTLE_BAND    10      /* counts: "settled" = within this band of the target          */
#define JOINT_LOG_EVERY      1       /* log every Nth tick (1 = every millisecond)                  */
#define JOINT_LOG_CAPACITY   4000    /* samples per move (24 bytes each)                            */

/* ---- Identification steps (JOINT_MODE_IDENTIFY) ------------------------------------------- */
#define JOINT_IDENT_STEPS_PCT { 20, -20, 40, -40, 60, -60 }   /* PWM in % of JOINT_DUTY_MAX     */
#define JOINT_IDENT_LEAD_MS  300     /* PWM 0 before the first step                                 */
#define JOINT_IDENT_ON_MS    150     /* each step; at least 5x the time constant (fit_plant.py checks).
                                        A step moves the motor about pct x top speed x this time    */
#define JOINT_IDENT_OFF_MS   150     /* PWM 0 between steps, so every step starts from rest         */

/* ---- Safety trips (both new modes). Any trip sets PWM 0 and latches until reset. ------------ */
/* Counts per degree at the joint output = 4 x CPR x gear ratio / 360 (TUNING.md has a table):
 * hip and wrist ~142, shoulder ~263, elbow ~1480. 6000 counts is ~42 deg on the hip but ~4 deg on
 * the elbow. Closed loop also always trips when half PWM or more makes the joint run the wrong way
 * ("reversed": JOINT_ENCODER_SIGN or the motor wires) or hardly move for 50 ms ("stalled": motor
 * supply off, motor or encoder unplugged, joint blocked).                                       */
#define JOINT_START_DELAY_S  5       /* countdown after reset before the motor moves                */
#define JOINT_TRAVEL_LIMIT   6000    /* counts from the start position (after the countdown). 0 = off */
#define JOINT_FOLLOW_MAX     1000    /* counts between reference and position. 0 = off             */
#define JOINT_ADC_TRIP       1900    /* ADS1015 code (full scale 2047): current reading too high... */
#define JOINT_ADC_TRIP_MS    100     /* ...for this long (a stall). JOINT_ADC_TRIP 0 = off          */
#define JOINT_ADC_STALE_MS   50      /* trip when the current reading is older than this. 0 = off
                                        (set 0 to run without the ADS1015 fitted)                   */
/* Closed loop only. Keep these on: they catch what the trips above can't.                       */
#define JOINT_SAT_TRIP_MS    200     /* PWM at its limit this long in a row, or over 20% of the time
                                        for longer: an unstable loop or an impossible move. 0 = off */
#define JOINT_STALL_PWM_PCT  50      /* "stalled": |PWM| at least this % of full scale while the     */
#define JOINT_STALL_MS       50      /* joint hardly moves, this long. Raise the % for a joint that
                                        needs more than half PWM to hold against gravity             */
#define JOINT_REVERSED_PWM_PCT 50    /* "reversed": |PWM| at least this % while the joint runs fast  */
#define JOINT_REVERSED_MS    30      /* the other way, this long (encoder sign or motor wires)       */

/* All the trips above, for joint_safety_t (used by the firmware and tools/host_sim alike). */
#define JOINT_SAFETY_CONFIG {                                             \
    .travel_limit = JOINT_TRAVEL_LIMIT,                                   \
    .follow_max = JOINT_FOLLOW_MAX,                                       \
    .adc_trip = JOINT_ADC_TRIP,                                           \
    .adc_trip_ticks = (uint32_t)JOINT_ADC_TRIP_MS * 1000u / JOINT_TS_US,  \
    .adc_stale_us = (uint32_t)JOINT_ADC_STALE_MS * 1000u,                 \
    .sat_trip_ticks = (uint32_t)JOINT_SAT_TRIP_MS * 1000u / JOINT_TS_US,  \
    .stall_pwm_pct = JOINT_STALL_PWM_PCT,                                 \
    .stall_ticks = (uint32_t)JOINT_STALL_MS * 1000u / JOINT_TS_US,        \
    .reversed_pwm_pct = JOINT_REVERSED_PWM_PCT,                           \
    .reversed_ticks = (uint32_t)JOINT_REVERSED_MS * 1000u / JOINT_TS_US,  \
}

/* ---- Checks ---------------------------------------------------------------------------------- */
#if (JOINT_MODE == JOINT_MODE_CONTROL) && !JOINT_PLANT_MEASURED
#error "JOINT_MODE_CONTROL needs this joint's own motor model: run JOINT_MODE_IDENTIFY and tools/fit_plant.py, and paste the lines it prints (they include JOINT_PLANT_MEASURED 1)"
#endif
#if JOINT_TRAVEL_LIMIT && ((JOINT_MOVE_DIST >= JOINT_TRAVEL_LIMIT) || (-(JOINT_MOVE_DIST) >= JOINT_TRAVEL_LIMIT))
#error "JOINT_MOVE_DIST must be smaller than JOINT_TRAVEL_LIMIT (both in counts; keep a good margin)"
#endif
