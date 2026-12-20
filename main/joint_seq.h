/* joint_seq.h - the two test sequences that run on the 1 kHz tick, and the safety trips they share:
 *   - identification: open-loop PWM steps, logged for tools/fit_plant.py
 *   - closed-loop moves: out and back with joint_ctrl, logged with per-move metrics for
 *     tools/plot_moves.py
 * Plain C (no ESP-IDF calls), so tools/host_sim runs exactly this code against a simulated motor.
 * The ESP-IDF side (timer, tasks, printing) is in joint_modes.c.
 *
 * Threading: *_tick() and joint_run_take_events() run in the timer callback. The print functions
 * run in a low-priority task, only after an event says the log is complete; the log is handed
 * back with joint_run_release_log(). */
#pragma once
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include "joint_ctrl.h"

/* ---- Safety trips ---------------------------------------------------------------------------- */
typedef enum {
    JOINT_FAULT_NONE = 0,
    JOINT_FAULT_ADC_STALE,     /* no fresh current reading: ADS1015, its wiring or its task stopped */
    JOINT_FAULT_TRAVEL,        /* position beyond the travel limit                                  */
    JOINT_FAULT_FOLLOWING,     /* reference and position too far apart: wrong sign, stall, blocked  */
    JOINT_FAULT_OVERCURRENT,   /* current reading at/above the trip level for too long (stall)      */
    JOINT_FAULT_REVERSED,      /* closed loop: the joint runs fast against a large PWM               */
    JOINT_FAULT_STALLED,       /* closed loop: large PWM, but the encoder count hardly moves         */
    JOINT_FAULT_SATURATED,     /* closed loop: PWM at its limit too much of the time (unstable loop) */
} joint_fault_t;

typedef struct {
    int32_t  travel_limit;     /* counts from the start position; 0 = off                  */
    int32_t  follow_max;       /* counts between reference and position; 0 = off           */
    uint16_t adc_trip;         /* ADS1015 code; 0 = off                                    */
    uint32_t adc_trip_ticks;   /* ticks the reading may stay at/above adc_trip             */
    uint32_t adc_stale_us;     /* maximum age of the current reading; 0 = off              */
    uint32_t sat_trip_ticks;   /* closed loop: ticks at the PWM limit before a trip (a leaky
                                  count: +4 per tick at the limit, -1 per tick below it, so it
                                  also trips when the PWM is at the limit over 20% of the time
                                  for long); 0 = off                                         */
    uint8_t  stall_pwm_pct;    /* closed loop "stalled": |PWM| at or above this % of full scale */
    uint32_t stall_ticks;      /* ...with hardly any speed, for this many ticks. 0 % = off      */
    uint8_t  reversed_pwm_pct; /* closed loop "reversed": |PWM| at or above this % ...          */
    uint32_t reversed_ticks;   /* ...while running fast the other way, this long. 0 % = off     */
    uint32_t oc_ticks;         /* internal: consecutive ticks at/above adc_trip            */
} joint_safety_t;

/* follow_err may be NULL when there is no reference (identification). */
joint_fault_t joint_safety_check(joint_safety_t *s, int32_t pos, const float *follow_err,
                                 uint16_t adc, uint32_t adc_age_us);
const char   *joint_fault_name(joint_fault_t f);   /* one word, used in the CSV markers */
const char   *joint_fault_text(joint_fault_t f);   /* a sentence with the likely causes  */

/* ---- Arming --------------------------------------------------------------------------------------- */
/* After every reset (flashing, the monitor connecting, a brownout, a crash) the motor stays off until
 * someone arms it: 'g' typed on the console, or the arm button held for JOINT_ARM_HOLD_MS. A stray
 * byte or a short or bouncing contact does nothing, and neither does a button that reads pressed from
 * the start (stuck, shorted or floating): a press counts only after the button was seen released. */
#define JOINT_ARM_KEY     'g'
#define JOINT_ARM_HOLD_MS 1000u

typedef struct { uint32_t held_ms; bool seen_released; } joint_arm_t;

/* ch: a byte read from the console, or -1 for none; button_down: the arm button's state now;
 * dt_ms: time since the previous call. Returns true once armed. */
bool joint_arm_update(joint_arm_t *a, int ch, bool button_down, uint32_t dt_ms);

/* The console UART is written by busy-waiting: a log of a few thousand lines takes several seconds,
 * and the task watchdog (5 s) warns when the idle task can't run that long. The firmware sets
 * print_pause to a one-tick sleep; it is called after every JOINT_PRINT_PAUSE_LINES lines. */
#define JOINT_PRINT_PAUSE_LINES 32

/* ---- Identification: open-loop PWM steps ---------------------------------------------------- */
typedef struct { uint32_t t_us; int32_t pos; int16_t pwm; uint16_t adc; } joint_ident_sample_t;

typedef struct {
    const int8_t *steps_pct;   /* PWM of each step in % of duty_max; the sign is the direction */
    int      n_steps;
    uint32_t lead_ticks, on_ticks, off_ticks;
    float    duty_max;
    int      encoder_sign;     /* JOINT_ENCODER_SIGN, printed in the log for fit_plant.py      */
    void   (*print_pause)(void); /* optional, called every JOINT_PRINT_PAUSE_LINES log lines   */
} joint_ident_cfg_t;

typedef struct {
    joint_ident_cfg_t cfg;
    joint_safety_t safety;
    joint_ident_sample_t *log;
    uint32_t log_cap, n_logged;
    uint32_t k, total_ticks;
    int32_t  pos0;
    bool     done;             /* finished or tripped: PWM stays 0 from now on */
    joint_fault_t fault;
} joint_ident_t;

uint32_t joint_ident_ticks(const joint_ident_cfg_t *cfg);   /* samples in a full run (log size) */
void     joint_ident_init(joint_ident_t *s, const joint_ident_cfg_t *cfg, const joint_safety_t *safety,
                          joint_ident_sample_t *log, uint32_t log_cap);
/* count: encoder count with JOINT_ENCODER_SIGN applied. Returns the PWM to apply [signed ticks]. */
float    joint_ident_tick(joint_ident_t *s, uint32_t t_us, int32_t count, uint16_t adc, uint32_t adc_age_us);
void     joint_ident_print(const joint_ident_t *s);

/* ---- Closed-loop moves ------------------------------------------------------------------------ */
typedef struct { int32_t t_ms, p_ref, pos, v_ref, vel; int16_t u; uint16_t adc; } joint_move_sample_t;

typedef struct {
    int32_t  dist;             /* counts, signed: moves go start -> start+dist -> start ...  */
    float    vmax, amax;       /* counts/s, counts/s^2                                       */
    int      n_moves;          /* out and back = 2 moves                                     */
    uint32_t hold_ticks;       /* minimum hold before each move                              */
    uint32_t settle_ticks;     /* logging after the trajectory ends                          */
    int32_t  settle_band;      /* counts                                                     */
    uint32_t log_every;        /* log every Nth tick                                         */
    void   (*print_pause)(void); /* optional, called every JOINT_PRINT_PAUSE_LINES log lines   */
} joint_run_cfg_t;

typedef struct {
    int32_t  max_follow;       /* max |p_ref - pos| while the trajectory runs [counts]        */
    int32_t  overshoot;        /* max travel past the target after the trajectory [counts]    */
    int32_t  final_err;        /* pos - target at the end of the settle window [counts]       */
    uint32_t settle_ms;        /* after the trajectory, until pos stays within the band       */
    bool     settled;          /* within the band at the end of the window                    */
    int32_t  max_u;            /* max |PWM| [ticks]                                           */
    uint32_t sat_ms;           /* time at the PWM limit                                       */
    uint16_t max_adc;          /* highest current reading                                     */
    int32_t  rest_u;           /* PWM at the end of the window: effort to hold (gravity etc.) */
    uint32_t sat_ticks, outside_ticks;   /* internal */
} joint_move_metrics_t;

enum { JOINT_EVT_MOVE_LOGGED = 1u << 0, JOINT_EVT_FAULT = 1u << 1, JOINT_EVT_SEQ_DONE = 1u << 2 };

typedef struct {
    joint_ctrl_t     ctrl;
    joint_ctrl_cfg_t ccfg;
    joint_run_cfg_t  cfg;
    joint_safety_t   safety;
    joint_traj_t     traj;
    joint_move_sample_t *log;
    uint32_t log_cap, n_logged;
    bool     log_truncated;
    atomic_int log_busy;       /* 1 while the printing task owns the log               */
    int      state, move;      /* move: index of the current or last move (-1: none)   */
    uint32_t k, traj_ticks;    /* ticks since the move (or hold) started; trajectory   */
    uint32_t ticks;            /* ticks since the start                                */
    uint32_t reversed_ticks;   /* consecutive ticks running against the PWM            */
    uint32_t stalled_ticks;    /* consecutive ticks with a large PWM and no speed      */
    uint32_t sat_level;        /* leaky count for the saturation trip                  */
    float    target;           /* target of the current or last move [counts]          */
    int32_t  count_prev;
    bool     started;
    joint_move_metrics_t m;
    joint_fault_t fault;
    bool     fault_logged;     /* the trip happened while logging (a move, or the first hold) */
    bool     fault_in_move;    /* the trip happened during a move (not while holding)          */
    int32_t  fault_pos, fault_ref;
    uint16_t fault_adc;
    uint32_t events;
} joint_run_t;

/* Returns ESP_ERR_INVALID_ARG for bad gains (see joint_ctrl_init) or vmax/amax <= 0. */
esp_err_t joint_run_init(joint_run_t *r, const joint_ctrl_cfg_t *ccfg, const joint_run_cfg_t *cfg,
                         const joint_safety_t *safety, joint_move_sample_t *log, uint32_t log_cap);
/* count: encoder count with JOINT_ENCODER_SIGN applied; dt: measured time since the previous tick
 * [s]. Returns the PWM to apply [signed ticks]. */
float    joint_run_tick(joint_run_t *r, int32_t count, float dt, uint16_t adc, uint32_t adc_age_us);
uint32_t joint_run_take_events(joint_run_t *r);   /* JOINT_EVT_* bits raised since the last call */
void     joint_run_print_move(const joint_run_t *r);
void     joint_run_print_fault(const joint_run_t *r);
void     joint_run_release_log(joint_run_t *r);   /* printing done: the next move may start */
