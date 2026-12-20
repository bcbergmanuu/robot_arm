#ifndef motor_pid_
#define motor_pid_

#include "bdc_motor.h"
#include "driver/pulse_cnt.h"
#include "pid_ctrl.h"


enum pid_controls {    
    pid_torque,
    pid_velocity,
    pid_position,    
    pid_control_count,
};

typedef struct {
    bdc_motor_handle_t motor;
    pcnt_unit_handle_t pcnt_encoder;
    pid_ctrl_block_handle_t pid_controls[pid_control_count];  
    
    int position_measured;
    uint16_t torque_measured;
    float position_target, velocity_target, target_torque, pwm_speedvalue, velocity_measured;    
} motor_control_context_t;



typedef struct
{
    int position;
    float velocity;
    float current;

    //debug, remove after
    int pwmspeed;
} controls;

void set_controls(controls c);
void executePid(uint16_t adc_value);
int motor_pid_control_init();

// Used by the identification and closed-loop modes (joint_modes.c), from the 1 kHz timer only.
int32_t encoder_get_count(void);  // running encoder count since power-up (never cleared, raw sign)
void motor_apply(float u);        // signed PWM ticks: >= 0 bdc_motor_forward(), < 0 reverse; clamped
                                  // to JOINT_DUTY_MAX; does nothing after motor_trip()
void motor_trip(void);            // PWM 0 and both driver inputs held low, latched until reset

#endif