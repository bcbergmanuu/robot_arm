/* joint_modes.h - the identification and closed-loop modes (JOINT_MODE in joint_config.h).
 * Each is one FreeRTOS task: it prints the settings, counts down, starts the 1 kHz esp_timer that
 * runs joint_seq.c, and prints the logs whenever the timer callback says one is complete. */
#pragma once

#include <stdbool.h>

void joint_identify_task(void *arg);
void joint_control_task(void *arg);
void joint_idle_task(void *arg);      /* JOINT_MODE_IDLE: motor off, prints the encoder count       */
void joint_legacy_arm_task(void *arg);/* JOINT_MODE_LEGACY: waits for arming, then lets the ADC task
                                         run the original experiment                                */
bool joint_legacy_armed(void);
