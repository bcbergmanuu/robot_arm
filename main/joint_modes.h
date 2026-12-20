/* joint_modes.h - the identification and closed-loop modes (JOINT_MODE in joint_config.h).
 * Each is one FreeRTOS task: it prints the settings, counts down, starts the 1 kHz esp_timer that
 * runs joint_seq.c, and prints the logs whenever the timer callback says one is complete. */
#pragma once

void joint_identify_task(void *arg);
void joint_control_task(void *arg);
