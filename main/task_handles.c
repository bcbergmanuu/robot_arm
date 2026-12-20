
#include <stdio.h>
#include <stdlib.h>
#include "motor_pid.h"
#include "esp_log.h"
#include "driver/gpio.h"   
#include "task_handles.h"
#include "ads1015.h"
#include "motion_control.h"
#include "joint_config.h"
#include "joint_modes.h"

static const char *TAG = "task_handles";

TaskHandle_t taskHandle_adc = NULL, taskHandle_mode = NULL;

// Was ESP_ERROR_CHECK(xTaskCreate(...) != pdPASS): it worked only because "!= pdPASS" happens to be
// 0 on success. This says what it means.
static void create_task(TaskFunction_t fn, const char *name, uint32_t stack, UBaseType_t prio, TaskHandle_t *handle) {
      if (xTaskCreate(fn, name, stack, NULL, prio, handle) != pdPASS) {
            ESP_LOGE(TAG, "could not create task %s", name);
            abort();
      }
}

void createSystemTasks() {

      // ADS1015 current reading. In JOINT_MODE_LEGACY it also runs the experiment (executePid) at the
      // ADC rate; in the other modes it only feeds the over-current trip.
      create_task(run_ads1015adc, "ads1015", 4096, 9, &taskHandle_adc);

      // The new modes run their control on a 1 kHz esp_timer; this task prints their logs.
      if (JOINT_MODE == JOINT_MODE_IDENTIFY) {
            create_task(joint_identify_task, "identify", 4096, 3, &taskHandle_mode);
      } else if (JOINT_MODE == JOINT_MODE_CONTROL) {
            create_task(joint_control_task, "control", 4096, 3, &taskHandle_mode);
      } else if (JOINT_MODE == JOINT_MODE_LEGACY) {
            create_task(joint_legacy_arm_task, "legacy_arm", 4096, 3, &taskHandle_mode);
      } else {
            create_task(joint_idle_task, "idle", 4096, 3, &taskHandle_mode);
      }

      // ESP_ERROR_CHECK(xTaskCreate(
      //       motor_position_loop,
      //       "motorPosition",
      //       4096,
      //       NULL,
      //       10,
      //       NULL
      // ) != pdPASS);
 
}
