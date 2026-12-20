#include <stdio.h>
#include "motor_pid.h"
#include "esp_log.h"
#include "driver/gpio.h"   
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "task_handles.h"
#include "motion_control.h"
#include "ads1015.h"
#include "joint_config.h"

static const char *TAG = "main";


void app_main(void)
{      
      static const char *mode_names[] = {
            "LEGACY: the original open-loop pulse test",
            "IDENTIFY: open-loop PWM steps for tools/fit_plant.py",
            "CONTROL: closed-loop moves",
            "IDLE: motor off",
      };
      ESP_LOGI(TAG, "JOINT_MODE %d, %s (set it in main/joint_config.h)", JOINT_MODE, mode_names[JOINT_MODE]);
      motor_pid_control_init();
      createSystemTasks();
   
      vTaskDelay(portMAX_DELAY);
      //Never call vTaskStartScheduler() in ESP32 applications because the Espressif ESP-IDF startup process starts the FreeRTOS scheduler automatically
}