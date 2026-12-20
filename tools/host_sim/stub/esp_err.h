/* Minimal stand-ins for the ESP-IDF headers that pid_ctrl and joint_ctrl include (host build only). */
#pragma once
typedef int esp_err_t;
#define ESP_OK              0
#define ESP_FAIL            -1
#define ESP_ERR_NO_MEM      0x101
#define ESP_ERR_INVALID_ARG 0x102
