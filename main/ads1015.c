#include <inttypes.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"   
#include "ads1015.h"
#include "motor_pid.h"
#include "joint_modes.h"
#include "joint_config.h"

static const char *TAG = "sigmaDeltaADC";

i2c_master_bus_config_t i2c_mst_config = {
    .clk_source = I2C_CLK_SRC_DEFAULT,
    .i2c_port = I2C_PORT,
    .scl_io_num = I2C_MASTER_SCL_IO,
    .sda_io_num = I2C_MASTER_SDA_IO,
    .glitch_ignore_cnt = 7,        
};

i2c_device_config_t dev_cfg = {
    .dev_addr_length = I2C_ADDR_BIT_LEN_7,
    .device_address = ADS1X15_ADDRESS, //addr connected gnd
    .scl_speed_hz = 400000,
};  

i2c_master_bus_handle_t bus_handle;
i2c_master_dev_handle_t dev_handle;

// Error codes are returned as they are: OR-ing two esp_err_t values (ret |= ...) gives a
// meaningless code, so each step returns on its first failure.
int init_i2c() {
    esp_err_t ret = i2c_new_master_bus(&i2c_mst_config, &bus_handle);
    if (ret != ESP_OK) {
        return ret;
    }
    return i2c_master_bus_add_device(bus_handle, &dev_cfg, &dev_handle);
};

/// @brief Read 16bit value from the specified register
/// @param reg Register address to read 
/// @param data_rd Read value 2 bytes long
/// @return ESP_OK if success, ESP_ERR_INVALID_ARG/ESP_ERR_TIMEOUT otherwise
int read_register(const uint8_t reg, uint8_t *data_rd) {
    esp_err_t ret = i2c_master_transmit(dev_handle, &reg, 1, 500);
    if (ret != ESP_OK) {
        return ret;
    }
    return i2c_master_receive(dev_handle, data_rd, 2, 500);
}

int write_register(uint8_t reg, uint16_t data_wr) {
    const uint8_t buffer[3] = {reg, data_wr >> 8, data_wr & 0xFF};

    return i2c_master_transmit(dev_handle, buffer, 3, 500);
}

/// @brief Read the latest conversion
/// @param result 0..2047; left unchanged when the read fails
/// @return ESP_OK, or the I2C error
int read_adc(uint16_t * result) {
  // Read the conversion results
  uint8_t buffer[2] = {0};
  esp_err_t ret = read_register(ADS1X15_REG_POINTER_CONVERT, buffer);
  if (ret != ESP_OK) {
    return ret;
  }
  // 12-bit two's complement in bits 15..4. Near 0 V the reading can be slightly negative; read as
  // unsigned that became ~4095 (and the "returned 1 instead" was overwritten on the next line),
  // a full-scale spike whenever the current was zero.
  int value = (buffer[0] << 8) | buffer[1];
  if (value & 0x8000) {
    value -= 0x10000;
  }
  value /= 16;                                  // exact: the 4 low bits are always 0
  *result = (value < 0) ? 0 : (uint16_t)value;  // the current output is unipolar: clamp the offset at 0
  return ESP_OK;
}


int config_adc() {
  esp_err_t ret;
  uint16_t config =
      ADS1X15_REG_CONFIG_CQUE_1CONV |                                    
      ADS1X15_REG_CONFIG_CLAT_NONLAT |      
      ADS1X15_REG_CONFIG_CPOL_ACTVLOW |
      ADS1X15_REG_CONFIG_CMODE_TRAD |  
      ADS1X15_REG_CONFIG_PGA_0_256V |
      RATE_ADS1015_3300SPS |
      ADS1X15_REG_CONFIG_MUX_SINGLE_0 |
      ADS1X15_REG_CONFIG_MODE_CONTIN |
      ADS1X15_REG_CONFIG_OS_SINGLE;


      //"The conversion-ready function of the ALERT/RDY pin is enabled by setting the Hi_thresh register MSB to 1b and the Lo_thresh register MSB to 0b. "
  //set low and high threshold registers:
  if ((ret = write_register(ADS1X15_REG_POINTER_LOWTHRESH, 0)) != ESP_OK ||
      (ret = write_register(ADS1X15_REG_POINTER_HITHRESH, 0x8000)) != ESP_OK) {
    return ret;
  }

  // Write config register to the ADC
  return write_register(ADS1X15_REG_POINTER_CONFIG, config);
}

static TaskHandle_t xTaskToNotify = NULL;
static const UBaseType_t xArrayIndex = 0;

static void adcpin_isr(void *arg) {     
    
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;          
    configASSERT( xTaskToNotify != NULL );
    vTaskNotifyGiveIndexedFromISR( xTaskToNotify,
                        xArrayIndex,
                        &xHigherPriorityTaskWoken );   
    
    if (xHigherPriorityTaskWoken == pdTRUE) {
        portYIELD_FROM_ISR();
    }        
}

int set_RDY_interrupt() {
    configASSERT( xTaskToNotify == NULL );
    xTaskToNotify = xTaskGetCurrentTaskHandle();

    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_NEGEDGE, 
        .mode = GPIO_MODE_INPUT,        
        .pin_bit_mask = (1ULL << GPIO_NUM_3),
    };
    esp_err_t ret;
    if ((ret = gpio_config(&io_conf)) != ESP_OK ||
        (ret = gpio_install_isr_service(0)) != ESP_OK) {
        return ret;
    }
    return gpio_isr_handler_add(GPIO_NUM_3, adcpin_isr, NULL);
}

// Latest reading, for the over-current trip of the identification and closed-loop modes.
static portMUX_TYPE latest_mux = portMUX_INITIALIZER_UNLOCKED;
static uint16_t latest_value = 0;
static int64_t latest_time_us = 0;

void ads1015_get_latest(uint16_t *value, int64_t *time_us) {
    taskENTER_CRITICAL(&latest_mux);
    *value = latest_value;
    *time_us = latest_time_us;
    taskEXIT_CRITICAL(&latest_mux);
}

void run_ads1015adc(void *args) {
    // Each step is checked: before, only the last call's result reached the check below.
    esp_err_t ret;
    if ((ret = init_i2c()) != ESP_OK ||
        (ret = set_RDY_interrupt()) != ESP_OK ||
        (ret = config_adc()) != ESP_OK) {
        ESP_LOGE(TAG,"Error initializing the ADS1015: %s", esp_err_to_name(ret));
        vTaskDelay(portMAX_DELAY);   // nothing to read; the new modes trip on the stale reading
    }

    uint16_t adc_value = 0;
    uint32_t read_errors = 0, timeouts = 0;
    int64_t last_report_us = esp_timer_get_time();

    while (true)
    {
        // one notification per conversion-ready pulse (3300 per second)
        uint32_t ulNotificationValue = ulTaskNotifyTakeIndexed( xArrayIndex,
                                                   pdFALSE,
                                                   pdMS_TO_TICKS(100) );
        if(ulNotificationValue < 1) {
            timeouts++;     // no ALERT/RDY pulse for 100 ms
        } else {
            // Errors are counted per sample: "ret |=" kept an old error forever and then
            // logged on every sample, 3300 times a second.
            if (read_adc(&adc_value) == ESP_OK) {
                const int64_t now = esp_timer_get_time();
                taskENTER_CRITICAL(&latest_mux);
                latest_value = adc_value;
                latest_time_us = now;
                taskEXIT_CRITICAL(&latest_mux);
            } else {
                read_errors++;
            }
            if (JOINT_MODE == JOINT_MODE_LEGACY && joint_legacy_armed()) {
                executePid(adc_value);   // the original experiment runs at the ADC rate, once armed
            }
        }

        // if(printcounter++ > 500 && false) {
        //     volt = adcbuffer[buffer_pos].readvalue * 125e-7; //.256mv pp
        //     amp = volt * 220; //amp = volt * 220r
        //     ampPower = amp / 2.2; // tb9051
        //     ESP_LOGI(TAG, "adcval = %u, volt: %f, ampPower %f \n", adcbuffer[buffer_pos].readvalue, volt, ampPower);
        //     printcounter = 0;
        // }

        // report problems at most once a second (the old 4000-sample stop is gone: the new modes
        // need the reading for as long as they run)
        const int64_t now = esp_timer_get_time();
        if ((read_errors || timeouts) && now - last_report_us > 1000000) {
            ESP_LOGE(TAG, "last second: %" PRIu32 " read errors, %" PRIu32 " x 100 ms without a conversion",
                     read_errors, timeouts);
            read_errors = 0;
            timeouts = 0;
            last_report_us = now;
        }
    }
}
