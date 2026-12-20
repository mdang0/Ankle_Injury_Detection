#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "imu_sensor.h"
#define BUFFER_SIZE 256


void app_main() {

  imu *foot_imu = imu_sensor_create(32); 
  //esp_err_t ankle_imu = imu_sensor_create(SPI2_HOST, 22);
  if (foot_imu == NULL) return;

 
  imu_data_t data = {0};
  
  while (true) {
    if (imu_sensor_read(foot_imu, &data) == ESP_OK) {
      printf("Gyro X: %.2f | Accel X: %.2f\n", data.gyro.x, data.accel.x);
    }
  
                                                                
    
  vTaskDelay(pdMS_TO_TICKS(10));
  }
}

