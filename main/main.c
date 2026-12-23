#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "imu_sensor.h"
#include "kinematics.h"
#define BUFFER_SIZE 256


void app_main() {

  imu *foot_imu = imu_sensor_create(32); 
  ESP_LOGE("foot", "passed");
  imu *shin_imu = imu_sensor_create(5);
  ESP_LOGE("shin", "passed");

  if (foot_imu == NULL) return;
  ESP_LOGE("foot", "not null");
  if (shin_imu == NULL) return;
  ESP_LOGE("shin", "not null");
  imu_data_t shin = {0};
  imu_data_t foot = {0};
  
  while (true) {
    if (imu_sensor_read(foot_imu, &foot)) {
    printf("F Gyro Z: %f, F Acc Z: %f\n", foot.gyro.z, foot.accel.z);
    }
  
    if (imu_sensor_read(shin_imu, &shin)) {
    printf("S Gyro Z: %f, S Acc Z: %f", shin.gyro.z, shin.accel.z);

    }
  
                                                                
    
  vTaskDelay(pdMS_TO_TICKS(100));
  }
}

