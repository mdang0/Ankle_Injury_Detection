#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "driver/spi_common.h"
#include "imu_sensor.h"
#define BUFFER_SIZE = 256


void app_main() {
  imu* foot_imu = imu_sensor_create(SPI1_HOST, GPIO_NUM_21);
  imu* ankle_imu = imu_sensor_create(SPI2_HOST, GPIO_NUM_22);
  imu_sensor_update(foot_imu);
  float num = imu_sensor_read(foot_imu);
  printf("%f\n", num);
  printf("VUILS TEST 2!\n");
  while (true) {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

