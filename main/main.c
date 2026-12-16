#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <imu_sensor.h>

#define BUFFER_SIZE = 256


void app_main() {
  imu* sensor = imu_sensor_create();
  imu_sensor_update(sensor);
  float num = imu_sensor_read(sensor);
  printf("%f\n", num);
  printf("VUILS TEST 2!\n");
  while (true) {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

