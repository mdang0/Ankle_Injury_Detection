#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#include <imu_sensor.h>

#define BUFFER_SIZE = 256;

typedef struct {
    int32_t data;
} Singleton;


void app_main() {
  printf("Hello, Wokwi!\n");
  while (true) {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

