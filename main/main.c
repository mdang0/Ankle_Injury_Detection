#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stdio.h>
#define BUFFER_SIZE = 256;
void app_main() {
  printf("Hello, Wokwi!\n");
  while (true) {
    vTaskDelay(1000 / portTICK_PERIOD_MS);
  }
}

