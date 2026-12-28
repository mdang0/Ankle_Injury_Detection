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
#define SAMPLE_RATE_HZ 200
#define SAMPLE_PERIOD_S (1.0f / (float)SAMPLE_RATE_HZ) //5ms

void app_main() {

  imu *foot_imu = imu_sensor_create(SPI3_HOST, 32); 
  ESP_LOGE("foot", "passed");
  imu *shin_imu = imu_sensor_create(SPI2_HOST, 5);
  ESP_LOGE("shin", "passed");

  if (foot_imu == NULL) return;
  ESP_LOGE("foot", "not null");
  if (shin_imu == NULL) return;
  ESP_LOGE("shin", "not null");

  ankle_tracker tracker = tracker_create(10.0f);
  if (tracker == NULL) {
    ESP_LOGE("tracker", "failed to initialize");
  }

  imu_data_t shin = {0};
  imu_data_t foot = {0};
  ankle_angles_t angles = {0};

  TickType_t lastWake = xTaskGetTickCount();
  const TickType_t delayTick = pdMS_TO_TICKS(1000 / SAMPLE_RATE_HZ);
  ESP_LOGE("time", "DELAY: %d", 1000 / SAMPLE_RATE_HZ);
  
  
  //Warm Up Phase : Madgwick Filter converge on gravity
  ESP_LOGE("tracker", "STAND STILL IN NEUTRAL STANCE... SETTLING FILTERS...");
  for (int i = 0; i < (SAMPLE_RATE_HZ * 3) / 2; i++){
    if (imu_sensor_read(shin_imu, &shin) && imu_sensor_read(foot_imu, &foot)) {
      tracker_update(tracker, &shin, &foot, SAMPLE_PERIOD_S, &angles);
      if (i % 20 == 0) { // Print every 20th sample (~10 Hz) so UART doesn't bottleneck the loop
        ESP_LOGI("calib", "SHIN g:(%.3f, %.3f, %.3f) a:(%.2f, %.2f, %.2f) | FOOT g:(%.3f, %.3f, %.3f) a:(%.2f, %.2f, %.2f)",
                 shin.gyro.x, shin.gyro.y, shin.gyro.z,
                 shin.accel.x, shin.accel.y, shin.accel.z,
                 foot.gyro.x, foot.gyro.y, foot.gyro.z,
                 foot.accel.x, foot.accel.y, foot.accel.z);
    }
    vTaskDelayUntil(&lastWake, delayTick);
  }
}

  // Lock in neutral standing mounting offset (offset_q)
  if (tracker_calibrate(tracker)){
    ESP_LOGE("tracker", "Calibration complete! Tracking ankle angles");
  }
  tracker_set_beta(tracker, 0.05f);
  // Real-time tracking loop
  int printCounter = 0;
  while (true) {
    if (imu_sensor_read(foot_imu, &foot) && imu_sensor_read(shin_imu, &shin)) {
      if (tracker_update(tracker, &shin, &foot, SAMPLE_PERIOD_S, &angles)){

        if (++printCounter >= 10){
          printCounter = 0;
          ESP_LOGE("ankle", "Roll: %6.2f deg | Pitch: %6.2f deg | Yaw: %6.2f deg\n", 
          angles.roll, angles.pitch, angles.yaw);
        }
      }
    }
                                                            
  vTaskDelayUntil(&lastWake, delayTick);
  
}
}
