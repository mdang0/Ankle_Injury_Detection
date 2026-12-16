//IMU_SENSOR.H

#include "imu_sensor.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"

//define actual structures in headers
struct IMUSensor{
    float data;
    gpio_num_t cs_pin;
    spi_device_handle_t spi; 
  
};

imu* imu_sensor_create(gpio_num_t cs_pin){
    imu *sensor = calloc(1, sizeof(imu));
    if (sensor == NULL) {
        ESP_LOGE("IMU", "OUT OF MEMORY");
        return NULL;
    }
    sensor->cs_pin = cs_pin;
    
    //initialize spi interface associated with one sensor
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 10 * 1000 * 1000, //10MHz
        .mode = 3, //SCLK idles high and sampled 
        .spics_io_num = sensor -> cs_pin, //Chip select pin (only one selected others pulled LOW)
        .queue_size = 1, //one packet per send
    };

    //log errors specific to that peripheral so that multiple errors across different peripherals don't collide
    esp_err_t err = spi_bus_add_device(SPI2_HOST, &dev_cfg, &sensor->spi);
    if (err != ESP_OK) {
        ESP_LOGE("IMU", "spi_bus_add_device failed %s", esp_err_to_name(err));
        free(sensor);
        return NULL;
    };
    
    return sensor;
};

//free memory to prevent leaks and undefined behavior
esp_err_t imu_sensor_destroy(imu *sensor){
    if (sensor == NULL) return ESP_OK; //safe and free(NULL)

    if (sensor->spi != NULL) {
        esp_err_t err = spi_bus_remove_device(sensor->spi);
        if (err != ESP_OK) return err;
    }
    free(sensor);
    return ESP_OK;
};

float imu_sensor_read(imu *sensor) {
    return sensor->data;
};

void imu_sensor_update(imu *sensor) {
    //refresh or retrieve data each SCLK rising edge
    sensor->data += 0.5;
}
