//IMU_SENSOR.H

#include "imu_sensor.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"

#define CHIP_ID 0x00
#define IMU_REG_DATA_START 0x04
#define SPI_READ_BIT 0x80
#define REG_CMD 0x7E
#define REG_SPI_WAKE 0x7F //dummy read switch I2C to SPI
#define REG_IF_CONF 0x6B

#define CHIP_ID_VAL 0xD1


//define actual structures in headers
struct imu_dev_t{
    gpio_num_t cs_pin;
    spi_device_handle_t spi; 
    float gyro_scale;
    float accel_scale;
};

imu* imu_sensor_create(int spi_host, int cs_pin){
    imu *sensor = calloc(1, sizeof(imu));
    if (sensor == NULL) {
        ESP_LOGE("IMU", "OUT OF MEMORY");
        return NULL;
    }
    sensor->cs_pin = (gpio_num_t)cs_pin;
    sensor->gyro_scale = 16.4f; //ADJUST IF NECESSARY (BASED ON DATASHEET)
    sensor->accel_scale = 8192.0f;
    
    //initialize spi interface associated with one sensor
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz = 10 * 1000 * 1000, //10MHz
        .mode = 3, //SCLK idles high and sampled on rising edge
        .spics_io_num = sensor -> cs_pin, //Chip select pin (only one pulled LOW others HIGH)
        .queue_size = 1, //one packet per send
    };

    //log errors specific to that peripheral so that multiple errors across different peripherals don't collide
    esp_err_t err = spi_bus_add_device((spi_host_device_t)spi_host, &dev_cfg, &sensor->spi);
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

esp_err_t imu_sensor_read(imu *sensor, imu_data_t *out_data) {
    ESP_RETURN_ON_FALSE(sensor != NULL && out_data != NULL, ESP_ERR_INVALID_ARG, "imu", "invalid argument");
    return ESP_OK;
};


