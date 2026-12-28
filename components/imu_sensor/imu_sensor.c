//IMU_SENSOR.C

#include "imu_sensor.h"
#include <stdlib.h>
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_check.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define CHIP_ID 0x00
#define REG_DATA_START 0x0C
#define SPI_READ_BIT 0x80
#define REG_CMD 0x7E
#define REG_SPI_WAKE 0x7F //dummy read switch I2C to SPI


#define CHIP_ID_VAL 0xD1
#define CMD_ACC_NORMAL 0x11 //value
#define CMD_GYR_NORMAL 0x15 // value
#define GYRO_BIAS_SAMPLE 100


//define actual structures in headers
struct imu_dev_t{
    gpio_num_t cs_pin;
    spi_device_handle_t spi; 
    float gyro_scale;
    float accel_scale;
    vec3_t gyro_bias;
};

// read a specific byte from data register
static esp_err_t read_reg(spi_device_handle_t spi, uint8_t reg, uint8_t *val) {
        
    spi_transaction_t t = {
        .length = 16,
        .flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .tx_data = {(uint8_t)(reg | SPI_READ_BIT), 0x00},
       
    };
    ESP_RETURN_ON_ERROR(spi_device_polling_transmit(spi, &t), "imu", "Reg read failed");
    *val = t.rx_data[1];
    return ESP_OK;
}

static esp_err_t write_reg(spi_device_handle_t spi, uint8_t reg, uint8_t val) {
    uint8_t tx[2] = { reg & 0x7F, val}; //bit 7 = 0 for SPI write
    spi_transaction_t t = {
        .length = 16,
        .tx_buffer = tx,
    };
    return spi_device_polling_transmit(spi, &t);
}

static bool is_bus_init[SOC_SPI_PERIPH_NUM] = {false};
imu *imu_sensor_create(int host, int cs_pin) {
    imu *sensor = calloc(1, sizeof(imu));
    if (sensor == NULL) {
        ESP_LOGE("IMU", "OUT OF MEMORY");
        return NULL;
    }
    
    sensor->cs_pin = (gpio_num_t)cs_pin;
    sensor->gyro_scale = 16.4f; //ADJUST IF NECESSARY (BASED ON DATASHEET)
    sensor->accel_scale = 16384.0f;

    
    if (host < 0 || host >= SOC_SPI_PERIPH_NUM) {
        ESP_LOGE("host", "invalid host selection");
        return NULL;
    }
    if (!is_bus_init[host]) {

        spi_bus_config_t bus_cfg = {
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
    
        };
        if (host == SPI3_HOST){
            bus_cfg.miso_io_num = 25;
            bus_cfg.mosi_io_num = 23;
            bus_cfg.sclk_io_num = 18;
        } else if (host == SPI2_HOST) {
            bus_cfg.miso_io_num = 26;
            bus_cfg.mosi_io_num = 13;
            bus_cfg.sclk_io_num = 14;
        } else {
            ESP_LOGE("imu", "host selection not valid");
            return NULL;
        }
        esp_err_t err_init = spi_bus_initialize(host, &bus_cfg, SPI_DMA_CH_AUTO);
        

        if (err_init != ESP_OK) {
            ESP_LOGE("IMU", "spi_bus_init_device failed %s", esp_err_to_name(err_init));
            free(sensor);
            return NULL;
        } else {
                is_bus_init[host] = true;
        }
    }  

        
    //initialize spi interface associated with one sensor
    spi_device_interface_config_t dev_cfg = {
        .clock_speed_hz =  100 * 1000, //10MHz
        .mode = 0, //SCLK idles high and sampled on rising edge
        .spics_io_num = sensor -> cs_pin, //Chip select pin (only one pulled LOW others HIGH)
        .queue_size = 1, //one packet per send
    };
    
   
    //log errors specific to that peripheral so that multiple errors across different peripherals don't collide
    esp_err_t err_add = spi_bus_add_device(host, &dev_cfg, &sensor->spi);
    if (err_add != ESP_OK) {
        ESP_LOGE("IMU", "spi_bus_add_device failed %s", esp_err_to_name(err_add));
        free(sensor);
        return NULL;
    };
    
    // Create dummy read of 0x7F switch from I2C to SPI
    uint8_t dummy = 0;
    read_reg(sensor->spi, REG_SPI_WAKE, &dummy);
    vTaskDelay(pdMS_TO_TICKS(10));   

    // Verify chip id (0xD1)
    uint8_t chip_id = 0;
    if (read_reg(sensor->spi, CHIP_ID, &chip_id) != ESP_OK || chip_id != CHIP_ID_VAL) {
        ESP_LOGE("imu", "unexpected BMI160 chip id: 0x%02X (EXP 0xD1)", chip_id);
        spi_bus_remove_device(sensor->spi);
        free(sensor);
        return NULL;
    }; 

    // Wake up gyro and accelerometer from suspend into normal mode
    write_reg(sensor->spi, REG_CMD, CMD_ACC_NORMAL);
    vTaskDelay(pdMS_TO_TICKS(5)); //acc startup ~3.8ms
    write_reg(sensor->spi, REG_CMD, CMD_GYR_NORMAL);
    vTaskDelay(pdMS_TO_TICKS(85)); //gyro startup ~80ms

    // Measure stationary zero-rate gyroscope bias
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    int valid_samples = 0;
    imu_data_t sample = { 0 };
    for (int i = 0; i < GYRO_BIAS_SAMPLE; i++){
        if (imu_sensor_read(sensor, &sample)) {
            sum_gx += sample.gyro.x;
            sum_gy += sample.gyro.y;
            sum_gz += sample.gyro.z;
            valid_samples ++;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    if (valid_samples > 0){
        sensor->gyro_bias.x = sum_gx / (float)valid_samples;
        sensor->gyro_bias.y = sum_gy / (float)valid_samples;
        sensor->gyro_bias.z = sum_gz / (float)valid_samples;
    }
    return sensor;
};


//free memory to prevent leaks and undefined behavior
// Remove sensor from bus -> free 
bool imu_sensor_destroy(imu *sensor){
    if (sensor == NULL) return true; //safe and free(NULL)

    if (sensor->spi != NULL) {
        esp_err_t err = spi_bus_remove_device(sensor->spi);
        if (err != ESP_OK) {
            ESP_LOGE("imu", "SPI remove failed on CS %d: %s", sensor->cs_pin, esp_err_to_name(err));
            return false;
        }
    }
    free(sensor);
    return true;
};

bool imu_sensor_read(imu* sensor, imu_data_t *out_data) {
    if (sensor == NULL || out_data == NULL) {
        ESP_LOGE("imu", "invalid argument");
        return false;
    }
    
    // 1 address byte (0x0C | 0x80 = 0x8C) + 12 data bytes (6 gyro, 6 acc)
    uint8_t tx_buf[13] = { REG_DATA_START | SPI_READ_BIT };
    uint8_t rx_buf[13] = { 0 };

    // initialize the transaction link between rx and tx
    spi_transaction_t trans = {
        .length = sizeof(tx_buf) * 8,
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };

    esp_err_t err = (spi_device_polling_transmit(sensor->spi, &trans));
    if (err != ESP_OK){
        ESP_LOGE("imu", "SPI burst read failed");
        return false;
    }

    // BMI160 is Little Endian: LSB first MSB second
    // Gyro: 0x0C...0x11 -> rx_buf[1..6]
    int16_t raw_gx = (int16_t)((rx_buf[2] << 8) | rx_buf[1]);
    int16_t raw_gy = (int16_t)((rx_buf[4] << 8) | rx_buf[3]);
    int16_t raw_gz = (int16_t)((rx_buf[6] << 8) | rx_buf[5]);

    // Acc: 0x12...0x17 -> rx_buf[7..12]
    int16_t raw_ax = (int16_t)((rx_buf[8]) << 8 | rx_buf[7]);
    int16_t raw_ay = (int16_t)((rx_buf[10]) << 8 | rx_buf[9]);
    int16_t raw_az = (int16_t)((rx_buf[12]) << 8 | rx_buf[11]);


    const float DEG_TO_RAD = M_PI / 180.0f;
    out_data ->gyro.x = ((float)raw_gx / sensor->gyro_scale * DEG_TO_RAD) - sensor->gyro_bias.x;
    out_data ->gyro.y = ((float)raw_gy / sensor->gyro_scale * DEG_TO_RAD) - sensor->gyro_bias.y ;
    out_data ->gyro.z = ((float)raw_gz / sensor->gyro_scale * DEG_TO_RAD) - sensor->gyro_bias.z;

    out_data->accel.x = (float)raw_ax / sensor->accel_scale;
    out_data->accel.y = (float)raw_ay / sensor->accel_scale;
    out_data->accel.z = (float)raw_az / sensor->accel_scale;
    return true;
};


