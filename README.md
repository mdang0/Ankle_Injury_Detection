hi
date-started: 12-11-2026

12/11- 12/15: Set up Wokwi and learn the architecture of interface between the esp32 and peripherals
1. I need to get the esp32 to respond to mpu6050 data stream and intepret it
2. Need to use SPI communication instead of I2C because target latency is 10-20ms and SPI is faster (human reflex ~100-150ms and peak strain ~50-100ms)
3. I organized folder architecture to reflect opaque pointer structure for readability and efficientness

12/16: I started interfacing the imu_sensor.c to include spi communication in its initialization and connecting them together

12/17-12/18: I recieved the parts for the BMI160 and wired the ESP32-32E together to test out my code. However, there are complications with either my wiring or my logic for identifying the chip select value from the BMI160. I'm still debugging this.