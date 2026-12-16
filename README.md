hi
date-started: 12-11-2026

12/11- 12/15: Set up Wokwi and learn the architecture of interface between the esp32 and peripherals
1. I need to get the esp32 to respond to mpu6050 data stream and intepret it
2. Need to use SPI communication instead of I2C because target latency is 10-20ms and SPI is faster (human reflex ~100-150ms and peak strain ~50-100ms) - google gemini
3. I organized folder architecture to reflect opaque pointer structure for readability and efficientness

12/16: I started interfacing the imu_sensor.c to include spi communication in its initialization and connecting them together