hi
date-started: 12-11-2026

12/11- 12/15: Set up Wokwi and learn the architecture of interface between the esp32 and peripherals
1. I need to get the esp32 to respond to mpu6050 data stream and intepret it
2. Need to use SPI communication instead of I2C because target latency is 10-20ms and SPI is faster (human reflex ~100-150ms and peak strain ~50-100ms)
3. I organized folder architecture to reflect opaque pointer structure for readability and efficientness

12/16: I started interfacing the imu_sensor.c to include spi communication in its initialization and connecting them together

12/17-12/18: I recieved the parts for the BMI160 and wired the ESP32-32E together to test out my code. However, there are complications with either my wiring or my logic for identifying the chip select value from the BMI160. I'm still debugging this.

12/19 - I was able to get the ESP32 and the BMI160 to communicate and relay the angle and acceleration. Here's what I did.
1. I tested the software part and assigned MOSI and MISO the same pin number to see if the tx mirrors the rx, which it did.
2. I tested with a jumper cable between MOSI and MISO at different pin numbers to see if the electrical connections were good. 
3. I realized that I needed to solder the pins of the BMI160 together and connect the ESP32 directly through the pins with male to female wires instead of a breadboard. 
4. I redid step 2 and found that the tx and rx mirrored each other.
5. I finished the rest of the wiring and the BMI160 was giving out data.

![Connected ESP32 with BMI160 relaying its data on terminal](image.png)

12/20 - connected two BMI160 with an ESP32 by daisy-chaining the SPI bus connection pins and assigning new pins for the chip select and added new kinematic functions
![two BMI160s with a ESP32 relaying data from both IMUs](image-1.png)

12/21 - 12/23 - I've been working on writing the kinematics logic that would allow the IMU's to interpret the angles that the ankle is experiencing with roll, pitch, and yaw. I finally worked out the first version of this code and integrated with main. Now, it's time to test.
Also I should mention I changed the configuration of the wiring of my components. Instead of daisy-chaining, I'm using the two SPI bus config on the ESP32 for each BMI160 sensor to reduce costs and increase speed.

12/24 - Update: the roll, pitch and yaw are being recorded now. However, I am faced with a problem of having these measurements continuously increasing rather than just staying at zero after calibration. 
![Error with increasing deg of roll, ptch, and yaw](image-2.png)

12/28 - Update: The roll, pitch, and yaw are now within +- 3 degrees of the calibrated 0 degrees. In order to find out the issue, I put a log statement in the terminal that printed to individual shin and foot sensor readings to make sure it wasn't the hardware issue. After seeing it was fine, I fine tuned the madgwick filter during calibration with a higher beta value so that the sensors can make larger jumps to the correct orientation faster. Then, I had to create a new function that set a new beta that is smaller to maintain the current orientation. 
![New data readings](image-3.png)

I also added led indicator logic that would light up if the roll angle passed a certain threshold

12-30: I was thinking of using a rachet and pawl mechanism with a dampener in the beginning to slow down the ankle sprain from happening. However, I didn't account for the noise and the residual whiplash the ankle will experience. 