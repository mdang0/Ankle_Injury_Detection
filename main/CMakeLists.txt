idf_component_register(SRCS "main.c" 
                       INCLUDE_DIRS "."
                       REQUIRES imu_sensor kinematics lock_actuator freertos
                       )