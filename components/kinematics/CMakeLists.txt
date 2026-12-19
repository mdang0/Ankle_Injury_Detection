idf_component_register (
    SRC "kinematics.c"
    INCLUDE_DIRS "include"
    REQUIRES imu_sensor freertos
)