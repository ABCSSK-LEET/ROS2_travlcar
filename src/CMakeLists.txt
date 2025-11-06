idf_component_register(
  SRCS
    "main.c"
    "../lib/mecanum_motor/mecanum_motor.c"
    "../lib/motion_control/motion_control.c"
    "../lib/motor_driver/motor_driver.c"
    "../lib/IMU/imu_driver.c"
    "../lib/IMU/imu_filter.c"
    "../lib/IMU/imu_hal.c"
    "../lib/IMU/imu_ros.c"
    # "../lib/IMU/imu_tests.c"
  INCLUDE_DIRS
    "."
    "../include"
    "../lib/mecanum_motor"
    "../lib/motion_control"
    "../lib/motor_driver"
    "../lib/IMU"
  REQUIRES
    freertos driver esp_timer
)
