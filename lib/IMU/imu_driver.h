#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"
#include "driver/i2c.h"

/* 轻量 IMU 通用数据结构 */
typedef struct { float x, y, z; } imu_accel_t;
typedef struct { float x, y, z; } imu_gyro_t;

/* 量程/带宽占位枚举（按需扩展或映射到真实芯片） */
typedef enum { IMU_ACCEL_RANGE_2_G=0, IMU_ACCEL_RANGE_4_G, IMU_ACCEL_RANGE_8_G, IMU_ACCEL_RANGE_16_G } imu_accel_range_t;
typedef enum { IMU_GYRO_RANGE_250_DEG=0, IMU_GYRO_RANGE_500_DEG, IMU_GYRO_RANGE_1000_DEG, IMU_GYRO_RANGE_2000_DEG } imu_gyro_range_t;
typedef enum { IMU_BAND_5_HZ=0, IMU_BAND_10_HZ, IMU_BAND_21_HZ, IMU_BAND_44_HZ, IMU_BAND_94_HZ } imu_filter_band_t;

/* 设备 I2C 地址（按实际修改） */
#ifndef IMU_I2C_ADDRESS
#define IMU_I2C_ADDRESS 0x68
#endif

/* 句柄（桩：简单保存端口与地址） */
typedef struct imu_dev_s* imu_handle_t;

/* 基本接口（与你的 imu_hal.c 中用到的一致） */
imu_handle_t imu_create(i2c_port_t port, uint8_t i2c_addr);

esp_err_t imu_set_accel_range(imu_handle_t h, imu_accel_range_t r);
esp_err_t imu_set_gyro_range (imu_handle_t h, imu_gyro_range_t r);
esp_err_t imu_set_filter_bandwidth(imu_handle_t h, imu_filter_band_t b);
esp_err_t imu_set_temp_enabled(imu_handle_t h, bool en);
esp_err_t imu_wake_up(imu_handle_t h);

esp_err_t imu_get_accel(imu_handle_t h, imu_accel_t* out);
esp_err_t imu_get_gyro (imu_handle_t h, imu_gyro_t* out);
esp_err_t imu_get_temp (imu_handle_t h, float* temp_c);

/* 校准能力（桩：返回 false）与写偏置 */
bool     imu_support_hardware_calibration(imu_handle_t h);
esp_err_t imu_set_accel_offset(imu_handle_t h, float ox, float oy, float oz);
esp_err_t imu_set_gyro_offset (imu_handle_t h, float ox, float oy, float oz);
