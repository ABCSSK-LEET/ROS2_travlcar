#pragma once
#include "driver/i2c.h"
#include <stdbool.h>

/* ---------- I2C 硬件配置（ESP32-S3 默认引脚可按板子调整） ---------- */
#ifndef I2C_MASTER_SCL_IO
#define I2C_MASTER_SCL_IO      22
#endif
#ifndef I2C_MASTER_SDA_IO
#define I2C_MASTER_SDA_IO      21
#endif
#ifndef I2C_MASTER_NUM
#define I2C_MASTER_NUM         I2C_NUM_0
#endif
#ifndef I2C_MASTER_FREQ_HZ
#define I2C_MASTER_FREQ_HZ     400000
#endif

/* ---------- IMU 设备参数（按实际传感器改） ---------- */
#ifndef IMU_I2C_ADDRESS
#define IMU_I2C_ADDRESS        0x68     // 常见 MPU 系列
#endif


/* LSB -> 物理量换算（占位值；请按你的 IMU 数据手册修正）
 * 例：MPU6050@±8g：LSB/g ≈ 4096；@±500dps：LSB/(deg/s) ≈ 65.5
 */
#ifndef IMU_ACCEL_SCALE_FACTOR
#define IMU_ACCEL_SCALE_FACTOR (1.0f/4096.0f)   // LSB -> g
#endif
#ifndef IMU_GYRO_SCALE_FACTOR
#define IMU_GYRO_SCALE_FACTOR  (1.0f/65.5f)     // LSB -> (deg/s)
#endif

/* ---------- 滤波与补偿参数（可运行时修改） ---------- */
#ifndef IMU_ALPHA_ACCEL
#define IMU_ALPHA_ACCEL        0.8f    // 低通：加速度
#endif
#ifndef IMU_ALPHA_GYRO
#define IMU_ALPHA_GYRO         0.9f    // 低通：陀螺仪
#endif

/* 温度补偿系数（简单线性模型；按实测微调） */
#ifndef IMU_TEMP_ACC_COEF
#define IMU_TEMP_ACC_COEF      0.001f      // m/s^2 / °C
#endif
#ifndef IMU_TEMP_ACC_Z_COEF
#define IMU_TEMP_ACC_Z_COEF    0.0015f
#endif
#ifndef IMU_TEMP_GYRO_COEF
#define IMU_TEMP_GYRO_COEF     0.00005f    // rad/s / °C
#endif
#ifndef IMU_TEMP_REF_C
#define IMU_TEMP_REF_C         25.0f
#endif
