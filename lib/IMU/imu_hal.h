#pragma once
#include "esp_err.h"
#include <stdbool.h>
#include "esp_check.h"   // 提供 ESP_RETURN_ON_ERROR 宏

#ifdef __cplusplus
extern "C" {
#endif

/* IMU 原始读数与滤波后读数（单位见注释） */
typedef struct {
    float ax, ay, az;      // m/s^2
    float gx, gy, gz;      // rad/s
    float temperature_c;   // °C
} imu_sample_t;

/* 初始化 I2C 与 IMU（设置量程/带宽/温补/唤醒/标定） */
esp_err_t imu_setup(void);

/* 读取一次原始数据（转换成物理量后返回） */
esp_err_t imu_read_once(imu_sample_t* out);

/* 将当前一次读数通过一阶 IIR 低通滤波，写入内部“滤波态” */
void imu_lpf_update(const imu_sample_t* in);

/* 取出当前“滤波态” */
void imu_get_filtered(imu_sample_t* out);

/* 设置低通参数（0~1；越大越平滑） */
void imu_set_lpf_alpha(float alpha_accel, float alpha_gyro);

/* 温度补偿：对“滤波态”施加线性补偿 */
void imu_apply_temp_comp(float temperature_c);

/* 采样 N 次做静态标定，内部保存偏置（必要时下发到 IMU） */
esp_err_t calibrate_imu(int sample_count);

#ifdef __cplusplus
}
#endif
