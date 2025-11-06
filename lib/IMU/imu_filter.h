#pragma once
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 互补滤波系数（0~1，小则更依赖陀螺积分） */
void attitude_set_alpha(float alpha);

/* 调用前需先 imu_get_filtered() 得到滤波后的 IMU 数据 */
void attitude_update(float ax, float ay, float az,
                     float gx, float gy, float gz);

/* 取姿态欧拉角（弧度） */
void attitude_get_rpy(float* roll, float* pitch, float* yaw);

/* 取姿态四元数（x,y,z,w） */
void attitude_get_quat(float* x, float* y, float* z, float* w);

/* 获取循环周期（s），内部用 esp_timer 估计 */
float attitude_get_loop_dt(void);

#ifdef __cplusplus
}
#endif
