#include "imu_filter.h"
#include "esp_timer.h"
#include <math.h>

/* 互补滤波内部状态 */
static float s_roll=0.f, s_pitch=0.f, s_yaw=0.f;
static float s_alpha = 0.05f;   // 默认更信任陀螺积分
static int64_t s_t_prev_us = 0;

void attitude_set_alpha(float alpha) {
    if (alpha >= 0.f && alpha <= 1.f) s_alpha = alpha;
}

float attitude_get_loop_dt(void) {
    int64_t now = esp_timer_get_time();
    if (s_t_prev_us == 0) { s_t_prev_us = now; return 0.01f; }
    float dt = (now - s_t_prev_us) / 1e6f;
    s_t_prev_us = now;
    if (dt <= 0.f || dt > 0.2f) dt = 0.01f; // 防止异常
    return dt;
}

void attitude_update(float ax, float ay, float az,
                     float gx, float gy, float gz)
{
    float dt = attitude_get_loop_dt();

    /* 由加速度估计 roll/pitch（重力参考） */
    float accel_roll  = atan2f(ay, az);
    float accel_pitch = atan2f(-ax, sqrtf(ay*ay + az*az));

    /* 互补滤波融合（yaw 无加速度参考） */
    s_roll  = (1.f - s_alpha) * (s_roll  + gx * dt) + s_alpha * accel_roll;
    s_pitch = (1.f - s_alpha) * (s_pitch + gy * dt) + s_alpha * accel_pitch;
    s_yaw  += gz * dt;
}

void attitude_get_rpy(float* roll, float* pitch, float* yaw)
{
    if (roll)  *roll  = s_roll;
    if (pitch) *pitch = s_pitch;
    if (yaw)   *yaw   = s_yaw;
}

void attitude_get_quat(float* x, float* y, float* z, float* w)
{
    const float cy = cosf(s_yaw * 0.5f);
    const float sy = sinf(s_yaw * 0.5f);
    const float cp = cosf(s_pitch * 0.5f);
    const float sp = sinf(s_pitch * 0.5f);
    const float cr = cosf(s_roll * 0.5f);
    const float sr = sinf(s_roll * 0.5f);

    if (x) *x = sr * cp * cy - cr * sp * sy;
    if (y) *y = cr * sp * cy + sr * cp * sy;
    if (z) *z = cr * cp * sy - sr * sp * cy;
    if (w) *w = cr * cp * cy + sr * sp * sy;
}
