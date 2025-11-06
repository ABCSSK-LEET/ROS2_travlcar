#pragma once
#ifdef __cplusplus
extern "C" {
#endif

void run_imu_performance_test(void);

/* 以下为占位桩；如有执行机构可自行实现替换 */
void test_tilt_angles(float target_angle_deg);
void test_dynamic_response(float freq_hz);
void evaluate_stability(float seconds);

/* 供静态倾角测试用的占位动作（外部可重载实现） */
typedef enum { ROLL = 0, PITCH = 1 } pose_axis_t;
void set_robot_position(pose_axis_t axis, float deg);

#ifdef __cplusplus
}
#endif
