#pragma once
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* ================= 公共 API（给 main / ROS 节点调用） ================ */

/** 设定机器人平台速度（m/s, rad/s）。范围建议：|vx|,|vy|<=1.0, |wz|<=4.0 */
void set_robot_velocity(float vx, float vy, float wz);

/* 基础动作（speed 约 0~1）：*/
void move_forward(float speed);      // 前进
void move_backward(float speed);     // 后退
void move_left(float speed);         // 左移
void move_right(float speed);        // 右移
void rotate_left(float speed);       // 原地左转（= CCW）
void rotate_right(float speed);      // 原地右转（= CW）
void stop(void);                     // 停止

/* 兼容你原文件里的命名（别名）：*/
void rotate_clockwise(float speed);          // = rotate_right
void rotate_counterclockwise(float speed);   // = rotate_left
void stop_motion(void);                      // = stop

/* 运动学 & 归一化（一般不直接在业务调用，但可用于调试/测试） */
void mecanum_kinematics(float vx, float vy, float wz, float* wheel_speeds);
void normalize_wheel_speeds(float* speeds);

/* 自检/例程 */
void run_motion_tests(void);

/* 校准（示例实现为占位/打印，可替换为你的传感器闭环） */
void calibrate_motor_speeds(void);

/* 可选：初始化整个运动系统（底层电机 + 任何上层配置） */
void init_motion_system(void);

/* ======（可选）ROS2相关：若不接 ROS，可忽略这些函数的空实现 ====== */
void init_ros2_node(void);
void create_twist_subscriber(void);
void process_ros2_messages(void);
void update_motion_control(void);
void update_system_status(void);

#ifdef __cplusplus
} // extern "C"
#endif
