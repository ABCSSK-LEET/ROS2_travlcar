#pragma once
#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* 四个轮的 ID（与上层一致） */
typedef enum {
    MOTOR_FL = 0,  // Front-Left  前左
    MOTOR_FR = 1,  // Front-Right 前右
    MOTOR_RL = 2,  // Rear-Left   后左
    MOTOR_RR = 3   // Rear-Right  后右
} motor_id_t;

/** 初始化电机驱动（GPIO/LEDC） */
void motor_driver_init(void);

/**
 * 设定某一电机速度（归一化：-1.0 ~ +1.0）
 * 负值=反转，正值=正转，0=停止
 */
void set_motor_speed(motor_id_t id, float speed_norm);

#ifdef __cplusplus
} // extern "C"
#endif
