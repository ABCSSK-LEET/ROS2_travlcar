#ifndef MECANUM_MOTOR_H_
#define MECANUM_MOTOR_H_

#ifdef __cplusplus
extern "C" {
#endif

#include "driver/gpio.h"
#include "driver/ledc.h"
#include <stdint.h>

/*==========================
 * 1) 引脚定义（ESP32-S3）
 * 严格按课程文档分配：
 * M1(左前)、M2(右前)、M3(左后)、M4(右后)
 *==========================*/
#ifndef M1_A
#define M1_A GPIO_NUM_4
#endif
#ifndef M1_B
#define M1_B GPIO_NUM_5
#endif
#ifndef M2_A
#define M2_A GPIO_NUM_15
#endif
#ifndef M2_B
#define M2_B GPIO_NUM_16
#endif
#ifndef M3_A
#define M3_A GPIO_NUM_9
#endif
#ifndef M3_B
#define M3_B GPIO_NUM_10
#endif
#ifndef M4_A
#define M4_A GPIO_NUM_13
#endif
#ifndef M4_B
#define M4_B GPIO_NUM_14
#endif

/*==========================
 * 2) PWM 参数
 * 10bit 分辨率 ? duty ∈ [0,1023]
 *==========================*/
#ifndef PWM_SPEED_MODE
#define PWM_SPEED_MODE   LEDC_LOW_SPEED_MODE
#endif
#ifndef PWM_TIMER
#define PWM_TIMER        LEDC_TIMER_0
#endif
#ifndef PWM_DUTY_RES
#define PWM_DUTY_RES     LEDC_TIMER_10_BIT
#endif
#ifndef PWM_FREQ_HZ
#define PWM_FREQ_HZ      5000
#endif

/* 8 个通道绑定到 4 组 A/B 引脚 */
#ifndef M1_CHANNEL_A
#define M1_CHANNEL_A     LEDC_CHANNEL_0
#endif
#ifndef M1_CHANNEL_B
#define M1_CHANNEL_B     LEDC_CHANNEL_1
#endif
#ifndef M2_CHANNEL_A
#define M2_CHANNEL_A     LEDC_CHANNEL_2
#endif
#ifndef M2_CHANNEL_B
#define M2_CHANNEL_B     LEDC_CHANNEL_3
#endif
#ifndef M3_CHANNEL_A
#define M3_CHANNEL_A     LEDC_CHANNEL_4
#endif
#ifndef M3_CHANNEL_B
#define M3_CHANNEL_B     LEDC_CHANNEL_5
#endif
#ifndef M4_CHANNEL_A
#define M4_CHANNEL_A     LEDC_CHANNEL_6
#endif
#ifndef M4_CHANNEL_B
#define M4_CHANNEL_B     LEDC_CHANNEL_7
#endif

/* 方便可读性的电机枚举 */
typedef enum {
    MM_M1 = 1,  /* 左前 */
    MM_M2 = 2,  /* 右前 */
    MM_M3 = 3,  /* 左后 */
    MM_M4 = 4   /* 右后 */
} mm_motor_t;

/*==========================
 * 接口函数（在 .c 中实现）
 *==========================*/

/** 初始化 GPIO（输出模式、默认全停） */
void mm_setup_gpio(void);

/** 初始化 PWM（定时器与 8 通道） */
void mm_setup_pwm(void);

/** 一键初始化（先 GPIO 再 PWM） */
static inline void mm_init(void) { mm_setup_gpio(); mm_setup_pwm(); }

/**
 * 设置单个电机速度
 * @param motor  电机编号：MM_M1..MM_M4
 * @param speed  -1023..1023（负=反转，正=正转，0=停止）
 */
void mm_set_motor_speed(mm_motor_t motor, int speed);

/* 麦克纳姆轮基础动作（直接调用上面的单轮控制） */
void mm_move_forward(int speed);
void mm_move_backward(int speed);
void mm_move_left(int speed);
void mm_move_right(int speed);

/** 全部停止 */
void mm_stop_all(void);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* MECANUM_MOTOR_H_ */
