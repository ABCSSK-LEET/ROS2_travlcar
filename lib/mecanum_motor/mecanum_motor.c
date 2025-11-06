#include "mecanum_motor.h"
#include <stdio.h>
#include <string.h>

/* 将某一 GPIO 置低，帮助确保“未用的一侧”关闭。
   注意：LEDC 接管引脚后，主要仍以 PWM 占空比为准。*/
static inline void mm_gpio_low(gpio_num_t pin) { gpio_set_level(pin, 0); }
static inline void mm_gpio_high(gpio_num_t pin){ gpio_set_level(pin, 1); }

/* 内部：更新一对通道占空比并生效 */
static inline void mm_apply_dual(ledc_channel_t ch_a, uint32_t duty_a,
                                 ledc_channel_t ch_b, uint32_t duty_b)
{
    ledc_set_duty(PWM_SPEED_MODE, ch_a, duty_a);
    ledc_set_duty(PWM_SPEED_MODE, ch_b, duty_b);
    ledc_update_duty(PWM_SPEED_MODE, ch_a);
    ledc_update_duty(PWM_SPEED_MODE, ch_b);
}

void mm_setup_gpio(void)
{
    uint64_t mask = 0;
    mask |= (1ULL << M1_A) | (1ULL << M1_B);
    mask |= (1ULL << M2_A) | (1ULL << M2_B);
    mask |= (1ULL << M3_A) | (1ULL << M3_B);
    mask |= (1ULL << M4_A) | (1ULL << M4_B);

    gpio_config_t io_conf = {0};
    io_conf.pin_bit_mask = mask;
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);

    /* 默认全停 */
    mm_gpio_low(M1_A); mm_gpio_low(M1_B);
    mm_gpio_low(M2_A); mm_gpio_low(M2_B);
    mm_gpio_low(M3_A); mm_gpio_low(M3_B);
    mm_gpio_low(M4_A); mm_gpio_low(M4_B);

    printf("[mm] GPIO 初始化完成\n");
}

void mm_setup_pwm(void)
{
    /* 1) 定时器 */
    ledc_timer_config_t timer_conf = {0};
    timer_conf.speed_mode      = PWM_SPEED_MODE;
    timer_conf.duty_resolution = PWM_DUTY_RES;
    timer_conf.timer_num       = PWM_TIMER;
    timer_conf.freq_hz         = PWM_FREQ_HZ;
    timer_conf.clk_cfg         = LEDC_AUTO_CLK;
    ledc_timer_config(&timer_conf);

    /* 2) 8 个通道 */
    const gpio_num_t pins[8] = { M1_A, M1_B, M2_A, M2_B, M3_A, M3_B, M4_A, M4_B };
    const ledc_channel_t chs[8] = {
        M1_CHANNEL_A, M1_CHANNEL_B, M2_CHANNEL_A, M2_CHANNEL_B,
        M3_CHANNEL_A, M3_CHANNEL_B, M4_CHANNEL_A, M4_CHANNEL_B
    };

    for (int i = 0; i < 8; ++i) {
        ledc_channel_config_t ch_conf = {0};
        ch_conf.gpio_num   = pins[i];
        ch_conf.speed_mode = PWM_SPEED_MODE;
        ch_conf.channel    = chs[i];
        ch_conf.timer_sel  = PWM_TIMER;
        ch_conf.duty       = 0;
        ch_conf.hpoint     = 0;
        ch_conf.intr_type  = LEDC_INTR_DISABLE;
        /* ch_conf.flags.output_invert = 0; // 默认 0 */
        ledc_channel_config(&ch_conf);
    }

    printf("[mm] PWM 初始化完成（%d Hz, %d-bit）\n", PWM_FREQ_HZ,
           (PWM_DUTY_RES == LEDC_TIMER_10_BIT) ? 10 :
           (PWM_DUTY_RES == LEDC_TIMER_13_BIT) ? 13 : 0);
}

void mm_set_motor_speed(mm_motor_t motor, int speed)
{
    /* 限幅：10bit 分辨率 */
    if (speed >  1023) speed =  1023;
    if (speed < -1023) speed = -1023;

    uint32_t duty_a = 0, duty_b = 0;

    switch (motor) {
        case MM_M1:
            if (speed >= 0) {
                duty_a = (uint32_t)speed; duty_b = 0;
                mm_gpio_high(M1_A); mm_gpio_low(M1_B);
            } else {
                duty_a = 0; duty_b = (uint32_t)(-speed);
                mm_gpio_low(M1_A); mm_gpio_high(M1_B);
            }
            mm_apply_dual(M1_CHANNEL_A, duty_a, M1_CHANNEL_B, duty_b);
            break;

        case MM_M2:
            if (speed >= 0) {
                duty_a = (uint32_t)speed; duty_b = 0;
                mm_gpio_high(M2_A); mm_gpio_low(M2_B);
            } else {
                duty_a = 0; duty_b = (uint32_t)(-speed);
                mm_gpio_low(M2_A); mm_gpio_high(M2_B);
            }
            mm_apply_dual(M2_CHANNEL_A, duty_a, M2_CHANNEL_B, duty_b);
            break;

        case MM_M3:
            if (speed >= 0) {
                duty_a = (uint32_t)speed; duty_b = 0;
                mm_gpio_high(M3_A); mm_gpio_low(M3_B);
            } else {
                duty_a = 0; duty_b = (uint32_t)(-speed);
                mm_gpio_low(M3_A); mm_gpio_high(M3_B);
            }
            mm_apply_dual(M3_CHANNEL_A, duty_a, M3_CHANNEL_B, duty_b);
            break;

        case MM_M4:
            if (speed >= 0) {
                duty_a = (uint32_t)speed; duty_b = 0;
                mm_gpio_high(M4_A); mm_gpio_low(M4_B);
            } else {
                duty_a = 0; duty_b = (uint32_t)(-speed);
                mm_gpio_low(M4_A); mm_gpio_high(M4_B);
            }
            mm_apply_dual(M4_CHANNEL_A, duty_a, M4_CHANNEL_B, duty_b);
            break;

        default:
            printf("[mm] 电机编号错误（仅支持 1~4）\n");
            break;
    }
}

void mm_move_forward(int speed)
{
    mm_set_motor_speed(MM_M1, +speed);
    mm_set_motor_speed(MM_M2, +speed);
    mm_set_motor_speed(MM_M3, +speed);
    mm_set_motor_speed(MM_M4, +speed);
    printf("[mm] 前进（%d）\n", speed);
}

void mm_move_backward(int speed)
{
    mm_set_motor_speed(MM_M1, -speed);
    mm_set_motor_speed(MM_M2, -speed);
    mm_set_motor_speed(MM_M3, -speed);
    mm_set_motor_speed(MM_M4, -speed);
    printf("[mm] 后退（%d）\n", speed);
}

void mm_move_left(int speed)
{
    /* 左移：左前/右后 反，右前/左后 正（按你原始逻辑） */
    mm_set_motor_speed(MM_M1, -speed);
    mm_set_motor_speed(MM_M2, +speed);
    mm_set_motor_speed(MM_M3, +speed);
    mm_set_motor_speed(MM_M4, -speed);
    printf("[mm] 左移（%d）\n", speed);
}

void mm_move_right(int speed)
{
    mm_set_motor_speed(MM_M1, +speed);
    mm_set_motor_speed(MM_M2, -speed);
    mm_set_motor_speed(MM_M3, -speed);
    mm_set_motor_speed(MM_M4, +speed);
    printf("[mm] 右移（%d）\n", speed);
}

void mm_stop_all(void)
{
    mm_set_motor_speed(MM_M1, 0);
    mm_set_motor_speed(MM_M2, 0);
    mm_set_motor_speed(MM_M3, 0);
    mm_set_motor_speed(MM_M4, 0);
    printf("[mm] 全部停止\n");
}
