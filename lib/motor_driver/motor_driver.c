#include "motor_driver.h"
#include <math.h>
#include <stdio.h>

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "esp_log.h"


#ifndef SPEED_SCALE         // 归一化速度缩放，0.0~1.0，越小越慢
#define SPEED_SCALE 0.50f    // 全局降速到 50%
#endif

#ifndef DUTY_SCALE          // PWM 占空比上限系数，0.0~1.0
#define DUTY_SCALE 0.80f     // 再限制最大占空比为 80%（可按需调或去掉）
#endif

#ifndef SPEED_GAMMA         // 非线性压缩（>1.0 时低速更细腻）
#define SPEED_GAMMA 1.8f     // 先用 1.0（线性）；想更慢更柔顺可调成 1.5~2.2
#endif



/* ============== 引脚 & 通道映射（可按你板子修改） ==============
 * 每个轮两个引脚：A/B（正反向）
 */
#ifndef FL_A
#define FL_A  GPIO_NUM_4
#endif
#ifndef FL_B
#define FL_B  GPIO_NUM_5
#endif
#ifndef FR_A
#define FR_A  GPIO_NUM_15
#endif
#ifndef FR_B
#define FR_B  GPIO_NUM_16
#endif
#ifndef RL_A
#define RL_A  GPIO_NUM_9
#endif
#ifndef RL_B
#define RL_B  GPIO_NUM_10
#endif
#ifndef RR_A
#define RR_A  GPIO_NUM_13
#endif
#ifndef RR_B
#define RR_B  GPIO_NUM_14
#endif

/* LEDC 参数 */
#ifndef MD_SPEED_MODE
#define MD_SPEED_MODE  LEDC_LOW_SPEED_MODE
#endif
#ifndef MD_TIMER
#define MD_TIMER       LEDC_TIMER_0
#endif
#ifndef MD_DUTY_RES
#define MD_DUTY_RES    LEDC_TIMER_10_BIT   // 0..1023
#endif
#ifndef MD_FREQ_HZ
#define MD_FREQ_HZ     5000
#endif

/* 8 个通道（按 A/B 顺序分配） */
#define CH_FL_A  LEDC_CHANNEL_0
#define CH_FL_B  LEDC_CHANNEL_1
#define CH_FR_A  LEDC_CHANNEL_2
#define CH_FR_B  LEDC_CHANNEL_3
#define CH_RL_A  LEDC_CHANNEL_4
#define CH_RL_B  LEDC_CHANNEL_5
#define CH_RR_A  LEDC_CHANNEL_6
#define CH_RR_B  LEDC_CHANNEL_7

static const char* TAG_MD = "motor";

/* 小工具：裁剪并转 duty */
static inline uint32_t to_duty(float x01) {
    if (x01 < 0.f) x01 = 0.f;
    if (x01 > 1.f) x01 = 1.f;
    const uint32_t MAX = (1u << 10) - 1u;  // 10bit
    return (uint32_t)lroundf(x01 * (float)MAX);
}

/* 同时给 A/B 两个通道设置占空比并生效 */
static void apply_dual_pwm(ledc_channel_t ch_a, uint32_t duty_a,
                           ledc_channel_t ch_b, uint32_t duty_b)
{
    ledc_set_duty(MD_SPEED_MODE, ch_a, duty_a);
    ledc_set_duty(MD_SPEED_MODE, ch_b, duty_b);
    ledc_update_duty(MD_SPEED_MODE, ch_a);
    ledc_update_duty(MD_SPEED_MODE, ch_b);
}

/* 引脚/LEDC 初始化 */
void motor_driver_init(void)
{
    // GPIO 输出
    uint64_t mask = 0;
    mask |= (1ULL<<FL_A) | (1ULL<<FL_B) | (1ULL<<FR_A) | (1ULL<<FR_B)
          | (1ULL<<RL_A) | (1ULL<<RL_B) | (1ULL<<RR_A) | (1ULL<<RR_B);

    gpio_config_t io = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io);

    // LEDC 定时器
    ledc_timer_config_t t = {
        .speed_mode = MD_SPEED_MODE,
        .duty_resolution = MD_DUTY_RES,
        .timer_num = MD_TIMER,
        .freq_hz = MD_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK
    };
    ledc_timer_config(&t);

    // 8 通道
    const gpio_num_t pins[8] = {FL_A,FL_B, FR_A,FR_B, RL_A,RL_B, RR_A,RR_B};
    const ledc_channel_t chs[8] = {CH_FL_A,CH_FL_B, CH_FR_A,CH_FR_B,
                                   CH_RL_A,CH_RL_B, CH_RR_A,CH_RR_B};
    for (int i = 0; i < 8; ++i) {
        ledc_channel_config_t c = {
            .gpio_num = pins[i],
            .speed_mode = MD_SPEED_MODE,
            .channel = chs[i],
            .timer_sel = MD_TIMER,
            .duty = 0,
            .hpoint = 0,
            .intr_type = LEDC_INTR_DISABLE
        };
        ledc_channel_config(&c);
    }

    ESP_LOGI(TAG_MD, "motor driver ready (freq=%d Hz, 10bit)", MD_FREQ_HZ);
}

/* 设定单轮速度：-1..+1 */
void set_motor_speed(motor_id_t id, float speed_norm)
{
    // 1) 全局速度缩放（降速关键行）
    speed_norm *= SPEED_SCALE;

    // 2) 限幅
    if (speed_norm >  1.f) speed_norm =  1.f;
    if (speed_norm < -1.f) speed_norm = -1.f;

    // 3) （可选）非线性压缩，让小速度更温和
    float sign = (speed_norm >= 0.f) ? 1.f : -1.f;
    float mag  = fabsf(speed_norm);
    if (SPEED_GAMMA != 1.0f) {
        mag = powf(mag, SPEED_GAMMA);
    }

    // 4) 计算占空比，并施加占空比上限系数（再次降速/限功率）
    uint32_t duty = to_duty(mag);
    duty = (uint32_t)((float)duty * DUTY_SCALE);

    // 方向：正转→A=PWM,B=0；反转→A=0,B=PWM
    switch (id) {
        case MOTOR_FL:
            if (sign >= 0.f) apply_dual_pwm(CH_FL_A, duty, CH_FL_B, 0);
            else             apply_dual_pwm(CH_FL_A, 0,    CH_FL_B, duty);
            break;

        case MOTOR_FR:
            if (sign >= 0.f) apply_dual_pwm(CH_FR_A, duty, CH_FR_B, 0);
            else             apply_dual_pwm(CH_FR_A, 0,    CH_FR_B, duty);
            break;

        case MOTOR_RL:
            if (sign >= 0.f) apply_dual_pwm(CH_RL_A, duty, CH_RL_B, 0);
            else             apply_dual_pwm(CH_RL_A, 0,    CH_RL_B, duty);
            break;

        case MOTOR_RR:
            if (sign >= 0.f) apply_dual_pwm(CH_RR_A, duty, CH_RR_B, 0);
            else             apply_dual_pwm(CH_RR_A, 0,    CH_RR_B, duty);
            break;

        default:
            ESP_LOGW(TAG_MD, "unknown motor id=%d", (int)id);
            break;
    }
}