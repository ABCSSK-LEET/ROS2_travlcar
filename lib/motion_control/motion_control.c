#include "motion_control.h"
#include "motor_driver.h"

#include <math.h>
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

/* =============== 物理尺寸可按车型微调 =============== */
#ifndef ROBOT_WHEEL_RADIUS_M
#define ROBOT_WHEEL_RADIUS_M  (0.05f)  // 轮半径 5 cm
#endif
#ifndef ROBOT_LENGTH_M
#define ROBOT_LENGTH_M        (0.12f)  // 纵向轮距
#endif
#ifndef ROBOT_WIDTH_M
#define ROBOT_WIDTH_M         (0.10f)  // 横向轮距
#endif

#ifndef DEBUG_MODE
#define DEBUG_MODE 1
#endif

static const char* TAG = "motion";

/* =============== 内部工具 =============== */
static inline float f_clamp(float x, float a, float b) {
    return x < a ? a : (x > b ? b : x);
}

/* =============== 运动学实现 =============== */
/*
 * 轮序：0=前左(FL), 1=前右(FR), 2=后左(RL), 3=后右(RR)
 * 公式单位：
 *   vx, vy : m/s
 *   wz     : rad/s
 *   输出 wheel_speeds : 先转成轮角速度，再归一化到 [-1, 1] 给 set_motor_speed()
 */
void mecanum_kinematics(float vx, float vy, float wz, float* wheel_speeds)
{
    const float R = ROBOT_WHEEL_RADIUS_M;
    const float L = ROBOT_LENGTH_M;
    const float W = ROBOT_WIDTH_M;
    const float K = (L + W);

    // 线速度 → 轮外缘速度，叠加角速度项，再 /R 得角速度
    // 注意：不同麦轮布置可能导致符号有差异，按你的公式保持一致：
    wheel_speeds[0] = (vx - vy - K * wz) / R;  // FL
    wheel_speeds[1] = (vx + vy + K * wz) / R;  // FR
    wheel_speeds[2] = (vx + vy - K * wz) / R;  // RL
    wheel_speeds[3] = (vx - vy + K * wz) / R;  // RR

    // 归一化为 [-1, 1]（保持方向与相对比例）
    normalize_wheel_speeds(wheel_speeds);
}

/* 把四轮角速度按最大绝对值等比缩放到 [-1,1] */
void normalize_wheel_speeds(float* speeds)
{
    float max_abs = 0.f;
    for (int i = 0; i < 4; ++i) {
        float a = fabsf(speeds[i]);
        if (a > max_abs) max_abs = a;
    }
    if (max_abs > 1.f) {
        for (int i = 0; i < 4; ++i) speeds[i] /= max_abs;
    }
    // 若 max_abs <= 1 则无缩放，但仍建议裁剪到 [-1,1]
    for (int i = 0; i < 4; ++i) speeds[i] = f_clamp(speeds[i], -1.f, 1.f);
}

/* =============== 上层速度接口 =============== */
void set_robot_velocity(float vx, float vy, float wz)
{
    float wheel_speeds[4];
    mecanum_kinematics(vx, vy, wz, wheel_speeds);

    set_motor_speed(MOTOR_FL, wheel_speeds[0]);
    set_motor_speed(MOTOR_FR, wheel_speeds[1]);
    set_motor_speed(MOTOR_RL, wheel_speeds[2]);
    set_motor_speed(MOTOR_RR, wheel_speeds[3]);

#if DEBUG_MODE
    ESP_LOGI(TAG, "Wheels: FL=%.2f FR=%.2f RL=%.2f RR=%.2f",
             wheel_speeds[0], wheel_speeds[1], wheel_speeds[2], wheel_speeds[3]);
#endif
}

/* =============== 基础动作封装（速度给个相对比例） =============== */
void move_forward(float speed)      { set_robot_velocity(+speed, 0.f, 0.f); }
void move_backward(float speed)     { set_robot_velocity(-speed, 0.f, 0.f); }
void move_left(float speed)         { set_robot_velocity(0.f, +speed, 0.f); }
void move_right(float speed)        { set_robot_velocity(0.f, -speed, 0.f); }
void rotate_left(float speed)       { set_robot_velocity(0.f, 0.f, -fabsf(speed)); }
void rotate_right(float speed)      { set_robot_velocity(0.f, 0.f, +fabsf(speed)); }
void stop(void)                     { set_robot_velocity(0.f, 0.f, 0.f); }

/* 兼容你原命名 */
void rotate_clockwise(float speed)        { rotate_right(speed); }
void rotate_counterclockwise(float speed) { rotate_left(speed); }
void stop_motion(void)                    { stop(); }

/* =============== 系统初始化（底层电机即可） =============== */
void init_motion_system(void)
{
    motor_driver_init();  // LEDC + GPIO
    stop();
    ESP_LOGI(TAG, "Motion system inited");
}

/* =============== 自检例程 =============== */
void run_motion_tests(void)
{
    ESP_LOGI(TAG, "测试前进");
    move_forward(0.5f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "测试后退");
    move_backward(0.5f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "测试左移");
    move_left(0.5f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "测试右移");
    move_right(0.5f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "测试顺时针旋转");
    rotate_right(1.0f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    ESP_LOGI(TAG, "测试逆时针旋转");
    rotate_left(1.0f);
    vTaskDelay(pdMS_TO_TICKS(2000));

    stop();
    ESP_LOGI(TAG, "测试完成");
}

/* =============== 校准（占位实现：打印&假数据） =============== */
static float calculate_actual_speed(void) {
    // TODO: 接入里程计/编码器。这里返回一个示例值避免除零。
    return 0.45f;
}
static void save_speed_calibration(float cmd, float ratio) {
    ESP_LOGI(TAG, "保存校准: cmd=%.2f, ratio=%.3f", cmd, ratio);
}

void calibrate_motor_speeds(void)
{
    float speeds[] = {0.2f, 0.4f, 0.6f, 0.8f, 1.0f};
    ESP_LOGI(TAG, "开始电机速度校准");

    for (size_t i = 0; i < sizeof(speeds)/sizeof(speeds[0]); ++i) {
        ESP_LOGI(TAG, "测试速度: %.2f", speeds[i]);
        move_forward(speeds[i]);
        vTaskDelay(pdMS_TO_TICKS(2000));

        float actual = calculate_actual_speed();
        if (actual < 1e-3f) actual = 1e-3f;
        float ratio = speeds[i] / actual;
        save_speed_calibration(speeds[i], ratio);

        stop();
        vTaskDelay(pdMS_TO_TICKS(500));
    }
    ESP_LOGI(TAG, "校准完成");
}

/* =============== ROS2（可选；默认空实现，便于独立编译） =============== */
void init_ros2_node(void)           { /* TODO: micro-ROS 节点创建 */ }
void create_twist_subscriber(void)  { /* TODO: 订阅 /cmd_vel */ }
void process_ros2_messages(void)    { /* TODO */ }
void update_motion_control(void)    { /* TODO: 根据最新指令刷新 */ }
void update_system_status(void)     { /* TODO: 上报状态/心跳 */ }
