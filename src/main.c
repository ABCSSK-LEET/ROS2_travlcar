#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "motor_driver.h"
#include "mecanum_motor.h"
#include "motion_control.h"

#define TURN_SPEED        0.1f
#define FWD_SPEED         0.1f

// 一圈所需时间（毫秒）——需要你根据机器实测标定！
// 例如：以 TURN_SPEED=0.25f 时，原地旋转一圈约 1200 ms，则两圈=2400 ms
#define ONE_TURN_MS       1200

void app_main(void) {
    motor_driver_init();

    // 左转两圈
    rotate_left(TURN_SPEED);
    vTaskDelay(pdMS_TO_TICKS(2 * ONE_TURN_MS));
    stop();
    vTaskDelay(pdMS_TO_TICKS(200));

    // 右转两圈
    rotate_right(TURN_SPEED);
    vTaskDelay(pdMS_TO_TICKS(2 * ONE_TURN_MS));
    stop();
    vTaskDelay(pdMS_TO_TICKS(200));

    // 前进 2 秒
    move_forward(FWD_SPEED);
    vTaskDelay(pdMS_TO_TICKS(2000));
    stop();

    while (1) { vTaskDelay(pdMS_TO_TICKS(1000)); }
}
