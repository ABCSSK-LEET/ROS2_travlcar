#include "imu_tests.h"
#include "imu_hal.h"
#include "imu_filter.h"
#include "esp_log.h"
#include <math.h>

static const char* TAG = "IMU_TESTS";

/* 占位：若无执行机构，这里仅打印 */
void set_robot_position(pose_axis_t axis, float deg) {
    ESP_LOGI(TAG, "[stub] set_robot_position axis=%d, deg=%.1f", (int)axis, deg);
}

void test_tilt_angles(float target_angle_deg)
{
    ESP_LOGI(TAG, "Static accuracy test (target=%.1f deg)", target_angle_deg);

    float roll_err_sum = 0.f;
    const float angles[] = {0.f, 15.f, 30.f};
    const int N = 50;

    for (int i=0;i<3;i++) {
        set_robot_position(ROLL, angles[i]);
        vTaskDelay(pdMS_TO_TICKS(2000));

        for (int j=0;j<N;j++) {
            /* 通常流程：读取→滤波→温补→姿态解算 */
            imu_sample_t s; 
            if (imu_read_once(&s) == ESP_OK) {
                imu_lpf_update(&s);
                imu_apply_temp_comp(s.temperature_c);
                attitude_update(s.ax, s.ay, s.az, s.gx, s.gy, s.gz);
            }
            float r,p,y; attitude_get_rpy(&r,&p,&y);
            roll_err_sum += fabsf(r - angles[i]*((float)M_PI/180.f));
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }

    float avg_err = (roll_err_sum / (3.f*N)) * 180.f/(float)M_PI;
    ESP_LOGI(TAG, "Static roll mean error: %.2f deg", avg_err);
}

void test_dynamic_response(float freq_hz) {
    ESP_LOGI(TAG, "[stub] Dynamic response test at %.2f Hz (not implemented)", freq_hz);
}

void evaluate_stability(float seconds) {
    ESP_LOGI(TAG, "[stub] Stability test for %.1f s (not implemented)", seconds);
}

void run_imu_performance_test(void)
{
    ESP_LOGI(TAG, "IMU performance tests...");
    test_tilt_angles(45.f);
    test_dynamic_response(1.0f);
    evaluate_stability(10.0f);
}
