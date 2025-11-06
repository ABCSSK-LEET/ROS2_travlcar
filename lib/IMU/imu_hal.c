#include "imu_hal.h"
#include "imu_config.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <math.h>
#include <string.h>

/* 你已有的底层 IMU 驱动头（按你的环境提供）
 * 需提供：imu_handle_t、imu_create()、imu_get_accel/gyro/temp()、
 *         imu_set_*range/bandwidth()、imu_set_*offset()、imu_wake_up() 等。
 */
#include "imu_driver.h"

static const char* TAG = "IMU_HAL";
static imu_handle_t s_imu = NULL;

/* 滤波状态与参数 */
static imu_sample_t s_filt = {0};
static float s_alpha_acc = IMU_ALPHA_ACCEL;
static float s_alpha_gyr = IMU_ALPHA_GYRO;

/* I2C 安装 */
static esp_err_t i2c_master_init(void)
{
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    ESP_RETURN_ON_ERROR(i2c_param_config(I2C_MASTER_NUM, &conf), TAG, "param");
    ESP_RETURN_ON_ERROR(i2c_driver_install(I2C_MASTER_NUM, conf.mode,
                        0, 0, 0), TAG, "install");
    return ESP_OK;
}

esp_err_t imu_setup(void)
{
    ESP_RETURN_ON_ERROR(i2c_master_init(), TAG, "i2c");

    s_imu = imu_create(I2C_MASTER_NUM, IMU_I2C_ADDRESS);
    if (!s_imu) {
        ESP_LOGE(TAG, "IMU not found at 0x%02X", IMU_I2C_ADDRESS);
        return ESP_FAIL;
    }

    /* 量程/带宽按需调整：以下枚举常由你的 imu_driver.h 定义 */
    imu_set_accel_range(s_imu, IMU_ACCEL_RANGE_8_G);
    imu_set_gyro_range(s_imu, IMU_GYRO_RANGE_500_DEG);
    imu_set_filter_bandwidth(s_imu, IMU_BAND_21_HZ);
    imu_set_temp_enabled(s_imu, true);
    imu_wake_up(s_imu);

    ESP_LOGI(TAG, "IMU created & configured");

    /* 静态标定（可选） */
    calibrate_imu(500);

    return ESP_OK;
}

/* LSB -> 物理量转换并读取一次 */
esp_err_t imu_read_once(imu_sample_t* out)
{
    if (!s_imu || !out) return ESP_ERR_INVALID_STATE;

    imu_accel_t a; imu_gyro_t g; float t;
    ESP_RETURN_ON_ERROR(imu_get_accel(s_imu, &a), TAG, "accel");
    ESP_RETURN_ON_ERROR(imu_get_gyro (s_imu, &g), TAG, "gyro");
    ESP_RETURN_ON_ERROR(imu_get_temp (s_imu, &t), TAG, "temp");

    /* LSB→g→m/s^2，LSB→deg/s→rad/s */
    out->ax = a.x * IMU_ACCEL_SCALE_FACTOR * 9.80665f;
    out->ay = a.y * IMU_ACCEL_SCALE_FACTOR * 9.80665f;
    out->az = a.z * IMU_ACCEL_SCALE_FACTOR * 9.80665f;

    const float d2r = (float)M_PI / 180.0f;
    out->gx = (g.x * IMU_GYRO_SCALE_FACTOR) * d2r;
    out->gy = (g.y * IMU_GYRO_SCALE_FACTOR) * d2r;
    out->gz = (g.z * IMU_GYRO_SCALE_FACTOR) * d2r;

    out->temperature_c = t;
    return ESP_OK;
}

void imu_lpf_update(const imu_sample_t* in)
{
    if (!in) return;

    /* 一阶 IIR：y = α y + (1-α) x */
    s_filt.ax = s_alpha_acc * s_filt.ax + (1.f - s_alpha_acc) * in->ax;
    s_filt.ay = s_alpha_acc * s_filt.ay + (1.f - s_alpha_acc) * in->ay;
    s_filt.az = s_alpha_acc * s_filt.az + (1.f - s_alpha_acc) * in->az;

    s_filt.gx = s_alpha_gyr * s_filt.gx + (1.f - s_alpha_gyr) * in->gx;
    s_filt.gy = s_alpha_gyr * s_filt.gy + (1.f - s_alpha_gyr) * in->gy;
    s_filt.gz = s_alpha_gyr * s_filt.gz + (1.f - s_alpha_gyr) * in->gz;

    s_filt.temperature_c = in->temperature_c;
}

void imu_get_filtered(imu_sample_t* out)
{
    if (out) *out = s_filt;
}

void imu_set_lpf_alpha(float alpha_accel, float alpha_gyro)
{
    if (alpha_accel > 0.f && alpha_accel < 1.f) s_alpha_acc = alpha_accel;
    if (alpha_gyro  > 0.f && alpha_gyro  < 1.f) s_alpha_gyr = alpha_gyro;
}

void imu_apply_temp_comp(float temp_c)
{
    const float dT = temp_c - IMU_TEMP_REF_C;
    s_filt.ax -= dT * IMU_TEMP_ACC_COEF;
    s_filt.ay -= dT * IMU_TEMP_ACC_COEF;
    s_filt.az -= dT * IMU_TEMP_ACC_Z_COEF;

    s_filt.gx -= dT * IMU_TEMP_GYRO_COEF;
    s_filt.gy -= dT * IMU_TEMP_GYRO_COEF;
    s_filt.gz -= dT * IMU_TEMP_GYRO_COEF;
}

esp_err_t calibrate_imu(int sample_count)
{
    if (!s_imu) return ESP_ERR_INVALID_STATE;

    ESP_LOGI(TAG, "Calibrating IMU... keep still");
    double ax=0, ay=0, az=0, gx=0, gy=0, gz=0;

    for (int i=0; i<sample_count; ++i) {
        imu_accel_t a; imu_gyro_t g;
        imu_get_accel(s_imu, &a);
        imu_get_gyro (s_imu, &g);
        ax += a.x; ay += a.y; az += a.z;
        gx += g.x; gy += g.y; gz += g.z;
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    const double invN = 1.0 / sample_count;
    const float ax_off = (float)(-ax * invN);
    const float ay_off = (float)(-ay * invN);
    /* Z 轴重力校正（理想为 +1g） */
    const float az_mean = (float)(az * invN);
    const float g_cal   = 1.0f - (az_mean + 1.0f);
    const float az_off  = (float)(-az_mean - g_cal);

    const float gx_off = (float)(-gx * invN);
    const float gy_off = (float)(-gy * invN);
    const float gz_off = (float)(-gz * invN);

    /* 若驱动支持，写入硬件偏置；否则在上层做软件补偿 */
    if (imu_support_hardware_calibration(s_imu)) {
        imu_set_accel_offset(s_imu, ax_off, ay_off, az_off);
        imu_set_gyro_offset (s_imu, gx_off, gy_off, gz_off);
        ESP_LOGI(TAG, "Offsets written to IMU registers");
    } else {
        ESP_LOGI(TAG, "Use software offsets (not shown here)");
    }

    ESP_LOGI(TAG, "Accel offset: %.6f, %.6f, %.6f", ax_off, ay_off, az_off);
    ESP_LOGI(TAG, "Gyro  offset: %.6f, %.6f, %.6f", gx_off, gy_off, gz_off);

    return ESP_OK;
}
