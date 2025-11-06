#include "imu_driver.h"
#include <stdlib.h>

struct imu_dev_s {
    i2c_port_t port;
    uint8_t addr;
    imu_accel_range_t accel_r;
    imu_gyro_range_t  gyro_r;
    imu_filter_band_t band;
    bool temp_en;
    float ax_off, ay_off, az_off;
    float gx_off, gy_off, gz_off;
};

imu_handle_t imu_create(i2c_port_t port, uint8_t i2c_addr) {
    struct imu_dev_s* p = (struct imu_dev_s*)calloc(1, sizeof(*p));
    if (!p) return NULL;
    p->port = port; p->addr = i2c_addr;
    p->accel_r = IMU_ACCEL_RANGE_8_G;
    p->gyro_r  = IMU_GYRO_RANGE_500_DEG;
    p->band    = IMU_BAND_21_HZ;
    p->temp_en = true;
    return p;
}

esp_err_t imu_set_accel_range(imu_handle_t h, imu_accel_range_t r){ if(!h) return ESP_ERR_INVALID_ARG; h->accel_r=r; return ESP_OK; }
esp_err_t imu_set_gyro_range (imu_handle_t h, imu_gyro_range_t  r){ if(!h) return ESP_ERR_INVALID_ARG; h->gyro_r =r; return ESP_OK; }
esp_err_t imu_set_filter_bandwidth(imu_handle_t h, imu_filter_band_t b){ if(!h) return ESP_ERR_INVALID_ARG; h->band=b; return ESP_OK; }
esp_err_t imu_set_temp_enabled(imu_handle_t h, bool en){ if(!h) return ESP_ERR_INVALID_ARG; h->temp_en=en; return ESP_OK; }
esp_err_t imu_wake_up(imu_handle_t h){ return h?ESP_OK:ESP_ERR_INVALID_ARG; }

esp_err_t imu_get_accel(imu_handle_t h, imu_accel_t* out){
    if(!h||!out) return ESP_ERR_INVALID_ARG;
    out->x = out->y = 0.0f; out->z = 1.0f;             // ×®£º¾²Ö¹+1g
    return ESP_OK;
}
esp_err_t imu_get_gyro(imu_handle_t h, imu_gyro_t* out){
    if(!h||!out) return ESP_ERR_INVALID_ARG;
    out->x = out->y = out->z = 0.0f;                   // ×®£ºÎÞ½ÇËÙ
    return ESP_OK;
}
esp_err_t imu_get_temp(imu_handle_t h, float* temp_c){
    if(!h||!temp_c) return ESP_ERR_INVALID_ARG;
    *temp_c = 25.0f;                                   // ×®£ºÊÒÎÂ
    return ESP_OK;
}

bool imu_support_hardware_calibration(imu_handle_t h){ (void)h; return false; }
esp_err_t imu_set_accel_offset(imu_handle_t h, float ox, float oy, float oz){
    if(!h) return ESP_ERR_INVALID_ARG; 
    h->ax_off=ox; 
    h->ay_off=oy; 
    h->az_off=oz; 
    return ESP_OK;
}
esp_err_t imu_set_gyro_offset(imu_handle_t h, float ox, float oy, float oz){
    if(!h) return ESP_ERR_INVALID_ARG; 
    h->gx_off=ox; 
    h->gy_off=oy; 
    h->gz_off=oz; 
    return ESP_OK;
}
