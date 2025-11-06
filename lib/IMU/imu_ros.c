// lib/IMU/imu_ros.c —— 兼容无 micro-ROS 的桩实现
#include "imu_ros.h"
#include "imu_hal.h"
#include "imu_filter.h"
#include "esp_log.h"

#ifndef HAS_MICRO_ROS
// —— 桩实现（不依赖 rcl/rclc）——
rcl_ret_t imu_ros_init_publisher(rcl_node_t* node) {
    (void)node;
    ESP_LOGW("IMU_ROS", "micro-ROS disabled; using stub publisher.");
    return 0; // 视为 RCL_RET_OK
}
rcl_ret_t imu_ros_publish_once(void) {
    return 0; // 视为 RCL_RET_OK
}

#else
// —— 真实实现（以后开启 micro-ROS 时再用）——
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <sensor_msgs/msg/imu.h>
#include <micro_ros_utilities/string_utilities.h>
#include "esp_timer.h"

static rcl_publisher_t s_pub;
static sensor_msgs__msg__Imu s_msg;

rcl_ret_t imu_ros_init_publisher(rcl_node_t* node)
{
    rcl_ret_t rc = rclc_publisher_init_default(
        &s_pub, node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "robot/imu_data");
    if (rc != RCL_RET_OK) return rc;
    s_msg.header.frame_id = micro_ros_string_utilities_set(s_msg.header.frame_id, "imu_link");
    return RCL_RET_OK;
}

static inline void fill_time_stamp(builtin_interfaces__msg__Time* t)
{
    int64_t now = esp_timer_get_time();
    t->sec = now / 1000000;
    t->nanosec = (now % 1000000) * 1000;
}

rcl_ret_t imu_ros_publish_once(void)
{
    imu_sample_t f;        // 由你的 imu_filter 提供
    imu_get_filtered(&f);  // 若接口不同，按你的实现改名

    float qx,qy,qz,qw;
    attitude_get_quat(&qx,&qy,&qz,&qw);

    fill_time_stamp(&s_msg.header.stamp);
    s_msg.linear_acceleration.x = f.ax;
    s_msg.linear_acceleration.y = f.ay;
    s_msg.linear_acceleration.z = f.az;
    s_msg.angular_velocity.x    = f.gx;
    s_msg.angular_velocity.y    = f.gy;
    s_msg.angular_velocity.z    = f.gz;
    s_msg.orientation.x = qx; s_msg.orientation.y = qy;
    s_msg.orientation.z = qz; s_msg.orientation.w = qw;

    return rcl_publish(&s_pub, &s_msg, NULL);
}
#endif
