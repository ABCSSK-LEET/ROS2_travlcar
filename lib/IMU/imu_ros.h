// include/imu_ros.h
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

#ifndef HAS_MICRO_ROS
// —— 未启用 micro-ROS：提供占位类型，避免包含 <rcl/rcl.h> —— 
typedef int  rcl_ret_t;
typedef void rcl_node_t;
#else
#include <rcl/rcl.h>
#endif

rcl_ret_t imu_ros_init_publisher(rcl_node_t* node);
rcl_ret_t imu_ros_publish_once(void);

#ifdef __cplusplus
}
#endif
