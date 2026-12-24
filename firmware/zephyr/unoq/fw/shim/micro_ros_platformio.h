// micro_ros_platformio.h for the UNO Q (Zephyr) target: what the firmware uses
// from it is rmw_microros's API, which the native lino_xrce compat layer
// (firmware/common/lib/lino_xrce/compat/rmw_microros) provides directly.
// No micro_ros_zephyr_module, no rcl/rclc/rmw/rosidl.
#ifndef LINO_ZEPHYR_MICRO_ROS_PLATFORMIO_H
#define LINO_ZEPHYR_MICRO_ROS_PLATFORMIO_H
#include <rmw_microros/rmw_microros.h>
#endif
