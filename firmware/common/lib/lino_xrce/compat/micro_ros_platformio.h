/* Native (LINO_XRCE_NATIVE) replacement for micro_ros_platformio's umbrella
 * header. The firmware uses from it only rmw_microros's API, which the
 * lino_xrce compat layer (rmw_microros/rmw_microros.h) provides. Board
 * builds put this compat directory on the include path, so
 * `#include <micro_ros_platformio.h>` resolves here instead of to the
 * dropped micro_ros_platformio library. */
#ifndef LINO_XRCE_COMPAT_MICRO_ROS_PLATFORMIO_H
#define LINO_XRCE_COMPAT_MICRO_ROS_PLATFORMIO_H
#include "rmw_microros/rmw_microros.h"
#endif
