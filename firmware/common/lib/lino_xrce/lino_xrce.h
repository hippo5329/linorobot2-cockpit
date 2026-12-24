/* Root header for the lino_xrce PlatformIO library. PlatformIO's LDF
 * (chain+) only discovers a library from a header in its root, and the
 * rcl/rclc/rmw compat headers live under compat/ -- so main.cpp includes
 * this under LINO_XRCE_NATIVE, which pulls the whole library (session,
 * msgs, compat, transport) into the build. */
#ifndef LINO_XRCE_H
#define LINO_XRCE_H
#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rmw_microros/rmw_microros.h"
#include "micro_ros_utilities/string_utilities.h"
#endif
