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
/* Batch a control cycle's rcl_publish() calls into one XRCE flush (see
 * lino_xrce_session_defer_begin/end). No-ops when no session is up. */
void lino_xrce_batch_begin(void);
void lino_xrce_batch_end(void);
#endif
