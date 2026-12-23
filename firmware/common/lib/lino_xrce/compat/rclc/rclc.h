#ifndef LINO_XRCE_COMPAT_RCLC_H
#define LINO_XRCE_COMPAT_RCLC_H
#include "rcl/rcl.h"
#define RCLC_UNUSED(x) (void)(x)
#ifdef __cplusplus
extern "C" {
#endif
rcl_ret_t rclc_support_init_with_options(rclc_support_t *support, uint64_t options,
                                         const char *ros_namespace,
                                         rcl_init_options_t *init_options,
                                         rcl_allocator_t *allocator);
rcl_ret_t rclc_support_fini(rclc_support_t *support);
rcl_ret_t rclc_node_init_default(rcl_node_t *node, const char *name, const char *ns,
                                 rclc_support_t *support);
rcl_ret_t rclc_publisher_init_default(rcl_publisher_t *pub, const rcl_node_t *node,
                                      const rosidl_message_type_support_t *ts, const char *topic);
rcl_ret_t rclc_publisher_init_best_effort(rcl_publisher_t *pub, const rcl_node_t *node,
                                          const rosidl_message_type_support_t *ts, const char *topic);
rcl_ret_t rclc_subscription_init_default(rcl_subscription_t *sub, const rcl_node_t *node,
                                         const rosidl_message_type_support_t *ts, const char *topic);
rcl_ret_t rclc_subscription_init(rcl_subscription_t *sub, const rcl_node_t *node,
                                 const rosidl_message_type_support_t *ts, const char *topic,
                                 void *qos);
rcl_ret_t rclc_timer_init_default2(rcl_timer_t *timer, rclc_support_t *support,
                                   int64_t period_ns, rcl_timer_callback_t callback, bool autostart);
#ifdef __cplusplus
}
#endif
#endif
