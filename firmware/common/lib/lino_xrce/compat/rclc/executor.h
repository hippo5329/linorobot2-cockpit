#ifndef LINO_XRCE_COMPAT_RCLC_EXECUTOR_H
#define LINO_XRCE_COMPAT_RCLC_EXECUTOR_H
#include "rclc/rclc.h"
#ifdef __cplusplus
extern "C" {
#endif
typedef struct {
    rcl_context_t *context;
    rcl_subscription_t *subs[8];
    rcl_timer_t *timer;
    int n_subs;
} rclc_executor_t;
#define ON_NEW_DATA 0
rclc_executor_t rclc_executor_get_zero_initialized_executor(void);
rcl_ret_t rclc_executor_init(rclc_executor_t *executor, rcl_context_t *context,
                             size_t handles, rcl_allocator_t *allocator);
rcl_ret_t rclc_executor_add_subscription(rclc_executor_t *executor,
                                         rcl_subscription_t *subscription, void *msg,
                                         void (*callback)(const void *msg), int on_new_data);
rcl_ret_t rclc_executor_add_timer(rclc_executor_t *executor, rcl_timer_t *timer);
rcl_ret_t rclc_executor_spin_some(rclc_executor_t *executor, int64_t timeout_ns);
rcl_ret_t rclc_executor_spin_all(rclc_executor_t *executor, int64_t timeout_ns);
rcl_ret_t rclc_executor_fini(rclc_executor_t *executor);
#ifdef __cplusplus
}
#endif
#endif
