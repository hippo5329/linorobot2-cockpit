/* Native (LINO_XRCE_NATIVE) rcl compatibility layer over lino_xrce.
 * Only the subset firmware/src/main.cpp and common/lib use. */
#ifndef LINO_XRCE_COMPAT_RCL_H
#define LINO_XRCE_COMPAT_RCL_H
#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <uxr/client/core/session/object_id.h>
#include "lino_xrce_msgs.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum { RCL_RET_OK = 0, RCL_RET_ERROR = 1, RCL_RET_TIMEOUT = 2 } rcl_ret_t;
typedef enum { RMW_RET_OK = 0, RMW_RET_ERROR = 1 } rmw_ret_t;
#define RCL_MS_TO_NS(ms) ((int64_t)(ms) * 1000000LL)

typedef struct { void *impl; } rcl_allocator_t;
typedef struct { int domain_id; } rcl_init_options_t;
typedef struct { void *impl; } rcl_context_t;
typedef struct { rcl_context_t context; } rclc_support_t;
typedef struct { void *impl; } rcl_node_t;
typedef rcl_context_t rmw_context_t;
typedef struct { int history; int depth; int reliability; } rmw_qos_profile_t;
#define rmw_qos_profile_default ((rmw_qos_profile_t){0, 10, 1})
#define RMW_QOS_POLICY_HISTORY_KEEP_LAST 1
#define RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT 2
#define RMW_QOS_POLICY_RELIABILITY_RELIABLE 1
int64_t uxr_millis(void);
int64_t uxr_nanos(void);
rmw_ret_t rmw_uros_ping_agent(int timeout_ms, int attempts);
rmw_ret_t rmw_uros_sync_session(int timeout_ms);
bool rmw_uros_epoch_synchronized(void);
int64_t rmw_uros_epoch_nanos(void);
void rmw_uros_set_context_entity_destroy_session_timeout(rmw_context_t *context, int timeout_ms);

typedef struct {
    uxrObjectId datawriter;
    bool reliable;
    bool valid;
    int kind; /* lino_xrce_kind_* */
    bool (*serialize)(ucdrBuffer *, const void *);
} rcl_publisher_t;
typedef struct {
    uxrObjectId datareader;
    bool valid;
    int kind;
    void *msg_out;
    bool pending;
    void (*callback)(const void *msg);
} rcl_subscription_t;
typedef struct {
    void (*callback)(void *timer, int64_t last_call_time);
    int64_t period_ns;
    int64_t last_call_ns;
    bool valid;
} rcl_timer_t;
typedef void (*rcl_timer_callback_t)(void *timer, int64_t last_call_time);

typedef struct {
    const char *dds_type;
    int kind;
    bool (*serialize)(ucdrBuffer *, const void *);
} rosidl_message_type_support_t;
#define ROSIDL_GET_MSG_TYPE_SUPPORT(pkg, msg, Type) lino_xrce_type_support_##Type()

rcl_allocator_t rcl_get_default_allocator(void);
rcl_init_options_t rcl_get_zero_initialized_init_options(void);
rcl_ret_t rcl_init_options_init(rcl_init_options_t *options, rcl_allocator_t allocator);
rcl_ret_t rcl_init_options_set_domain_id(rcl_init_options_t *options, size_t domain_id);
rcl_ret_t rcl_init_options_fini(rcl_init_options_t *options);
rcl_context_t *rcl_context_get_rmw_context(rcl_context_t *context);
rcl_ret_t rcl_node_fini(rcl_node_t *node);
rcl_ret_t rcl_publisher_fini(rcl_publisher_t *publisher, rcl_node_t *node);
rcl_ret_t rcl_subscription_fini(rcl_subscription_t *subscription, rcl_node_t *node);
rcl_ret_t rcl_timer_fini(rcl_timer_t *timer);
rcl_ret_t rcl_publish(rcl_publisher_t *publisher, const void *msg, void *info);

const rosidl_message_type_support_t *lino_xrce_type_support_Odometry(void);
const rosidl_message_type_support_t *lino_xrce_type_support_Imu(void);
const rosidl_message_type_support_t *lino_xrce_type_support_MagneticField(void);
const rosidl_message_type_support_t *lino_xrce_type_support_BatteryState(void);
const rosidl_message_type_support_t *lino_xrce_type_support_Bool(void);
const rosidl_message_type_support_t *lino_xrce_type_support_Range(void);
const rosidl_message_type_support_t *lino_xrce_type_support_FluidPressure(void);
const rosidl_message_type_support_t *lino_xrce_type_support_Temperature(void);
const rosidl_message_type_support_t *lino_xrce_type_support_RelativeHumidity(void);
const rosidl_message_type_support_t *lino_xrce_type_support_UInt8MultiArray(void);
const rosidl_message_type_support_t *lino_xrce_type_support_UInt32MultiArray(void);
const rosidl_message_type_support_t *lino_xrce_type_support_Twist(void);
const rosidl_message_type_support_t *lino_xrce_type_support_TwistStamped(void);

#ifdef __cplusplus
}
#endif
#endif
