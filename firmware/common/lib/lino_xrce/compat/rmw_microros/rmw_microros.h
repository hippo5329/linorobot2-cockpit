#ifndef LINO_XRCE_COMPAT_RMW_MICROROS_H
#define LINO_XRCE_COMPAT_RMW_MICROROS_H
#include "rcl/rcl.h"
#ifdef __cplusplus
extern "C" {
#endif
rmw_ret_t rmw_uros_ping_agent(int timeout_ms, int attempts);
rmw_ret_t rmw_uros_sync_session(int timeout_ms);
bool rmw_uros_epoch_synchronized(void);
int64_t rmw_uros_epoch_nanos(void);
void rmw_uros_set_context_entity_destroy_session_timeout(rmw_context_t *context, int timeout_ms);
void rmw_uros_set_custom_transport(bool framing, void *args, void *open, void *close,
                                   void *write, void *read);
#ifdef __cplusplus
}
#endif
#endif
