// lino_xrce_compat.cpp -- LINO_XRCE_NATIVE rcl/rclc/rmw compatibility layer.
// Implements the subset of rcl/rclc/rmw_microxrcedds that firmware/src/main.cpp
// and common/lib use, on top of lino_xrce_session (Micro-XRCE-DDS-Client +
// Micro-CDR only). No rcl, rclc, rmw, rosidl or colcon anywhere in this file.
#include <cstring>
#include <strings.h>
#include <cstdlib>
#include <ctime>
#include <chrono>
#include "rcl/rcl.h"
#include "rclc/rclc.h"
#include "rclc/executor.h"
#include "rmw_microros/rmw_microros.h"
#include "micro_ros_utilities/string_utilities.h"
#include "lino_xrce_session.h"
#include "mcu_env.h"
#if defined(LINO_ZEPHYR)
#include "lino_xrce_zephyr_transport.h"
#include <Arduino.h>
#elif !defined(LINO_HOST)
#include "lino_xrce_transport.h"
#include <Arduino.h>
#if defined(ARDUINO_ARCH_RP2040)
#include "lino_console.h"
#endif
#endif

#if !defined(LINO_HOST)
// Board time base for the XRCE client (upstream src/c/util/time.c is
// excluded from the PIO build: it needs clock_gettime, absent in
// newlib-nano). Monotonic microseconds from the platform timer.
#if defined(ARDUINO_ARCH_RP2040)
#include <pico/time.h>
#elif defined(ESP32)
#include <esp_timer.h>
#endif
extern "C" int64_t uxr_millis(void)
{
#if defined(ARDUINO_ARCH_RP2040)
    return (int64_t)(time_us_64() / 1000);
#elif defined(ESP32)
    return (int64_t)(esp_timer_get_time() / 1000);
#elif defined(LINO_ZEPHYR)
    /* Zephyr shim: millis() is _lino_zephyr_now_us() / 1000 (k_uptime). */
    return (int64_t)millis();
#else
    return (int64_t)millis();
#endif
}
extern "C" int64_t uxr_nanos(void)
{
#if defined(ARDUINO_ARCH_RP2040)
    return (int64_t)time_us_64() * 1000;
#elif defined(ESP32)
    return (int64_t)esp_timer_get_time() * 1000;
#elif defined(LINO_ZEPHYR)
    return (int64_t)micros() * 1000;
#else
    return (int64_t)micros() * 1000;
#endif
}
#else
extern "C" int64_t uxr_millis(void);
extern "C" int64_t uxr_nanos(void);
#endif

namespace {
lino_xrce_session_t g_session;
bool g_session_ready = false;
/* True only after lino_xrce_session_connect() succeeds (see ensure_session,
 * called from rclc_support_init_with_options). Distinct from g_session_ready:
 * install_session_transport() may have run (transport installed, no session)
 * while still WAITING_AGENT, and a restarted agent answers stateless
 * GET_INFO but holds no session for this client -- so pinging must switch
 * from stateless ping to session-bound sync once connected. */
bool g_session_connected = false;
bool g_time_synced = false;
int g_domain_id = 0;
char g_agent_ip[64] = "127.0.0.1";
uint16_t g_agent_port = 8888;
bool g_use_udp = false;
#if defined(LINO_ZEPHYR)
lino_xrce_zephyr_transport_t g_zephyr_ctx;
#elif !defined(LINO_HOST)
lino_xrce_arduino_transport_t g_arduino_ctx;
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
WiFiUDP g_wifi_udp;
#endif
#endif

enum Kind {
    K_ODOMETRY, K_IMU, K_MAG, K_BATTERY, K_BOOL, K_RANGE, K_PRESSURE,
    K_TEMPERATURE, K_HUMIDITY, K_U8, K_U32, K_TWIST, K_TWIST_STAMPED
};

void on_twist(void *user, const geometry_msgs__msg__Twist *msg)
{
    rcl_subscription_t *sub = (rcl_subscription_t *)user;
    if (sub && sub->msg_out) {
        *(geometry_msgs__msg__Twist *)sub->msg_out = *msg;
        sub->pending = true;
    }
}
void on_twist_stamped(void *user, const geometry_msgs__msg__TwistStamped *msg)
{
    rcl_subscription_t *sub = (rcl_subscription_t *)user;
    if (sub && sub->msg_out) {
        *(geometry_msgs__msg__TwistStamped *)sub->msg_out = *msg;
        sub->pending = true;
    }
}

/* Install the transport (and session object) without connecting, so
 * rmw_uros_ping_agent() can probe before createEntities(). */
bool install_session_transport(void)
{
#if defined(LINO_ZEPHYR)
    /* Zephyr: lpuart1 byte stream, framing=true. Baud from the env block
     * (the same `baud` Serial.begin() used in setup()); serial only -- the
     * STM32 has no Wi-Fi, so an env asking for udp4 falls back here. */
    lino_xrce_zephyr_transport_init(&g_zephyr_ctx, envU32("baud", 4000000U));
    lino_xrce_session_init_with_callbacks(&g_session, g_agent_ip, g_agent_port,
        (uint16_t)g_domain_id, 0x4C494E4F, true,
        lino_xrce_zephyr_transport_open, lino_xrce_zephyr_transport_close,
        lino_xrce_zephyr_transport_write, lino_xrce_zephyr_transport_read,
        &g_zephyr_ctx);
#elif !defined(LINO_HOST)
    /* Board: serial (framing=true) or WiFiUDP (framing=false), chosen at
     * boot from the env partition by initUrosTransport(). */
    if (g_use_udp) {
#if defined(LINO_XRCE_HAVE_WIFI_UDP)
        lino_xrce_arduino_transport_init_udp(&g_arduino_ctx, &g_wifi_udp, g_agent_ip, g_agent_port);
        lino_xrce_session_init_with_callbacks(&g_session, g_agent_ip, g_agent_port,
            (uint16_t)g_domain_id, 0x4C494E4F, false,
            lino_xrce_arduino_transport_open, lino_xrce_arduino_transport_close,
            lino_xrce_arduino_transport_write, lino_xrce_arduino_transport_read,
            &g_arduino_ctx);
#else
        return false; /* env asks for udp4 on a board with no Wi-Fi */
#endif
    } else {
#if defined(ARDUINO_ARCH_RP2040)
        lino_xrce_arduino_transport_init_serial(&g_arduino_ctx, &linoConsoleStream());
#else
        lino_xrce_arduino_transport_init_serial(&g_arduino_ctx, &Serial);
#endif
        lino_xrce_session_init_with_callbacks(&g_session, g_agent_ip, g_agent_port,
            (uint16_t)g_domain_id, 0x4C494E4F, true,
            lino_xrce_arduino_transport_open, lino_xrce_arduino_transport_close,
            lino_xrce_arduino_transport_write, lino_xrce_arduino_transport_read,
            &g_arduino_ctx);
    }
#else
    lino_xrce_session_init(&g_session, g_agent_ip, g_agent_port, (uint16_t)g_domain_id, 0x4C494E4F);
#endif
    lino_xrce_session_set_twist_callback(&g_session, on_twist, nullptr);
    lino_xrce_session_set_twist_stamped_callback(&g_session, on_twist_stamped, nullptr);
    return true;
}

bool ensure_session(void)
{
    if (g_session_ready) return true;
    g_session_connected = false;
    /* A new session has not synced yet: a previous session's
     * g_time_synced must not make rmw_uros_epoch_synchronized() lie. */
    g_time_synced = false;
    if (!install_session_transport()) return false;
    if (!lino_xrce_session_connect(&g_session)) return false;
    g_session_connected = true;
    g_session_ready = true;
    return true;
}

#define TS_DEF(Type, Dds, Kind, Ser) \
    const rosidl_message_type_support_t *lino_xrce_type_support_##Type(void) \
    { static const rosidl_message_type_support_t ts = { Dds, Kind, (bool (*)(ucdrBuffer *, const void *))Ser }; return &ts; }
} // namespace

extern "C" {
TS_DEF(Odometry, LINO_DDS_ODOMETRY, K_ODOMETRY, lino_xrce_serialize_Odometry)
TS_DEF(Imu, LINO_DDS_IMU, K_IMU, lino_xrce_serialize_Imu)
TS_DEF(MagneticField, LINO_DDS_MAGNETIC_FIELD, K_MAG, lino_xrce_serialize_MagneticField)
TS_DEF(BatteryState, LINO_DDS_BATTERY_STATE, K_BATTERY, lino_xrce_serialize_BatteryState)
TS_DEF(Bool, LINO_DDS_BOOL, K_BOOL, lino_xrce_serialize_Bool)
TS_DEF(Range, LINO_DDS_RANGE, K_RANGE, lino_xrce_serialize_Range)
TS_DEF(FluidPressure, LINO_DDS_FLUID_PRESSURE, K_PRESSURE, lino_xrce_serialize_FluidPressure)
TS_DEF(Temperature, LINO_DDS_TEMPERATURE, K_TEMPERATURE, lino_xrce_serialize_Temperature)
TS_DEF(RelativeHumidity, LINO_DDS_RELATIVE_HUMIDITY, K_HUMIDITY, lino_xrce_serialize_RelativeHumidity)
TS_DEF(UInt8MultiArray, LINO_DDS_UINT8_MULTI_ARRAY, K_U8, lino_xrce_serialize_UInt8MultiArray)
TS_DEF(UInt32MultiArray, LINO_DDS_UINT32_MULTI_ARRAY, K_U32, lino_xrce_serialize_UInt32MultiArray)
TS_DEF(Twist, LINO_DDS_TWIST, K_TWIST, lino_xrce_serialize_Twist)
TS_DEF(TwistStamped, LINO_DDS_TWIST_STAMPED, K_TWIST_STAMPED, lino_xrce_serialize_TwistStamped)

rcl_allocator_t rcl_get_default_allocator(void) { rcl_allocator_t a{}; return a; }
rcl_init_options_t rcl_get_zero_initialized_init_options(void) { rcl_init_options_t o{}; return o; }
rcl_ret_t rcl_init_options_init(rcl_init_options_t *o, rcl_allocator_t) { (void)o; return RCL_RET_OK; }
rcl_ret_t rcl_init_options_set_domain_id(rcl_init_options_t *o, size_t d) { o->domain_id = (int)d; g_domain_id = (int)d; return RCL_RET_OK; }
rcl_ret_t rcl_init_options_fini(rcl_init_options_t *) { return RCL_RET_OK; }
rcl_context_t *rcl_context_get_rmw_context(rcl_context_t *c) { return c; }
rcl_ret_t rcl_node_fini(rcl_node_t *) { return RCL_RET_OK; }
rcl_ret_t rcl_publisher_fini(rcl_publisher_t *p, rcl_node_t *) { p->valid = false; return RCL_RET_OK; }
rcl_ret_t rcl_subscription_fini(rcl_subscription_t *s, rcl_node_t *) { s->valid = false; return RCL_RET_OK; }
rcl_ret_t rcl_timer_fini(rcl_timer_t *t) { t->valid = false; return RCL_RET_OK; }

rcl_ret_t rcl_publish(rcl_publisher_t *pub, const void *msg, void *)
{
    if (!pub->valid || !g_session_ready) return RCL_RET_ERROR;
    if (!pub->serialize) return RCL_RET_ERROR;
    return lino_xrce_session_publish(&g_session, pub->datawriter, pub->reliable, pub->serialize, msg)
        ? RCL_RET_OK : RCL_RET_ERROR;
}

rcl_ret_t rclc_support_init_with_options(rclc_support_t *support, uint64_t, const char *,
                                         rcl_init_options_t *init_options, rcl_allocator_t *)
{
    (void)support; (void)init_options;
    // Agent address from the env partition (same keys as uros_transport).
    const char *ip = envGet("agent_ip", "127.0.0.1");
    if (ip && ip[0]) std::snprintf(g_agent_ip, sizeof(g_agent_ip), "%s", ip);
    g_agent_port = (uint16_t)envU16("agent_port", 8888);
    if (!ensure_session()) return RCL_RET_ERROR;
    return RCL_RET_OK;
}
rcl_ret_t rclc_support_fini(rclc_support_t *)
{
    if (g_session_ready) { lino_xrce_session_close(&g_session); g_session_ready = false; }
    /* destroyEntities() reaches here via rclc_support_fini(): a torn-down
     * session must ping statelessly again, not session-sync, and must
     * not report a time sync it can no longer serve. */
    g_session_connected = false;
    g_time_synced = false;
    return RCL_RET_OK;
}
rcl_ret_t rclc_node_init_default(rcl_node_t *node, const char *, const char *, rclc_support_t *)
{ node->impl = nullptr; return RCL_RET_OK; }

static rcl_ret_t init_pub(rcl_publisher_t *pub, const rosidl_message_type_support_t *ts,
                          const char *topic, bool reliable)
{
    if (!ensure_session()) return RCL_RET_ERROR;
    pub->reliable = reliable; pub->kind = ts->kind; pub->serialize = ts->serialize; pub->valid = false;
    uxrObjectId dw;
    if (!lino_xrce_session_create_publisher(&g_session, topic, ts->dds_type, reliable, 1, &dw))
        return RCL_RET_ERROR;
    pub->datawriter = dw; pub->valid = true;
    return RCL_RET_OK;
}
rcl_ret_t rclc_publisher_init_default(rcl_publisher_t *p, const rcl_node_t *, const rosidl_message_type_support_t *ts, const char *t)
{ return init_pub(p, ts, t, true); }
rcl_ret_t rclc_publisher_init_best_effort(rcl_publisher_t *p, const rcl_node_t *, const rosidl_message_type_support_t *ts, const char *t)
{ return init_pub(p, ts, t, false); }

static rcl_ret_t init_sub(rcl_subscription_t *sub, const rosidl_message_type_support_t *ts,
                          const char *topic, bool reliable)
{
    if (!ensure_session()) return RCL_RET_ERROR;
    sub->kind = ts->kind; sub->valid = false; sub->pending = false; sub->msg_out = nullptr;
    uxrObjectId dr; uint16_t req;
    if (!lino_xrce_session_create_subscriber(&g_session, topic, ts->dds_type, reliable, 1, &dr, &req))
        return RCL_RET_ERROR;
    sub->datareader = dr; sub->valid = true;
    // Bind the session dispatch to this subscription object.
    if (ts->kind == K_TWIST) lino_xrce_session_set_twist_callback(&g_session, on_twist, sub);
    if (ts->kind == K_TWIST_STAMPED) lino_xrce_session_set_twist_stamped_callback(&g_session, on_twist_stamped, sub);
    return RCL_RET_OK;
}
rcl_ret_t rclc_subscription_init_default(rcl_subscription_t *s, const rcl_node_t *, const rosidl_message_type_support_t *ts, const char *t)
{ return init_sub(s, ts, t, true); }
rcl_ret_t rclc_subscription_init(rcl_subscription_t *s, const rcl_node_t *, const rosidl_message_type_support_t *ts, const char *t, void *)
{ return init_sub(s, ts, t, false); }

rcl_ret_t rclc_timer_init_default2(rcl_timer_t *timer, rclc_support_t *, int64_t period_ns,
                                   rcl_timer_callback_t cb, bool)
{
    timer->callback = cb; timer->period_ns = period_ns; timer->last_call_ns = 0; timer->valid = true;
    return RCL_RET_OK;
}

rclc_executor_t rclc_executor_get_zero_initialized_executor(void)
{ rclc_executor_t e; std::memset(&e, 0, sizeof(e)); return e; }
rcl_ret_t rclc_executor_init(rclc_executor_t *e, rcl_context_t *ctx, size_t, rcl_allocator_t *)
{ e->context = ctx; e->n_subs = 0; e->timer = nullptr; return RCL_RET_OK; }
rcl_ret_t rclc_executor_add_subscription(rclc_executor_t *e, rcl_subscription_t *sub, void *msg,
                                         void (*cb)(const void *), int)
{
    if (e->n_subs < 8) { e->subs[e->n_subs++] = sub; }
    sub->msg_out = msg; sub->callback = cb;
    return RCL_RET_OK;
}
rcl_ret_t rclc_executor_add_timer(rclc_executor_t *e, rcl_timer_t *t) { e->timer = t; return RCL_RET_OK; }

static void drain_subs(rclc_executor_t *e)
{
    for (int i = 0; i < e->n_subs; i++) {
        if (e->subs[i]->pending && e->subs[i]->callback) {
            e->subs[i]->callback(e->subs[i]->msg_out);
            e->subs[i]->pending = false;
        }
    }
}
static void maybe_timer(rclc_executor_t *e)
{
    if (!e->timer || !e->timer->valid || e->timer->period_ns <= 0) return;
    int64_t now = uxr_nanos();
    if (now - e->timer->last_call_ns >= e->timer->period_ns) {
        int64_t last = e->timer->last_call_ns;
        if (last == 0 || now - last > 2 * e->timer->period_ns) {
            /* First tick, or more than two periods behind: re-anchor
             * to now and drop the missed ticks instead of firing a
             * burst of catch-up callbacks. */
            e->timer->last_call_ns = now;
        } else {
            /* Fixed phase: advance by exactly one period, not to
             * `now`. Setting last_call_ns = now accumulated every
             * 1-3 ms of USB/CPU jitter as permanent rate loss
             * (20 ms + 3 ms = 23 ms -> 43 Hz on the RP2040). */
            e->timer->last_call_ns = last + e->timer->period_ns;
        }
        e->timer->callback(e->timer, last);
    }
}
/* How long a spin may wait for inbound data: at most until the next
 * timer deadline, and never more than the caller's timeout. Passing
 * the caller's 100 ms straight to uxr_run_session_timeout() stalls
 * every loop() iteration for the full 100 ms (that function
 * re-listens until its timeout expires, even after a message
 * arrives), so a 20 ms control period ran at 100 + 20 ms = 8.33 Hz.
 * With the deadline cap, spin_some blocks only until the timer is
 * due or a /cmd_vel sample lands, then maybe_timer() fires on time. */
static int spin_wait_ms(rclc_executor_t *e, int64_t timeout_ns)
{
    if (timeout_ns <= 0) return 0;
    if (!e->timer || !e->timer->valid || e->timer->period_ns <= 0) return 0;
    int64_t deadline = e->timer->last_call_ns + e->timer->period_ns;
    int64_t now = uxr_nanos();
    if (deadline <= now) return 0;
    int64_t wait_ns = deadline - now;
    if (wait_ns > timeout_ns) wait_ns = timeout_ns;
    /* < 1 ms until the deadline: return 0, not 1. Forcing 1 ms made
     * every high-rate tick (e.g. a 200+ Hz simple-message timer)
     * stall for an extra millisecond. */
    return (int)(wait_ns / 1000000);
}
rcl_ret_t rclc_executor_spin_some(rclc_executor_t *e, int64_t timeout_ns)
{
    if (g_session_ready) lino_xrce_session_spin_until_data(&g_session, spin_wait_ms(e, timeout_ns));
    drain_subs(e);
    maybe_timer(e);
    return RCL_RET_OK;
}
rcl_ret_t rclc_executor_spin_all(rclc_executor_t *e, int64_t timeout_ns)
{
    if (g_session_ready) lino_xrce_session_spin_until_data(&g_session, spin_wait_ms(e, timeout_ns));
    drain_subs(e);
    maybe_timer(e);
    return RCL_RET_OK;
}
rcl_ret_t rclc_executor_fini(rclc_executor_t *) { return RCL_RET_OK; }

rmw_ret_t rmw_uros_ping_agent(int timeout_ms, int attempts)
{
    if (g_session_connected) {
        /* AGENT_CONNECTED: session-bound TIMESTAMP (uxr_sync_session on
         * session.info.id). A freshly restarted MicroXRCEAgent still answers
         * stateless GET_INFO with OK but holds no ProxyClient session for
         * this client_key, so it drops the session TIMESTAMP and sync times
         * out -> RMW_RET_ERROR -> main.cpp AGENT_DISCONNECTED ->
         * destroyEntities() -> WAITING_AGENT -> createEntities() reconnect.
         * The old stateless ping masked exactly this restart. */
        return lino_xrce_session_sync(&g_session, timeout_ms) ? RMW_RET_OK : RMW_RET_ERROR;
    }
    /* WAITING_AGENT: no session yet -- stateless GET_INFO to discover an agent. */
    if (!g_session_ready && !install_session_transport()) return RMW_RET_ERROR;
    return lino_xrce_session_ping(&g_session, timeout_ms, (uint8_t)attempts) ? RMW_RET_OK : RMW_RET_ERROR;
}
rmw_ret_t rmw_uros_sync_session(int timeout_ms)
{
    if (!g_session_ready || !lino_xrce_session_sync(&g_session, timeout_ms)) return RMW_RET_ERROR;
    g_time_synced = true;
    return RMW_RET_OK;
}
bool rmw_uros_epoch_synchronized(void) { return g_time_synced; }
int64_t rmw_uros_epoch_nanos(void) { return g_session_ready ? lino_xrce_session_epoch_nanos(&g_session) : 0; }
void rmw_uros_set_context_entity_destroy_session_timeout(rmw_context_t *, int) {}
void rmw_uros_set_custom_transport(bool, void *, void *, void *, void *, void *) {}

lino_string_t micro_ros_string_utilities_set(lino_string_t str, const char *s)
{
    size_t len = s ? std::strlen(s) : 0;
    if (str.data && str.capacity > len) {
        std::memcpy(str.data, s, len); str.data[len] = 0; str.size = len;
    } else {
        char *nd = (char *)std::realloc(str.data, len + 1);
        if (!nd) return str;
        std::memcpy(nd, s, len); nd[len] = 0;
        str.data = nd; str.size = len; str.capacity = len + 1;
    }
    return str;
}
} // extern "C"

// C++ linkage: main.cpp declares these without extern "C".
bool initUrosTransport(void)
{
    // Address + transport from the env partition (same keys as
    // uros_transport.cpp). The session itself is created in
    // rclc_support_init_with_options; this only records the choice.
    const char *ip = envGet("agent_ip", "127.0.0.1");
    if (ip && ip[0]) std::snprintf(g_agent_ip, sizeof(g_agent_ip), "%s", ip);
    g_agent_port = (uint16_t)envU16("agent_port", 8888);
#if defined(LINO_HOST)
    g_use_udp = true; /* host Sim MCU is udp4 only */
#else
    const char *mode = envGet("transport", "serial");
    g_use_udp = (::strcasecmp(mode, "udp4") == 0 || ::strcasecmp(mode, "udp") == 0
                 || ::strcasecmp(mode, "wifi") == 0);
#if !defined(LINO_XRCE_HAVE_WIFI_UDP)
    if (g_use_udp) g_use_udp = false; /* no Wi-Fi on this board: serial only */
#endif
#endif
    return true;
}
bool urosTransportIsUdp(void) { return g_use_udp; }
void lino_xrce_batch_begin(void) { if (g_session_ready) lino_xrce_session_defer_begin(&g_session); }
void lino_xrce_batch_end(void) { if (g_session_ready) lino_xrce_session_defer_end(&g_session); }



// __init/__fini for every message type (zero-init; fini frees owned strings/arrays).
#define MSG_INIT_FINI(Type) \
    extern "C" bool Type##__init(Type *m) { std::memset(m, 0, sizeof(*m)); return true; } \
    extern "C" bool Type##__fini(Type *m) { std::memset(m, 0, sizeof(*m)); return true; }
MSG_INIT_FINI(nav_msgs__msg__Odometry)
MSG_INIT_FINI(sensor_msgs__msg__Imu)
MSG_INIT_FINI(sensor_msgs__msg__MagneticField)
MSG_INIT_FINI(sensor_msgs__msg__BatteryState)
MSG_INIT_FINI(sensor_msgs__msg__Range)
MSG_INIT_FINI(sensor_msgs__msg__FluidPressure)
MSG_INIT_FINI(sensor_msgs__msg__Temperature)
MSG_INIT_FINI(sensor_msgs__msg__RelativeHumidity)
MSG_INIT_FINI(std_msgs__msg__Bool)
MSG_INIT_FINI(std_msgs__msg__UInt8MultiArray)
MSG_INIT_FINI(std_msgs__msg__UInt32MultiArray)
MSG_INIT_FINI(geometry_msgs__msg__Twist)
MSG_INIT_FINI(geometry_msgs__msg__TwistStamped)
MSG_INIT_FINI(geometry_msgs__msg__Vector3)
MSG_INIT_FINI(builtin_interfaces__msg__Time)
