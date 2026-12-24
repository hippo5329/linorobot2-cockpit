// lino_xrce_session.h -- native Micro-XRCE-DDS session for lino_xrce.
//
// Wraps uxrSession + a custom UDP transport (uxr_init_custom_transport),
// ping (uxr_ping_agent_attempts), session creation, best-effort + reliable
// output/input streams, participant creation (domain_id), topic + publisher
// + datawriter XML creation (rt/<topic>, exact ROS 2 DDS type name, QoS
// reliability/history/depth), subscriber + datareader XML creation,
// uxr_sync_session time sync, publish helpers, and on_topic dispatch for
// geometry_msgs/Twist and geometry_msgs/TwistStamped.
//
// Depends only on Micro-XRCE-DDS-Client + Micro-CDR + lino_xrce_msgs.h.
// The default transport is POSIX UDP (host / Sim MCU). Board builds install
// the Arduino serial (framing=true) or WiFiUDP (framing=false) callbacks
// from lino_xrce_transport.h via lino_xrce_session_init_with_callbacks();
// the session and entity code above the transport is unchanged.
#ifndef LINO_XRCE_SESSION_H
#define LINO_XRCE_SESSION_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <uxr/client/client.h>
#include <uxr/client/util/ping.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>
#include "lino_xrce_msgs.h"
#include "lino_xrce_time.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINO_XRCE_MAX_ENTITIES 32
#define LINO_XRCE_STREAM_BUF 4096

typedef struct {
    uxrSession session;
    uxrCustomTransport transport;
    uint8_t out_be_buf[LINO_XRCE_STREAM_BUF];
    uint8_t out_rel_buf[LINO_XRCE_STREAM_BUF];
    uint8_t in_rel_buf[LINO_XRCE_STREAM_BUF];
    uxrStreamId out_be;
    uxrStreamId out_rel;
    uxrStreamId in_be;
    uxrStreamId in_rel;
    uxrObjectId participant;
    uint16_t domain_id;
    uint32_t key;
    char agent_ip[64];
    uint16_t agent_port;
    int sock; /* POSIX UDP socket, -1 when closed */
    bool transport_is_posix;
    void *transport_args; /* args passed to uxr_init_custom_transport */
    uint64_t time_samples; /* TimeSyncWithCb running-average sample count */
    bool connected;
    int defer_depth; /* >0: publish/write prepare into the stream but do not flash */
    uint16_t next_id; /* per-type entity counter, starting at 1 */
    /* Twist / TwistStamped dispatch */
    void (*on_twist)(void *user, const geometry_msgs__msg__Twist *msg);
    void *on_twist_user;
    void (*on_twist_stamped)(void *user, const geometry_msgs__msg__TwistStamped *msg);
    void *on_twist_stamped_user;
    geometry_msgs__msg__Twist twist_in;
    geometry_msgs__msg__TwistStamped twist_stamped_in;
    char twist_stamped_frame[64];
    uint16_t twist_request_id;
    uint16_t twist_stamped_request_id;
    bool have_twist_request;
    bool have_twist_stamped_request;
} lino_xrce_session_t;

void lino_xrce_session_init(lino_xrce_session_t *s, const char *agent_ip,
                            uint16_t agent_port, uint16_t domain_id, uint32_t key);
/* Install caller-supplied uxrCustomTransport callbacks (Arduino serial /
 * WiFiUDP). framing=true for byte streams (serial), false for datagrams
 * (UDP). transport_args is handed to uxr_init_custom_transport(). */
void lino_xrce_session_init_with_callbacks(lino_xrce_session_t *s, const char *agent_ip,
                            uint16_t agent_port, uint16_t domain_id, uint32_t key,
                            bool framing, open_custom_func open, close_custom_func close,
                            write_custom_func write, read_custom_func read,
                            void *transport_args);
bool lino_xrce_session_ping(lino_xrce_session_t *s, int timeout_ms, uint8_t attempts);
bool lino_xrce_session_connect(lino_xrce_session_t *s);
bool lino_xrce_session_create_publisher(lino_xrce_session_t *s, const char *topic,
                                        const char *dds_type, bool reliable,
                                        uint32_t depth, uxrObjectId *datawriter_out);
bool lino_xrce_session_create_subscriber(lino_xrce_session_t *s, const char *topic,
                                         const char *dds_type, bool reliable,
                                         uint32_t depth, uxrObjectId *datareader_out,
                                         uint16_t *request_id_out);
bool lino_xrce_session_write(lino_xrce_session_t *s, uxrObjectId datawriter,
                             ucdrBuffer *ub, uint32_t len, bool reliable);
bool lino_xrce_session_publish(lino_xrce_session_t *s, uxrObjectId datawriter,
                               bool reliable, bool (*serialize)(ucdrBuffer *, const void *),
                               const void *msg);
/* Defer uxr_flash_output_streams() across several publish/write calls so a
 * control cycle's messages leave in ONE framed transport write instead of
 * one per topic. Nested-safe; the outermost end flashes once. */
void lino_xrce_session_defer_begin(lino_xrce_session_t *s);
void lino_xrce_session_defer_end(lino_xrce_session_t *s);
bool lino_xrce_session_spin(lino_xrce_session_t *s, int timeout_ms);
bool lino_xrce_session_spin_until_data(lino_xrce_session_t *s, int timeout_ms);
bool lino_xrce_session_sync(lino_xrce_session_t *s, int timeout_ms);
int64_t lino_xrce_session_epoch_nanos(lino_xrce_session_t *s);
bool lino_xrce_session_close(lino_xrce_session_t *s);
void lino_xrce_session_set_twist_callback(lino_xrce_session_t *s,
    void (*cb)(void *user, const geometry_msgs__msg__Twist *msg), void *user);
void lino_xrce_session_set_twist_stamped_callback(lino_xrce_session_t *s,
    void (*cb)(void *user, const geometry_msgs__msg__TwistStamped *msg), void *user);

/* DDS type names (exact ROS 2 dds_ names used by the agent / rmw). */
#define LINO_DDS_ODOMETRY "nav_msgs::msg::dds_::Odometry_"
#define LINO_DDS_IMU "sensor_msgs::msg::dds_::Imu_"
#define LINO_DDS_MAGNETIC_FIELD "sensor_msgs::msg::dds_::MagneticField_"
#define LINO_DDS_BATTERY_STATE "sensor_msgs::msg::dds_::BatteryState_"
#define LINO_DDS_BOOL "std_msgs::msg::dds_::Bool_"
#define LINO_DDS_RANGE "sensor_msgs::msg::dds_::Range_"
#define LINO_DDS_FLUID_PRESSURE "sensor_msgs::msg::dds_::FluidPressure_"
#define LINO_DDS_TEMPERATURE "sensor_msgs::msg::dds_::Temperature_"
#define LINO_DDS_RELATIVE_HUMIDITY "sensor_msgs::msg::dds_::RelativeHumidity_"
#define LINO_DDS_UINT8_MULTI_ARRAY "std_msgs::msg::dds_::UInt8MultiArray_"
#define LINO_DDS_UINT32_MULTI_ARRAY "std_msgs::msg::dds_::UInt32MultiArray_"
#define LINO_DDS_TWIST "geometry_msgs::msg::dds_::Twist_"
#define LINO_DDS_TWIST_STAMPED "geometry_msgs::msg::dds_::TwistStamped_"

#ifdef __cplusplus
}
#endif
#endif /* LINO_XRCE_SESSION_H */
