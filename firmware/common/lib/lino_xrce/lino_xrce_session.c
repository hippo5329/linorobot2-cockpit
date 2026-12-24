// lino_xrce_session.c -- see lino_xrce_session.h.
#include "lino_xrce_session.h"
#include "lino_xrce_time.h"
#include <stdio.h>
#include <string.h>
/* POSIX UDP transport only on the host (LINO_HOST) or a plain Unix build.
 * Arduino board builds install serial / WiFiUDP callbacks instead. */
#if defined(LINO_HOST) || !defined(ARDUINO)
#include <sys/socket.h>
#include <sys/types.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <errno.h>
#include <time.h>
#define LINO_XRCE_HAVE_POSIX_UDP 1
#endif
#define LINO_XRCE_DEBUG 0
#if LINO_XRCE_DEBUG
#include <stdio.h>
#define LDBG(...) fprintf(stderr, "[lino_xrce] " __VA_ARGS__)
#else
#define LDBG(...)
#endif

#ifdef LINO_XRCE_HAVE_POSIX_UDP
static int64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}
#endif

/* Running-average clock-offset filter so uxr_epoch_nanos() stays
 * monotonic/smooth over serial/Wi-Fi jitter. The offset itself comes
 * from lino_xrce_compute_time_offset() -- see lino_xrce_time.h for why
 * the eProsima TimeSyncWithCb example's formula is half the RTT, not
 * the clock offset. The first sample always sets the estimate; later
 * samples are folded in only within the guard, and only accepted
 * samples advance the count, so the running average's denominator
 * matches the number of samples actually folded in. */
static void on_time(uxrSession *session, int64_t current_timestamp,
                    int64_t transmit_timestamp, int64_t received_timestamp,
                    int64_t originate_timestamp, void *args)
{
    lino_xrce_session_t *s = (lino_xrce_session_t *)args;
    int64_t offset = lino_xrce_compute_time_offset(current_timestamp,
                                                   transmit_timestamp,
                                                   received_timestamp,
                                                   originate_timestamp);
    if (s->time_samples == 0) {
        session->time_offset = offset;
        s->time_samples++;
    } else if (offset > session->time_offset - LINO_XRCE_TIME_OFFSET_GUARD_NS &&
               offset < session->time_offset + LINO_XRCE_TIME_OFFSET_GUARD_NS) {
        session->time_offset = (session->time_offset * (int64_t)s->time_samples + offset)
                                / (int64_t)(s->time_samples + 1);
        s->time_samples++;
    }
    /* Outlier samples are dropped without touching time_samples. */
}

/* ---- POSIX UDP custom transport (host / Sim MCU) ---- */
#ifdef LINO_XRCE_HAVE_POSIX_UDP
static bool transport_open(uxrCustomTransport *t)
{
    lino_xrce_session_t *s = (lino_xrce_session_t *)t->args;
    if (s->sock >= 0) return true;
    s->sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (s->sock < 0) return false;
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(0);
    if (bind(s->sock, (struct sockaddr *)&addr, sizeof(addr)) != 0) {
        close(s->sock); s->sock = -1; return false;
    }
    return true;
}
static bool transport_close(uxrCustomTransport *t)
{
    lino_xrce_session_t *s = (lino_xrce_session_t *)t->args;
    if (s->sock >= 0) { close(s->sock); s->sock = -1; }
    return true;
}
static size_t transport_write(uxrCustomTransport *t, const uint8_t *buf, size_t len, uint8_t *err)
{
    lino_xrce_session_t *s = (lino_xrce_session_t *)t->args;
    (void)err;
    if (s->sock < 0 && !transport_open(t)) return 0;
    struct sockaddr_in addr;
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_port = htons(s->agent_port);
    if (inet_pton(AF_INET, s->agent_ip, &addr.sin_addr) != 1) return 0;
    ssize_t n = sendto(s->sock, buf, len, 0, (struct sockaddr *)&addr, sizeof(addr));
    return (n < 0) ? 0 : (size_t)n;
}
static size_t transport_read(uxrCustomTransport *t, uint8_t *buf, size_t len, int timeout, uint8_t *err)
{
    lino_xrce_session_t *s = (lino_xrce_session_t *)t->args;
    (void)err;
    if (s->sock < 0 && !transport_open(t)) return 0;
    if (timeout <= 0) {
        /* Non-blocking drain: SO_RCVTIMEO of 0 disables the timeout on
         * Linux (recv blocks forever), so a zero-timeout poll must use
         * MSG_DONTWAIT instead of the socket option. */
        ssize_t n = recv(s->sock, buf, len, MSG_DONTWAIT);
        return (n < 0) ? 0 : (size_t)n;
    }
    struct timeval tv;
    tv.tv_sec = timeout / 1000;
    tv.tv_usec = (timeout % 1000) * 1000;
    if (setsockopt(s->sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv)) != 0) return 0;
    ssize_t n = recv(s->sock, buf, len, 0);
    return (n < 0) ? 0 : (size_t)n;
}
#endif /* LINO_XRCE_HAVE_POSIX_UDP */

static void on_topic(uxrSession *session, uxrObjectId object_id,
                     uint16_t request_id, uxrStreamId stream_id,
                     ucdrBuffer *ub, uint16_t length, void *args)
{
    (void)session; (void)object_id; (void)stream_id; (void)length;
    lino_xrce_session_t *s = (lino_xrce_session_t *)args;
    if (s->have_twist_stamped_request && request_id == s->twist_stamped_request_id) {
        s->twist_stamped_in.header.frame_id.data = (uint8_t *)s->twist_stamped_frame;
        s->twist_stamped_in.header.frame_id.capacity = sizeof(s->twist_stamped_frame);
        if (lino_xrce_deserialize_TwistStamped(ub, &s->twist_stamped_in) && s->on_twist_stamped)
            s->on_twist_stamped(s->on_twist_stamped_user, &s->twist_stamped_in);
    } else if (s->have_twist_request && request_id == s->twist_request_id) {
        if (lino_xrce_deserialize_Twist(ub, &s->twist_in) && s->on_twist)
            s->on_twist(s->on_twist_user, &s->twist_in);
    }
}

static void session_common_init(lino_xrce_session_t *s, const char *agent_ip,
                                uint16_t agent_port, uint16_t domain_id, uint32_t key)
{
    memset(s, 0, sizeof(*s));
    snprintf(s->agent_ip, sizeof(s->agent_ip), "%s", agent_ip ? agent_ip : "127.0.0.1");
    s->agent_port = agent_port ? agent_port : 8888;
    s->domain_id = domain_id;
    s->key = key;
    s->sock = -1;
    s->next_id = 1;
    s->participant = uxr_object_id(0x01, UXR_PARTICIPANT_ID);
    uxr_init_session(&s->session, &s->transport.comm, s->key);
    uxr_set_topic_callback(&s->session, on_topic, s);
    uxr_set_time_callback(&s->session, on_time, s);
}

void lino_xrce_session_init(lino_xrce_session_t *s, const char *agent_ip,
                            uint16_t agent_port, uint16_t domain_id, uint32_t key)
{
    session_common_init(s, agent_ip, agent_port, domain_id, key);
#ifdef LINO_XRCE_HAVE_POSIX_UDP
    s->transport_is_posix = true;
    s->transport_args = s;
    uxr_set_custom_transport_callbacks(&s->transport, false,
        transport_open, transport_close, transport_write, transport_read);
#else
    /* No POSIX transport on a board: callers must use
     * lino_xrce_session_init_with_callbacks() (see lino_xrce_transport.h). */
    s->transport_is_posix = false;
    s->transport_args = NULL;
#endif
}

void lino_xrce_session_init_with_callbacks(lino_xrce_session_t *s, const char *agent_ip,
                            uint16_t agent_port, uint16_t domain_id, uint32_t key,
                            bool framing, open_custom_func open, close_custom_func close,
                            write_custom_func write, read_custom_func read,
                            void *transport_args)
{
    session_common_init(s, agent_ip, agent_port, domain_id, key);
    s->transport_is_posix = false;
    s->transport_args = transport_args;
    uxr_set_custom_transport_callbacks(&s->transport, framing, open, close, write, read);
}

bool lino_xrce_session_ping(lino_xrce_session_t *s, int timeout_ms, uint8_t attempts)
{
    if (!uxr_init_custom_transport(&s->transport, s->transport_args)) return false;
    bool ok = uxr_ping_agent_attempts(&s->transport.comm, timeout_ms, attempts);
    return ok;
}

static bool wait_status(lino_xrce_session_t *s, const uint16_t *reqs, size_t n, int timeout_ms)
{
    uint8_t status[LINO_XRCE_MAX_ENTITIES];
    if (n > LINO_XRCE_MAX_ENTITIES) return false;
    bool ok = uxr_run_session_until_all_status(&s->session, timeout_ms, reqs, status, n);
    LDBG("wait_status ok=%d reqs:", ok);
    for (size_t i = 0; i < n; i++) LDBG(" %u->%u", reqs[i], status[i]);
    LDBG("\n");
    if (!ok) return false;
    for (size_t i = 0; i < n; i++)
        if (status[i] != UXR_STATUS_OK && status[i] != UXR_STATUS_OK_MATCHED) return false;
    return true;
}

bool lino_xrce_session_connect(lino_xrce_session_t *s)
{
    if (!uxr_init_custom_transport(&s->transport, s->transport_args)) return false;
    if (!uxr_ping_agent_attempts(&s->transport.comm, 100, 3)) return false;
    if (!uxr_create_session(&s->session)) return false;
    s->out_be = uxr_create_output_best_effort_stream(&s->session, s->out_be_buf, sizeof(s->out_be_buf));
    s->out_rel = uxr_create_output_reliable_stream(&s->session, s->out_rel_buf, sizeof(s->out_rel_buf), 4);
    s->in_be = uxr_create_input_best_effort_stream(&s->session);
    s->in_rel = uxr_create_input_reliable_stream(&s->session, s->in_rel_buf, sizeof(s->in_rel_buf), 4);
    if (s->out_be.raw == 0 || s->out_rel.raw == 0 || s->in_be.raw == 0 || s->in_rel.raw == 0) return false;
    /* Empty XML: the agent uses its default participant QoS (domain_id is
     * passed separately). A <name> element is not a FastDDS participant
     * profile and is rejected by the agent's XML parser. */
    uint16_t req = uxr_buffer_create_participant_bin(&s->session, s->out_rel,
        s->participant, s->domain_id, "linorobot_base_node", UXR_REPLACE);
    if (!wait_status(s, &req, 1, 2000)) { LDBG("participant create failed\n"); return false; }
    s->connected = true;
    return true;
}

static uxrQoS_t make_qos(bool reliable, uint32_t depth)
{
    uxrQoS_t q;
    q.durability = UXR_DURABILITY_VOLATILE;
    q.reliability = reliable ? UXR_RELIABILITY_RELIABLE : UXR_RELIABILITY_BEST_EFFORT;
    q.history = UXR_HISTORY_KEEP_LAST;
    q.depth = (uint16_t)depth;
    return q;
}

bool lino_xrce_session_create_publisher(lino_xrce_session_t *s, const char *topic,
                                        const char *dds_type, bool reliable,
                                        uint32_t depth, uxrObjectId *datawriter_out)
{
    uint16_t id = s->next_id++;
    uxrObjectId topic_id = uxr_object_id(id, UXR_TOPIC_ID);
    uxrObjectId pub_id = uxr_object_id(id, UXR_PUBLISHER_ID);
    uxrObjectId dw_id = uxr_object_id(id, UXR_DATAWRITER_ID);
    char dds_topic[128];
    snprintf(dds_topic, sizeof(dds_topic), "rt/%s", topic);
    uint16_t reqs[4];
    reqs[0] = uxr_buffer_create_topic_bin(&s->session, s->out_rel, topic_id, s->participant, dds_topic, dds_type, UXR_REPLACE);
    reqs[1] = uxr_buffer_create_publisher_bin(&s->session, s->out_rel, pub_id, s->participant, UXR_REPLACE);
    reqs[2] = uxr_buffer_create_datawriter_bin(&s->session, s->out_rel, dw_id, pub_id, topic_id, make_qos(reliable, depth), UXR_REPLACE);
    if (!wait_status(s, reqs, 3, 2000)) { LDBG("publisher %s create failed\n", topic); return false; }
    if (datawriter_out) *datawriter_out = dw_id;
    return true;
}

bool lino_xrce_session_create_subscriber(lino_xrce_session_t *s, const char *topic,
                                         const char *dds_type, bool reliable,
                                         uint32_t depth, uxrObjectId *datareader_out,
                                         uint16_t *request_id_out)
{
    uint16_t id = s->next_id++;
    uxrObjectId topic_id = uxr_object_id(id, UXR_TOPIC_ID);
    uxrObjectId sub_id = uxr_object_id(id, UXR_SUBSCRIBER_ID);
    uxrObjectId dr_id = uxr_object_id(id, UXR_DATAREADER_ID);
    char dds_topic[128];
    snprintf(dds_topic, sizeof(dds_topic), "rt/%s", topic);
    uint16_t reqs[3];
    reqs[0] = uxr_buffer_create_topic_bin(&s->session, s->out_rel, topic_id, s->participant, dds_topic, dds_type, UXR_REPLACE);
    reqs[1] = uxr_buffer_create_subscriber_bin(&s->session, s->out_rel, sub_id, s->participant, UXR_REPLACE);
    reqs[2] = uxr_buffer_create_datareader_bin(&s->session, s->out_rel, dr_id, sub_id, topic_id, make_qos(reliable, depth), UXR_REPLACE);
    if (!wait_status(s, reqs, 3, 2000)) { LDBG("subscriber %s create failed\n", topic); return false; }
    uxrStreamId in_stream = reliable ? s->in_rel : s->in_be;
    /* NULL delivery control defaults to max_samples=1 at the agent, so
     * /cmd_vel would be delivered once then stop forever. Request
     * unlimited samples for continuous delivery. */
    uxrDeliveryControl delivery_control = {0};
    delivery_control.max_samples = UXR_MAX_SAMPLES_UNLIMITED;
    uint16_t req = uxr_buffer_request_data(&s->session, s->out_rel, dr_id, in_stream, &delivery_control);
    /* READ_DATA is not status-tracked (examples flash and run); the
     * request_id is the key on_topic dispatches on. */
    uxr_flash_output_streams(&s->session);
    if (datareader_out) *datareader_out = dr_id;
    if (request_id_out) *request_id_out = req;
    if (strcmp(dds_type, LINO_DDS_TWIST) == 0) { s->twist_request_id = req; s->have_twist_request = true; }
    if (strcmp(dds_type, LINO_DDS_TWIST_STAMPED) == 0) { s->twist_stamped_request_id = req; s->have_twist_stamped_request = true; }
    return true;
}

void lino_xrce_session_defer_begin(lino_xrce_session_t *s)
{ if (s) s->defer_depth++; }
void lino_xrce_session_defer_end(lino_xrce_session_t *s)
{
    if (!s || s->defer_depth <= 0) return;
    if (--s->defer_depth == 0) uxr_flash_output_streams(&s->session);
}

bool lino_xrce_session_write(lino_xrce_session_t *s, uxrObjectId datawriter,
                             ucdrBuffer *ub, uint32_t len, bool reliable)
{
    uxrStreamId stream = reliable ? s->out_rel : s->out_be;
    uxr_prepare_output_stream(&s->session, stream, datawriter, ub, len);
    if (s->defer_depth == 0) uxr_flash_output_streams(&s->session);
    return true;
}

bool lino_xrce_session_publish(lino_xrce_session_t *s, uxrObjectId datawriter,
                               bool reliable, bool (*serialize)(ucdrBuffer *, const void *),
                               const void *msg)
{
    /* Serialize ONCE into scratch, then copy the bytes into the stream
     * buffer prepared by uxr_prepare_output_stream(). The old code
     * serialized every message twice (measure pass + stream pass); on
     * the RP2040 (no hardware FPU) that doubled the CDR cost of every
     * Odometry/Imu/MagneticField/BatteryState/Range/Env publish.
     *
     * The copy is byte-identical to serializing straight into the
     * prepared buffer: both buffers start at origin 0 / offset 0 with
     * last_data_size 0 -- scratch via ucdr_init_buffer(), and the
     * prepared buffer via the ucdr_init_buffer() inside
     * uxr_prepare_output_stream() (after the WRITE_DATA header) -- so
     * every alignment decision (ucdr_buffer_alignment, relative to
     * ub->offset) is made from the same starting state. And
     * ucdr_serialize_array_uint8_t() is a plain memcpy with no
     * alignment (1-byte elements), so it cannot re-pad or re-order
     * the already-aligned scratch bytes. */
    static uint8_t scratch[8192];
    ucdrBuffer measure;
    ucdr_init_buffer(&measure, scratch, sizeof(scratch));
    if (!serialize(&measure, msg) || ucdr_buffer_has_error(&measure)) return false;
    uint32_t len = (uint32_t)ucdr_buffer_length(&measure);
    uxrStreamId stream = reliable ? s->out_rel : s->out_be;
    ucdrBuffer ub;
    uxr_prepare_output_stream(&s->session, stream, datawriter, &ub, len);
    if (ucdr_buffer_has_error(&ub)) return false;
    if (!ucdr_serialize_array_uint8_t(&ub, scratch, len) || ucdr_buffer_has_error(&ub)) return false;
    if (s->defer_depth == 0) uxr_flash_output_streams(&s->session);
    return true;
}

bool lino_xrce_session_spin(lino_xrce_session_t *s, int timeout_ms)
{ return uxr_run_session_timeout(&s->session, timeout_ms); }
/* Like spin(), but returns as soon as a topic/request/reply is
 * delivered (uxr_run_session_until_data), instead of always consuming
 * the whole timeout: uxr_run_session_timeout() re-listens until its
 * timeout expires even after a message arrives. Callers that spin
 * from a control loop must use this, capped at the next timer
 * deadline, or every loop iteration stalls for the full timeout. */
bool lino_xrce_session_spin_until_data(lino_xrce_session_t *s, int timeout_ms)
{ return uxr_run_session_until_data(&s->session, timeout_ms); }
bool lino_xrce_session_sync(lino_xrce_session_t *s, int timeout_ms)
{ return uxr_sync_session(&s->session, timeout_ms); }
int64_t lino_xrce_session_epoch_nanos(lino_xrce_session_t *s)
{ return uxr_epoch_nanos(&s->session); }
bool lino_xrce_session_close(lino_xrce_session_t *s)
{
    bool ok = uxr_delete_session(&s->session);
    uxr_close_custom_transport(&s->transport);
    s->connected = false;
    return ok;
}
void lino_xrce_session_set_twist_callback(lino_xrce_session_t *s,
    void (*cb)(void *user, const geometry_msgs__msg__Twist *msg), void *user)
{ s->on_twist = cb; s->on_twist_user = user; }
void lino_xrce_session_set_twist_stamped_callback(lino_xrce_session_t *s,
    void (*cb)(void *user, const geometry_msgs__msg__TwistStamped *msg), void *user)
{ s->on_twist_stamped = cb; s->on_twist_stamped_user = user; }
