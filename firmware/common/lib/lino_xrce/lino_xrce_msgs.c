// lino_xrce_msgs.c -- Micro-CDR serialization for lino_xrce_msgs.h.
// Pure C99; depends only on Micro-CDR. See the header for CDR rules.
#include "lino_xrce_msgs.h"
#include <string.h>

static bool ser_double_array(ucdrBuffer *ub, const double *a, size_t n)
{ return ucdr_serialize_array_double(ub, a, n); }
static bool de_double_array(ucdrBuffer *ub, double *a, size_t n)
{ return ucdr_deserialize_array_double(ub, a, n); }

bool lino_xrce_serialize_string_field(ucdrBuffer *ub, const lino_string_t *s)
{
    uint32_t len = (s && s->data) ? (uint32_t)s->size + 1u : 1u;
    if (!ucdr_serialize_uint32_t(ub, len)) return false;
    if (s && s->data && s->size > 0) {
        if (!ucdr_serialize_array_uint8_t(ub, (const uint8_t *)s->data, s->size)) return false;
    }
    return ucdr_serialize_uint8_t(ub, 0);
}
bool lino_xrce_deserialize_string_field(ucdrBuffer *ub, lino_string_t *s)
{
    uint32_t len = 0;
    if (!ucdr_deserialize_uint32_t(ub, &len)) return false;
    if (len == 0) return false; /* CDR strings always carry the NUL */
    if (!s->data || s->capacity < (size_t)len) return false;
    if (len > 1 && !ucdr_deserialize_array_uint8_t(ub, (uint8_t *)s->data, len - 1)) return false;
    uint8_t nul = 1;
    if (!ucdr_deserialize_uint8_t(ub, &nul) || nul != 0) return false;
    s->size = (size_t)len - 1;
    return true;
}
bool lino_xrce_serialize_uint8_sequence(ucdrBuffer *ub, const lino_uint8_array_t *a)
{
    uint32_t len = (a && a->data) ? (uint32_t)a->size : 0u;
    if (!ucdr_serialize_uint32_t(ub, len)) return false;
    if (len && !ucdr_serialize_array_uint8_t(ub, a->data, len)) return false;
    return true;
}
bool lino_xrce_deserialize_uint8_sequence(ucdrBuffer *ub, lino_uint8_array_t *a)
{
    uint32_t len = 0;
    if (!ucdr_deserialize_uint32_t(ub, &len)) return false;
    if (!a->data || a->capacity < (size_t)len) return false;
    if (len && !ucdr_deserialize_array_uint8_t(ub, a->data, len)) return false;
    a->size = (size_t)len;
    return true;
}
bool lino_xrce_serialize_uint32_sequence(ucdrBuffer *ub, const lino_uint32_array_t *a)
{
    uint32_t len = (a && a->data) ? (uint32_t)a->size : 0u;
    if (!ucdr_serialize_uint32_t(ub, len)) return false;
    if (len && !ucdr_serialize_array_uint32_t(ub, a->data, len)) return false;
    return true;
}
bool lino_xrce_deserialize_uint32_sequence(ucdrBuffer *ub, lino_uint32_array_t *a)
{
    uint32_t len = 0;
    if (!ucdr_deserialize_uint32_t(ub, &len)) return false;
    if (!a->data || a->capacity < (size_t)len) return false;
    if (len && !ucdr_deserialize_array_uint32_t(ub, a->data, len)) return false;
    a->size = (size_t)len;
    return true;
}

bool lino_xrce_serialize_Time(ucdrBuffer *ub, const builtin_interfaces__msg__Time *m)
{ return ucdr_serialize_int32_t(ub, m->sec) && ucdr_serialize_uint32_t(ub, m->nanosec); }
bool lino_xrce_deserialize_Time(ucdrBuffer *ub, builtin_interfaces__msg__Time *m)
{ return ucdr_deserialize_int32_t(ub, &m->sec) && ucdr_deserialize_uint32_t(ub, &m->nanosec); }

bool lino_xrce_serialize_Header(ucdrBuffer *ub, const std_msgs__msg__Header *m)
{ return lino_xrce_serialize_Time(ub, &m->stamp) && lino_xrce_serialize_string_field(ub, &m->frame_id); }
bool lino_xrce_deserialize_Header(ucdrBuffer *ub, std_msgs__msg__Header *m)
{ return lino_xrce_deserialize_Time(ub, &m->stamp) && lino_xrce_deserialize_string_field(ub, &m->frame_id); }

bool lino_xrce_serialize_Vector3(ucdrBuffer *ub, const geometry_msgs__msg__Vector3 *m)
{ return ucdr_serialize_double(ub, m->x) && ucdr_serialize_double(ub, m->y) && ucdr_serialize_double(ub, m->z); }
bool lino_xrce_deserialize_Vector3(ucdrBuffer *ub, geometry_msgs__msg__Vector3 *m)
{ return ucdr_deserialize_double(ub, &m->x) && ucdr_deserialize_double(ub, &m->y) && ucdr_deserialize_double(ub, &m->z); }

bool lino_xrce_serialize_Quaternion(ucdrBuffer *ub, const geometry_msgs__msg__Quaternion *m)
{ return ucdr_serialize_double(ub, m->x) && ucdr_serialize_double(ub, m->y) && ucdr_serialize_double(ub, m->z) && ucdr_serialize_double(ub, m->w); }
bool lino_xrce_deserialize_Quaternion(ucdrBuffer *ub, geometry_msgs__msg__Quaternion *m)
{ return ucdr_deserialize_double(ub, &m->x) && ucdr_deserialize_double(ub, &m->y) && ucdr_deserialize_double(ub, &m->z) && ucdr_deserialize_double(ub, &m->w); }

bool lino_xrce_serialize_Pose(ucdrBuffer *ub, const geometry_msgs__msg__Pose *m)
{ return ucdr_serialize_double(ub, m->position.x) && ucdr_serialize_double(ub, m->position.y)
    && ucdr_serialize_double(ub, m->position.z) && lino_xrce_serialize_Quaternion(ub, &m->orientation); }
bool lino_xrce_deserialize_Pose(ucdrBuffer *ub, geometry_msgs__msg__Pose *m)
{ return ucdr_deserialize_double(ub, &m->position.x) && ucdr_deserialize_double(ub, &m->position.y)
    && ucdr_deserialize_double(ub, &m->position.z) && lino_xrce_deserialize_Quaternion(ub, &m->orientation); }

bool lino_xrce_serialize_Twist(ucdrBuffer *ub, const geometry_msgs__msg__Twist *m)
{ return lino_xrce_serialize_Vector3(ub, &m->linear) && lino_xrce_serialize_Vector3(ub, &m->angular); }
bool lino_xrce_deserialize_Twist(ucdrBuffer *ub, geometry_msgs__msg__Twist *m)
{ return lino_xrce_deserialize_Vector3(ub, &m->linear) && lino_xrce_deserialize_Vector3(ub, &m->angular); }

bool lino_xrce_serialize_TwistStamped(ucdrBuffer *ub, const geometry_msgs__msg__TwistStamped *m)
{ return lino_xrce_serialize_Header(ub, &m->header) && lino_xrce_serialize_Twist(ub, &m->twist); }
bool lino_xrce_deserialize_TwistStamped(ucdrBuffer *ub, geometry_msgs__msg__TwistStamped *m)
{ return lino_xrce_deserialize_Header(ub, &m->header) && lino_xrce_deserialize_Twist(ub, &m->twist); }

bool lino_xrce_serialize_Transform(ucdrBuffer *ub, const geometry_msgs__msg__Transform *m)
{ return lino_xrce_serialize_Vector3(ub, &m->translation) && lino_xrce_serialize_Quaternion(ub, &m->rotation); }
bool lino_xrce_deserialize_Transform(ucdrBuffer *ub, geometry_msgs__msg__Transform *m)
{ return lino_xrce_deserialize_Vector3(ub, &m->translation) && lino_xrce_deserialize_Quaternion(ub, &m->rotation); }

bool lino_xrce_serialize_TransformStamped(ucdrBuffer *ub, const geometry_msgs__msg__TransformStamped *m)
{ return lino_xrce_serialize_Header(ub, &m->header) && lino_xrce_serialize_string_field(ub, &m->child_frame_id) && lino_xrce_serialize_Transform(ub, &m->transform); }
bool lino_xrce_deserialize_TransformStamped(ucdrBuffer *ub, geometry_msgs__msg__TransformStamped *m)
{ return lino_xrce_deserialize_Header(ub, &m->header) && lino_xrce_deserialize_string_field(ub, &m->child_frame_id) && lino_xrce_deserialize_Transform(ub, &m->transform); }

bool lino_xrce_serialize_Odometry(ucdrBuffer *ub, const nav_msgs__msg__Odometry *m)
{
    return lino_xrce_serialize_Header(ub, &m->header)
        && lino_xrce_serialize_string_field(ub, &m->child_frame_id)
        && lino_xrce_serialize_Pose(ub, &m->pose.pose)
        && ser_double_array(ub, m->pose.covariance, 36)
        && lino_xrce_serialize_Twist(ub, &m->twist.twist)
        && ser_double_array(ub, m->twist.covariance, 36);
}
bool lino_xrce_deserialize_Odometry(ucdrBuffer *ub, nav_msgs__msg__Odometry *m)
{
    return lino_xrce_deserialize_Header(ub, &m->header)
        && lino_xrce_deserialize_string_field(ub, &m->child_frame_id)
        && lino_xrce_deserialize_Pose(ub, &m->pose.pose)
        && de_double_array(ub, m->pose.covariance, 36)
        && lino_xrce_deserialize_Twist(ub, &m->twist.twist)
        && de_double_array(ub, m->twist.covariance, 36);
}

bool lino_xrce_serialize_Imu(ucdrBuffer *ub, const sensor_msgs__msg__Imu *m)
{
    return lino_xrce_serialize_Header(ub, &m->header)
        && lino_xrce_serialize_Quaternion(ub, &m->orientation)
        && ser_double_array(ub, m->orientation_covariance, 9)
        && lino_xrce_serialize_Vector3(ub, &m->angular_velocity)
        && ser_double_array(ub, m->angular_velocity_covariance, 9)
        && lino_xrce_serialize_Vector3(ub, &m->linear_acceleration)
        && ser_double_array(ub, m->linear_acceleration_covariance, 9);
}
bool lino_xrce_deserialize_Imu(ucdrBuffer *ub, sensor_msgs__msg__Imu *m)
{
    return lino_xrce_deserialize_Header(ub, &m->header)
        && lino_xrce_deserialize_Quaternion(ub, &m->orientation)
        && de_double_array(ub, m->orientation_covariance, 9)
        && lino_xrce_deserialize_Vector3(ub, &m->angular_velocity)
        && de_double_array(ub, m->angular_velocity_covariance, 9)
        && lino_xrce_deserialize_Vector3(ub, &m->linear_acceleration)
        && de_double_array(ub, m->linear_acceleration_covariance, 9);
}

bool lino_xrce_serialize_MagneticField(ucdrBuffer *ub, const sensor_msgs__msg__MagneticField *m)
{ return lino_xrce_serialize_Header(ub, &m->header) && lino_xrce_serialize_Vector3(ub, &m->magnetic_field) && ser_double_array(ub, m->magnetic_field_covariance, 9); }
bool lino_xrce_deserialize_MagneticField(ucdrBuffer *ub, sensor_msgs__msg__MagneticField *m)
{ return lino_xrce_deserialize_Header(ub, &m->header) && lino_xrce_deserialize_Vector3(ub, &m->magnetic_field) && de_double_array(ub, m->magnetic_field_covariance, 9); }

bool lino_xrce_serialize_float_sequence(ucdrBuffer *ub, const lino_float_array_t *a)
{
    uint32_t len = (a && a->data) ? (uint32_t)a->size : 0u;
    if (!ucdr_serialize_uint32_t(ub, len)) return false;
    if (len && !ucdr_serialize_array_float(ub, a->data, len)) return false;
    return true;
}
bool lino_xrce_deserialize_float_sequence(ucdrBuffer *ub, lino_float_array_t *a)
{
    uint32_t len = 0;
    if (!ucdr_deserialize_uint32_t(ub, &len)) return false;
    if (!a->data || a->capacity < (size_t)len) return false;
    if (len && !ucdr_deserialize_array_float(ub, a->data, len)) return false;
    a->size = (size_t)len;
    return true;
}
bool lino_xrce_serialize_BatteryState(ucdrBuffer *ub, const sensor_msgs__msg__BatteryState *m)
{
    return lino_xrce_serialize_Header(ub, &m->header)
        && ucdr_serialize_float(ub, m->voltage) && ucdr_serialize_float(ub, m->temperature)
        && ucdr_serialize_float(ub, m->current)
        && ucdr_serialize_float(ub, m->charge) && ucdr_serialize_float(ub, m->capacity)
        && ucdr_serialize_float(ub, m->design_capacity) && ucdr_serialize_float(ub, m->percentage)
        && ucdr_serialize_uint8_t(ub, m->power_supply_status) && ucdr_serialize_uint8_t(ub, m->power_supply_health)
        && ucdr_serialize_uint8_t(ub, m->power_supply_technology)
        && ucdr_serialize_bool(ub, m->present)
        && lino_xrce_serialize_float_sequence(ub, &m->cell_voltage)
        && lino_xrce_serialize_float_sequence(ub, &m->cell_temperature)
        && lino_xrce_serialize_string_field(ub, &m->location)
        && lino_xrce_serialize_string_field(ub, &m->serial_number);
}
bool lino_xrce_deserialize_BatteryState(ucdrBuffer *ub, sensor_msgs__msg__BatteryState *m)
{
    if (!lino_xrce_deserialize_Header(ub, &m->header)
        || !ucdr_deserialize_float(ub, &m->voltage) || !ucdr_deserialize_float(ub, &m->temperature)
        || !ucdr_deserialize_float(ub, &m->current)
        || !ucdr_deserialize_float(ub, &m->charge) || !ucdr_deserialize_float(ub, &m->capacity)
        || !ucdr_deserialize_float(ub, &m->design_capacity) || !ucdr_deserialize_float(ub, &m->percentage)
        || !ucdr_deserialize_uint8_t(ub, &m->power_supply_status) || !ucdr_deserialize_uint8_t(ub, &m->power_supply_health)
        || !ucdr_deserialize_uint8_t(ub, &m->power_supply_technology)
        || !ucdr_deserialize_bool(ub, &m->present)) return false;
    return lino_xrce_deserialize_float_sequence(ub, &m->cell_voltage)
        && lino_xrce_deserialize_float_sequence(ub, &m->cell_temperature)
        && lino_xrce_deserialize_string_field(ub, &m->location)
        && lino_xrce_deserialize_string_field(ub, &m->serial_number);
}

/* Bool is 1 byte on the wire (Micro-CDR). Jazzy/Lyrical rclpy writes a
 * 4-byte form (01000000) for this single-field message; Rolling writes 1
 * byte. Deserializers accept both (verified), so 1 byte is wire-safe on
 * every agent; the parity test normalizes the 4-byte form. */
bool lino_xrce_serialize_Bool(ucdrBuffer *ub, const std_msgs__msg__Bool *m)
{ return ucdr_serialize_bool(ub, m->data); }
bool lino_xrce_deserialize_Bool(ucdrBuffer *ub, std_msgs__msg__Bool *m)
{ return ucdr_deserialize_bool(ub, &m->data); }

bool lino_xrce_serialize_Range(ucdrBuffer *ub, const sensor_msgs__msg__Range *m)
{
    return lino_xrce_serialize_Header(ub, &m->header)
        && ucdr_serialize_uint8_t(ub, m->radiation_type)
        && ucdr_serialize_float(ub, m->field_of_view) && ucdr_serialize_float(ub, m->min_range)
        && ucdr_serialize_float(ub, m->max_range) && ucdr_serialize_float(ub, m->range)
        && ucdr_serialize_float(ub, m->variance);
}
bool lino_xrce_deserialize_Range(ucdrBuffer *ub, sensor_msgs__msg__Range *m)
{
    return lino_xrce_deserialize_Header(ub, &m->header)
        && ucdr_deserialize_uint8_t(ub, &m->radiation_type)
        && ucdr_deserialize_float(ub, &m->field_of_view) && ucdr_deserialize_float(ub, &m->min_range)
        && ucdr_deserialize_float(ub, &m->max_range) && ucdr_deserialize_float(ub, &m->range)
        && ucdr_deserialize_float(ub, &m->variance);
}

bool lino_xrce_serialize_FluidPressure(ucdrBuffer *ub, const sensor_msgs__msg__FluidPressure *m)
{ return lino_xrce_serialize_Header(ub, &m->header) && ucdr_serialize_double(ub, m->fluid_pressure) && ucdr_serialize_double(ub, m->variance); }
bool lino_xrce_deserialize_FluidPressure(ucdrBuffer *ub, sensor_msgs__msg__FluidPressure *m)
{ return lino_xrce_deserialize_Header(ub, &m->header) && ucdr_deserialize_double(ub, &m->fluid_pressure) && ucdr_deserialize_double(ub, &m->variance); }
bool lino_xrce_serialize_Temperature(ucdrBuffer *ub, const sensor_msgs__msg__Temperature *m)
{ return lino_xrce_serialize_Header(ub, &m->header) && ucdr_serialize_double(ub, m->temperature) && ucdr_serialize_double(ub, m->variance); }
bool lino_xrce_deserialize_Temperature(ucdrBuffer *ub, sensor_msgs__msg__Temperature *m)
{ return lino_xrce_deserialize_Header(ub, &m->header) && ucdr_deserialize_double(ub, &m->temperature) && ucdr_deserialize_double(ub, &m->variance); }
bool lino_xrce_serialize_RelativeHumidity(ucdrBuffer *ub, const sensor_msgs__msg__RelativeHumidity *m)
{ return lino_xrce_serialize_Header(ub, &m->header) && ucdr_serialize_double(ub, m->relative_humidity) && ucdr_serialize_double(ub, m->variance); }
bool lino_xrce_deserialize_RelativeHumidity(ucdrBuffer *ub, sensor_msgs__msg__RelativeHumidity *m)
{ return lino_xrce_deserialize_Header(ub, &m->header) && ucdr_deserialize_double(ub, &m->relative_humidity) && ucdr_deserialize_double(ub, &m->variance); }

static bool ser_layout(ucdrBuffer *ub, const std_msgs__msg__MultiArrayLayout *l)
{
    uint32_t n = (l->dim.data) ? (uint32_t)l->dim.size : 0u;
    if (!ucdr_serialize_uint32_t(ub, n)) return false;
    for (uint32_t i = 0; i < n; i++) {
        if (!lino_xrce_serialize_string_field(ub, &l->dim.data[i].label)) return false;
        if (!ucdr_serialize_uint32_t(ub, l->dim.data[i].size)) return false;
        if (!ucdr_serialize_uint32_t(ub, l->dim.data[i].stride)) return false;
    }
    return ucdr_serialize_uint32_t(ub, l->data_offset);
}
static bool de_layout(ucdrBuffer *ub, std_msgs__msg__MultiArrayLayout *l)
{
    uint32_t n = 0;
    if (!ucdr_deserialize_uint32_t(ub, &n)) return false;
    if (!l->dim.data || l->dim.capacity < (size_t)n) return false;
    for (uint32_t i = 0; i < n; i++) {
        if (!lino_xrce_deserialize_string_field(ub, &l->dim.data[i].label)) return false;
        if (!ucdr_deserialize_uint32_t(ub, &l->dim.data[i].size)) return false;
        if (!ucdr_deserialize_uint32_t(ub, &l->dim.data[i].stride)) return false;
    }
    l->dim.size = (size_t)n;
    return ucdr_deserialize_uint32_t(ub, &l->data_offset);
}
bool lino_xrce_serialize_UInt8MultiArray(ucdrBuffer *ub, const std_msgs__msg__UInt8MultiArray *m)
{ return ser_layout(ub, &m->layout) && lino_xrce_serialize_uint8_sequence(ub, &m->data); }
bool lino_xrce_deserialize_UInt8MultiArray(ucdrBuffer *ub, std_msgs__msg__UInt8MultiArray *m)
{ return de_layout(ub, &m->layout) && lino_xrce_deserialize_uint8_sequence(ub, &m->data); }
bool lino_xrce_serialize_UInt32MultiArray(ucdrBuffer *ub, const std_msgs__msg__UInt32MultiArray *m)
{ return ser_layout(ub, &m->layout) && lino_xrce_serialize_uint32_sequence(ub, &m->data); }
bool lino_xrce_deserialize_UInt32MultiArray(ucdrBuffer *ub, std_msgs__msg__UInt32MultiArray *m)
{ return de_layout(ub, &m->layout) && lino_xrce_deserialize_uint32_sequence(ub, &m->data); }

/* size_of: serialize into a scratch buffer and report the length.
 * 8192 bytes covers every firmware message (Odometry ~700 B, raw_scan
 * batch cap 512 B); returns 0 if the message does not fit. */
#define LINO_SIZE_SCRATCH 8192
static size_t size_via_scratch(bool (*ser)(ucdrBuffer *, const void *), const void *msg)
{
    static uint8_t scratch[LINO_SIZE_SCRATCH];
    ucdrBuffer ub;
    ucdr_init_buffer(&ub, scratch, sizeof(scratch));
    if (!ser(&ub, msg) || ucdr_buffer_has_error(&ub)) return 0;
    return ucdr_buffer_length(&ub);
}
size_t lino_xrce_size_of_Odometry(const nav_msgs__msg__Odometry *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Odometry, m); }
size_t lino_xrce_size_of_Imu(const sensor_msgs__msg__Imu *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Imu, m); }
size_t lino_xrce_size_of_MagneticField(const sensor_msgs__msg__MagneticField *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_MagneticField, m); }
size_t lino_xrce_size_of_BatteryState(const sensor_msgs__msg__BatteryState *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_BatteryState, m); }
size_t lino_xrce_size_of_Bool(const std_msgs__msg__Bool *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Bool, m); }
size_t lino_xrce_size_of_Range(const sensor_msgs__msg__Range *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Range, m); }
size_t lino_xrce_size_of_FluidPressure(const sensor_msgs__msg__FluidPressure *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_FluidPressure, m); }
size_t lino_xrce_size_of_Temperature(const sensor_msgs__msg__Temperature *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Temperature, m); }
size_t lino_xrce_size_of_RelativeHumidity(const sensor_msgs__msg__RelativeHumidity *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_RelativeHumidity, m); }
size_t lino_xrce_size_of_UInt8MultiArray(const std_msgs__msg__UInt8MultiArray *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_UInt8MultiArray, m); }
size_t lino_xrce_size_of_UInt32MultiArray(const std_msgs__msg__UInt32MultiArray *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_UInt32MultiArray, m); }
size_t lino_xrce_size_of_Twist(const geometry_msgs__msg__Twist *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Twist, m); }
size_t lino_xrce_size_of_TwistStamped(const geometry_msgs__msg__TwistStamped *m)
{ return size_via_scratch((bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_TwistStamped, m); }
