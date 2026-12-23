// lino_xrce_msgs.h -- pure C99 ROS 2 message definitions + Micro-CDR
// (ucdrBuffer) serialization for every message type firmware/src/main.cpp
// publishes or subscribes to.
//
// Zero rcl / rclc / rmw / rosidl dependencies: this header depends only on
// eProsima/Micro-CDR (ucdr/microcdr.h). Struct field names and order match
// the rosidl-generated C types (nav_msgs__msg__Odometry, ...) so the
// firmware's field accesses (msg->header.stamp.sec, msg->twist.twist.linear.x,
// ...) are unchanged when a build switches to LINO_XRCE_NATIVE.
//
// CDR rules (verified byte-for-byte against rclpy.serialization in
// tests/test_lino_xrce_cdr.py, Jazzy/Lyrical/Rolling):
//  * field order is declaration order; ucdr_* handles alignment;
//  * a string is a uint32 length INCLUDING the NUL, then the bytes, then NUL;
//  * a sequence is a uint32 length, then the elements;
//  * fixed arrays are written element-by-element with no length prefix.
//
// String / sequence fields use the rosidl layout {data, size, capacity}.
// Serialize treats a NULL data pointer as the empty string / empty sequence.
// Deserialize requires data != NULL and capacity >= needed bytes/elements
// (the caller owns the storage, as with rosidl __init/__fini).
#ifndef LINO_XRCE_MSGS_H
#define LINO_XRCE_MSGS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <ucdr/microcdr.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct { char *data; size_t size; size_t capacity; } lino_string_t; /* rosidl: char * */
typedef struct { uint8_t *data; size_t size; size_t capacity; } lino_uint8_array_t;
typedef struct { uint32_t *data; size_t size; size_t capacity; } lino_uint32_array_t;

/* rosidl-compatible aliases (same layout, same field names). */
typedef lino_string_t rosidl_runtime_c__string_t;
typedef lino_uint8_array_t rosidl_runtime_c__uint8__Sequence;
typedef lino_uint32_array_t rosidl_runtime_c__uint32__Sequence;

/* ---- builtin_interfaces / std_msgs ---- */
typedef struct { int32_t sec; uint32_t nanosec; } builtin_interfaces__msg__Time;
typedef struct { builtin_interfaces__msg__Time stamp; lino_string_t frame_id; } std_msgs__msg__Header;
typedef struct { bool data; } std_msgs__msg__Bool;

/* ---- geometry_msgs ---- */
typedef struct { double x; double y; double z; } geometry_msgs__msg__Vector3;
typedef struct { double x; double y; double z; double w; } geometry_msgs__msg__Quaternion;
typedef struct { double x; double y; double z; } geometry_msgs__msg__Position;
typedef geometry_msgs__msg__Position geometry_msgs__msg__Point;
typedef struct { geometry_msgs__msg__Position position; geometry_msgs__msg__Quaternion orientation; } geometry_msgs__msg__Pose;
typedef struct { geometry_msgs__msg__Vector3 linear; geometry_msgs__msg__Vector3 angular; } geometry_msgs__msg__Twist;
typedef struct { std_msgs__msg__Header header; geometry_msgs__msg__Twist twist; } geometry_msgs__msg__TwistStamped;
typedef struct { geometry_msgs__msg__Vector3 translation; geometry_msgs__msg__Quaternion rotation; } geometry_msgs__msg__Transform;
typedef struct { std_msgs__msg__Header header; lino_string_t child_frame_id; geometry_msgs__msg__Transform transform; } geometry_msgs__msg__TransformStamped;

/* ---- nav_msgs ---- */
typedef struct { geometry_msgs__msg__Pose pose; double covariance[36]; } nav_msgs__msg__PoseWithCovariance;
typedef struct { geometry_msgs__msg__Twist twist; double covariance[36]; } nav_msgs__msg__TwistWithCovariance;
typedef struct {
    std_msgs__msg__Header header;
    lino_string_t child_frame_id;
    nav_msgs__msg__PoseWithCovariance pose;
    nav_msgs__msg__TwistWithCovariance twist;
} nav_msgs__msg__Odometry;

/* ---- sensor_msgs ---- */
typedef struct {
    std_msgs__msg__Header header;
    geometry_msgs__msg__Quaternion orientation;
    double orientation_covariance[9];
    geometry_msgs__msg__Vector3 angular_velocity;
    double angular_velocity_covariance[9];
    geometry_msgs__msg__Vector3 linear_acceleration;
    double linear_acceleration_covariance[9];
} sensor_msgs__msg__Imu;
typedef struct {
    std_msgs__msg__Header header;
    geometry_msgs__msg__Vector3 magnetic_field;
    double magnetic_field_covariance[9];
} sensor_msgs__msg__MagneticField;
/* BatteryState as defined in Jazzy/Lyrical/Rolling (verified via
 * BatteryState.get_fields_and_field_types() in all three containers):
 * temperature after voltage, power_supply_technology, float32 cell
 * sequences, and no vendor/model_name. */
typedef struct { float *data; size_t size; size_t capacity; } lino_float_array_t;
typedef struct {
    std_msgs__msg__Header header;
    float voltage; float temperature; float current; float charge; float capacity;
    float design_capacity; float percentage;
    uint8_t power_supply_status; uint8_t power_supply_health;
    uint8_t power_supply_technology;
    bool present;
    lino_float_array_t cell_voltage; lino_float_array_t cell_temperature;
    lino_string_t location; lino_string_t serial_number;
} sensor_msgs__msg__BatteryState;
typedef struct {
    std_msgs__msg__Header header;
    uint8_t radiation_type; float field_of_view;
    float min_range; float max_range; float range; float variance;
} sensor_msgs__msg__Range;
typedef struct { std_msgs__msg__Header header; double fluid_pressure; double variance; } sensor_msgs__msg__FluidPressure;
typedef struct { std_msgs__msg__Header header; double temperature; double variance; } sensor_msgs__msg__Temperature;
typedef struct { std_msgs__msg__Header header; double relative_humidity; double variance; } sensor_msgs__msg__RelativeHumidity;

/* ---- std_msgs multi-arrays ---- */
typedef struct { lino_string_t label; uint32_t size; uint32_t stride; } std_msgs__msg__MultiArrayDimension;
typedef struct { std_msgs__msg__MultiArrayDimension *data; size_t size; size_t capacity; } lino_dim_array_t;
typedef struct { lino_dim_array_t dim; uint32_t data_offset; } std_msgs__msg__MultiArrayLayout;
typedef struct { std_msgs__msg__MultiArrayLayout layout; lino_uint8_array_t data; } std_msgs__msg__UInt8MultiArray;
typedef struct { std_msgs__msg__MultiArrayLayout layout; lino_uint32_array_t data; } std_msgs__msg__UInt32MultiArray;

/* lino_ aliases for the 12+1 message types used by main.cpp. */
typedef nav_msgs__msg__Odometry lino_Odometry;
typedef sensor_msgs__msg__Imu lino_Imu;
typedef sensor_msgs__msg__MagneticField lino_MagneticField;
typedef sensor_msgs__msg__BatteryState lino_BatteryState;
typedef std_msgs__msg__Bool lino_Bool;
typedef sensor_msgs__msg__Range lino_Range;
typedef sensor_msgs__msg__FluidPressure lino_FluidPressure;
typedef sensor_msgs__msg__Temperature lino_Temperature;
typedef sensor_msgs__msg__RelativeHumidity lino_RelativeHumidity;
typedef std_msgs__msg__UInt8MultiArray lino_UInt8MultiArray;
typedef std_msgs__msg__UInt32MultiArray lino_UInt32MultiArray;
typedef geometry_msgs__msg__Twist lino_Twist;
typedef geometry_msgs__msg__TwistStamped lino_TwistStamped;

/* Constants (not serialized). */
#define LINO_RANGE_ULTRASOUND 0
#define LINO_RANGE_INFRARED 1
#define LINO_BATTERY_STATUS_UNKNOWN 0
#define LINO_BATTERY_STATUS_CHARGING 1
#define LINO_BATTERY_STATUS_DISCHARGING 2
#define LINO_BATTERY_STATUS_NOT_CHARGING 3
#define LINO_BATTERY_STATUS_FULL 4
#define LINO_BATTERY_HEALTH_UNKNOWN 0
#define LINO_BATTERY_HEALTH_GOOD 1
#define LINO_BATTERY_HEALTH_OVERHEATED 2
#define LINO_BATTERY_HEALTH_DEAD 3
#define LINO_BATTERY_HEALTH_OVERVOLTAGE 4
#define LINO_BATTERY_HEALTH_UNSPECIFIED_FAILURE 5
#define LINO_BATTERY_HEALTH_COLD 6
#define LINO_BATTERY_HEALTH_SITUATION_UNKNOWN 7

/* ---- serialize / deserialize / size_of ---- */
bool lino_xrce_serialize_Time(ucdrBuffer *ub, const builtin_interfaces__msg__Time *msg);
bool lino_xrce_deserialize_Time(ucdrBuffer *ub, builtin_interfaces__msg__Time *msg);
bool lino_xrce_serialize_Header(ucdrBuffer *ub, const std_msgs__msg__Header *msg);
bool lino_xrce_deserialize_Header(ucdrBuffer *ub, std_msgs__msg__Header *msg);
bool lino_xrce_serialize_Vector3(ucdrBuffer *ub, const geometry_msgs__msg__Vector3 *msg);
bool lino_xrce_deserialize_Vector3(ucdrBuffer *ub, geometry_msgs__msg__Vector3 *msg);
bool lino_xrce_serialize_Quaternion(ucdrBuffer *ub, const geometry_msgs__msg__Quaternion *msg);
bool lino_xrce_deserialize_Quaternion(ucdrBuffer *ub, geometry_msgs__msg__Quaternion *msg);
bool lino_xrce_serialize_Pose(ucdrBuffer *ub, const geometry_msgs__msg__Pose *msg);
bool lino_xrce_deserialize_Pose(ucdrBuffer *ub, geometry_msgs__msg__Pose *msg);
bool lino_xrce_serialize_Twist(ucdrBuffer *ub, const geometry_msgs__msg__Twist *msg);
bool lino_xrce_deserialize_Twist(ucdrBuffer *ub, geometry_msgs__msg__Twist *msg);
bool lino_xrce_serialize_TwistStamped(ucdrBuffer *ub, const geometry_msgs__msg__TwistStamped *msg);
bool lino_xrce_deserialize_TwistStamped(ucdrBuffer *ub, geometry_msgs__msg__TwistStamped *msg);
bool lino_xrce_serialize_Transform(ucdrBuffer *ub, const geometry_msgs__msg__Transform *msg);
bool lino_xrce_deserialize_Transform(ucdrBuffer *ub, geometry_msgs__msg__Transform *msg);
bool lino_xrce_serialize_TransformStamped(ucdrBuffer *ub, const geometry_msgs__msg__TransformStamped *msg);
bool lino_xrce_deserialize_TransformStamped(ucdrBuffer *ub, geometry_msgs__msg__TransformStamped *msg);
bool lino_xrce_serialize_Odometry(ucdrBuffer *ub, const nav_msgs__msg__Odometry *msg);
bool lino_xrce_deserialize_Odometry(ucdrBuffer *ub, nav_msgs__msg__Odometry *msg);
size_t lino_xrce_size_of_Odometry(const nav_msgs__msg__Odometry *msg);
bool lino_xrce_serialize_Imu(ucdrBuffer *ub, const sensor_msgs__msg__Imu *msg);
bool lino_xrce_deserialize_Imu(ucdrBuffer *ub, sensor_msgs__msg__Imu *msg);
size_t lino_xrce_size_of_Imu(const sensor_msgs__msg__Imu *msg);
bool lino_xrce_serialize_MagneticField(ucdrBuffer *ub, const sensor_msgs__msg__MagneticField *msg);
bool lino_xrce_deserialize_MagneticField(ucdrBuffer *ub, sensor_msgs__msg__MagneticField *msg);
size_t lino_xrce_size_of_MagneticField(const sensor_msgs__msg__MagneticField *msg);
bool lino_xrce_serialize_BatteryState(ucdrBuffer *ub, const sensor_msgs__msg__BatteryState *msg);
bool lino_xrce_deserialize_BatteryState(ucdrBuffer *ub, sensor_msgs__msg__BatteryState *msg);
size_t lino_xrce_size_of_BatteryState(const sensor_msgs__msg__BatteryState *msg);
bool lino_xrce_serialize_Bool(ucdrBuffer *ub, const std_msgs__msg__Bool *msg);
bool lino_xrce_deserialize_Bool(ucdrBuffer *ub, std_msgs__msg__Bool *msg);
size_t lino_xrce_size_of_Bool(const std_msgs__msg__Bool *msg);
bool lino_xrce_serialize_Range(ucdrBuffer *ub, const sensor_msgs__msg__Range *msg);
bool lino_xrce_deserialize_Range(ucdrBuffer *ub, sensor_msgs__msg__Range *msg);
size_t lino_xrce_size_of_Range(const sensor_msgs__msg__Range *msg);
bool lino_xrce_serialize_FluidPressure(ucdrBuffer *ub, const sensor_msgs__msg__FluidPressure *msg);
bool lino_xrce_deserialize_FluidPressure(ucdrBuffer *ub, sensor_msgs__msg__FluidPressure *msg);
size_t lino_xrce_size_of_FluidPressure(const sensor_msgs__msg__FluidPressure *msg);
bool lino_xrce_serialize_Temperature(ucdrBuffer *ub, const sensor_msgs__msg__Temperature *msg);
bool lino_xrce_deserialize_Temperature(ucdrBuffer *ub, sensor_msgs__msg__Temperature *msg);
size_t lino_xrce_size_of_Temperature(const sensor_msgs__msg__Temperature *msg);
bool lino_xrce_serialize_RelativeHumidity(ucdrBuffer *ub, const sensor_msgs__msg__RelativeHumidity *msg);
bool lino_xrce_deserialize_RelativeHumidity(ucdrBuffer *ub, sensor_msgs__msg__RelativeHumidity *msg);
size_t lino_xrce_size_of_RelativeHumidity(const sensor_msgs__msg__RelativeHumidity *msg);
bool lino_xrce_serialize_UInt8MultiArray(ucdrBuffer *ub, const std_msgs__msg__UInt8MultiArray *msg);
bool lino_xrce_deserialize_UInt8MultiArray(ucdrBuffer *ub, std_msgs__msg__UInt8MultiArray *msg);
size_t lino_xrce_size_of_UInt8MultiArray(const std_msgs__msg__UInt8MultiArray *msg);
bool lino_xrce_serialize_UInt32MultiArray(ucdrBuffer *ub, const std_msgs__msg__UInt32MultiArray *msg);
bool lino_xrce_deserialize_UInt32MultiArray(ucdrBuffer *ub, std_msgs__msg__UInt32MultiArray *msg);
size_t lino_xrce_size_of_UInt32MultiArray(const std_msgs__msg__UInt32MultiArray *msg);
size_t lino_xrce_size_of_Twist(const geometry_msgs__msg__Twist *msg);
size_t lino_xrce_size_of_TwistStamped(const geometry_msgs__msg__TwistStamped *msg);

/* Helpers shared with the session / compat layers. */
bool lino_xrce_serialize_string_field(ucdrBuffer *ub, const lino_string_t *s);
bool lino_xrce_deserialize_string_field(ucdrBuffer *ub, lino_string_t *s);
bool lino_xrce_serialize_uint8_sequence(ucdrBuffer *ub, const lino_uint8_array_t *a);
bool lino_xrce_deserialize_uint8_sequence(ucdrBuffer *ub, lino_uint8_array_t *a);
bool lino_xrce_serialize_uint32_sequence(ucdrBuffer *ub, const lino_uint32_array_t *a);
bool lino_xrce_deserialize_uint32_sequence(ucdrBuffer *ub, lino_uint32_array_t *a);
bool lino_xrce_serialize_float_sequence(ucdrBuffer *ub, const lino_float_array_t *a);
bool lino_xrce_deserialize_float_sequence(ucdrBuffer *ub, lino_float_array_t *a);

#ifdef __cplusplus
}
#endif
#endif /* LINO_XRCE_MSGS_H */
