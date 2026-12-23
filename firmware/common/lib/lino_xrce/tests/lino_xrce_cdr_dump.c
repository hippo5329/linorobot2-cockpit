// lino_xrce_cdr_dump -- serialize deterministic instances of all 12+1
// message types to raw CDR bytes (no encapsulation header) and print
// "NAME <hex>" per message. Also deserializes Twist + TwistStamped back
// and prints the recovered fields, for round-trip verification.
// Used by tests/test_lino_xrce_cdr.py against rclpy.serialization.
#include <stdio.h>
#include <string.h>
#include "lino_xrce_msgs.h"

static char buf_frame[32], buf_child[32], buf_loc[32], buf_vendor[32],
            buf_model[32], buf_serial[32], buf_label[32];
static uint8_t u8data[4] = {0, 1, 2, 255};
static uint32_t u32data[3] = {11, 22, 33};
static std_msgs__msg__MultiArrayDimension dims[1];

static void set_str(lino_string_t *s, char *storage, const char *v)
{
    snprintf(storage, 32, "%s", v);
    s->data = (uint8_t *)storage;
    s->size = strlen(v);
    s->capacity = 32;
}
static void set_header(std_msgs__msg__Header *h, const char *frame)
{
    h->stamp.sec = 1700000000; h->stamp.nanosec = 123456789;
    set_str(&h->frame_id, buf_frame, frame);
}
static void dump(const char *name, bool ok, const uint8_t *data, size_t len)
{
    printf("%s %s", name, ok ? "" : "ERROR");
    for (size_t i = 0; i < len; i++) printf("%02x", data[i]);
    printf("\n");
}
static void emit(const char *name, bool (*ser)(ucdrBuffer *, const void *), const void *msg)
{
    uint8_t data[8192];
    ucdrBuffer ub;
    ucdr_init_buffer(&ub, data, sizeof(data));
    bool ok = ser(&ub, msg) && !ucdr_buffer_has_error(&ub);
    dump(name, ok, data, ok ? ucdr_buffer_length(&ub) : 0);
}

int main(void)
{
    nav_msgs__msg__Odometry odom;
    memset(&odom, 0, sizeof(odom));
    set_header(&odom.header, "odom");
    set_str(&odom.child_frame_id, buf_child, "base_link");
    odom.pose.pose.position.x = 1.5; odom.pose.pose.position.y = -2.25; odom.pose.pose.position.z = 0.125;
    odom.pose.pose.orientation.x = 0.1; odom.pose.pose.orientation.y = -0.2;
    odom.pose.pose.orientation.z = 0.3; odom.pose.pose.orientation.w = 0.9;
    for (int i = 0; i < 36; i++) odom.pose.covariance[i] = i * 0.001;
    odom.twist.twist.linear.x = 0.5; odom.twist.twist.linear.y = -0.25; odom.twist.twist.linear.z = 0.0;
    odom.twist.twist.angular.x = 0.0; odom.twist.twist.angular.y = 0.0; odom.twist.twist.angular.z = 1.25;
    for (int i = 0; i < 36; i++) odom.twist.covariance[i] = i * 0.0001;
    emit("Odometry", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Odometry, &odom);

    sensor_msgs__msg__Imu imu;
    memset(&imu, 0, sizeof(imu));
    set_header(&imu.header, "imu_link");
    imu.orientation.x = 0.1; imu.orientation.y = -0.2; imu.orientation.z = 0.3; imu.orientation.w = 0.9;
    imu.orientation_covariance[0] = 0.01; imu.orientation_covariance[4] = 0.01; imu.orientation_covariance[8] = 0.01;
    imu.angular_velocity.x = 0.1; imu.angular_velocity.y = 0.2; imu.angular_velocity.z = -0.3;
    for (int i = 0; i < 9; i++) imu.angular_velocity_covariance[i] = 0.001;
    imu.linear_acceleration.x = 0.0; imu.linear_acceleration.y = 0.0; imu.linear_acceleration.z = 9.81;
    for (int i = 0; i < 9; i++) imu.linear_acceleration_covariance[i] = 0.002;
    emit("Imu", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Imu, &imu);

    sensor_msgs__msg__MagneticField mag;
    memset(&mag, 0, sizeof(mag));
    set_header(&mag.header, "imu_link");
    mag.magnetic_field.x = 0.0001; mag.magnetic_field.y = -0.0002; mag.magnetic_field.z = 0.0003;
    for (int i = 0; i < 9; i++) mag.magnetic_field_covariance[i] = 0.001;
    emit("MagneticField", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_MagneticField, &mag);

    sensor_msgs__msg__BatteryState bat;
    memset(&bat, 0, sizeof(bat));
    set_header(&bat.header, "base_link");
    static float cell_v[2] = {12.1f, 12.2f};
    static float cell_t[1] = {24.0f};
    bat.voltage = 12.34f; bat.temperature = 25.0f; bat.current = -1.5f; bat.charge = 100.5f; bat.capacity = 2000.0f;
    bat.design_capacity = 2200.0f; bat.percentage = 0.75f;
    bat.power_supply_status = 2; bat.power_supply_health = 1; bat.power_supply_technology = 1; bat.present = true;
    bat.cell_voltage.data = cell_v; bat.cell_voltage.size = 2; bat.cell_voltage.capacity = 2;
    bat.cell_temperature.data = cell_t; bat.cell_temperature.size = 1; bat.cell_temperature.capacity = 1;
    set_str(&bat.location, buf_loc, "chassis");
    set_str(&bat.serial_number, buf_serial, "SN-001");
    emit("BatteryState", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_BatteryState, &bat);

    std_msgs__msg__Bool b; b.data = true;
    emit("Bool", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Bool, &b);

    sensor_msgs__msg__Range rng;
    memset(&rng, 0, sizeof(rng));
    set_header(&rng.header, "sonar_link");
    rng.radiation_type = 0; rng.field_of_view = 0.5f; rng.min_range = 0.02f;
    rng.max_range = 4.0f; rng.range = 1.234f; rng.variance = 0.01f;
    emit("Range", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Range, &rng);

    sensor_msgs__msg__FluidPressure fp;
    memset(&fp, 0, sizeof(fp)); set_header(&fp.header, "base_link");
    fp.fluid_pressure = 101325.0; fp.variance = 0.5;
    emit("FluidPressure", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_FluidPressure, &fp);

    sensor_msgs__msg__Temperature tmp;
    memset(&tmp, 0, sizeof(tmp)); set_header(&tmp.header, "base_link");
    tmp.temperature = 23.5; tmp.variance = 0.1;
    emit("Temperature", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Temperature, &tmp);

    sensor_msgs__msg__RelativeHumidity hum;
    memset(&hum, 0, sizeof(hum)); set_header(&hum.header, "base_link");
    hum.relative_humidity = 0.45; hum.variance = 0.01;
    emit("RelativeHumidity", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_RelativeHumidity, &hum);

    std_msgs__msg__UInt8MultiArray u8;
    memset(&u8, 0, sizeof(u8));
    set_str(&dims[0].label, buf_label, "scan"); dims[0].size = 4; dims[0].stride = 4;
    u8.layout.dim.data = (std_msgs__msg__MultiArrayDimension *)dims;
    u8.layout.dim.size = 1; u8.layout.dim.capacity = 1; u8.layout.data_offset = 0;
    u8.data.data = u8data; u8.data.size = 4; u8.data.capacity = 4;
    emit("UInt8MultiArray", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_UInt8MultiArray, &u8);

    std_msgs__msg__UInt32MultiArray u32;
    memset(&u32, 0, sizeof(u32));
    set_str(&dims[0].label, buf_label, "stats"); dims[0].size = 3; dims[0].stride = 3;
    u32.layout.dim.data = (std_msgs__msg__MultiArrayDimension *)dims;
    u32.layout.dim.size = 1; u32.layout.dim.capacity = 1; u32.layout.data_offset = 0;
    u32.data.data = u32data; u32.data.size = 3; u32.data.capacity = 3;
    emit("UInt32MultiArray", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_UInt32MultiArray, &u32);

    geometry_msgs__msg__Twist tw;
    memset(&tw, 0, sizeof(tw));
    tw.linear.x = 0.5; tw.linear.y = -0.25; tw.linear.z = 0.0;
    tw.angular.x = 0.0; tw.angular.y = 0.0; tw.angular.z = 1.25;
    emit("Twist", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_Twist, &tw);

    geometry_msgs__msg__TwistStamped ts;
    memset(&ts, 0, sizeof(ts));
    set_header(&ts.header, "base_link");
    ts.twist = tw;
    emit("TwistStamped", (bool (*)(ucdrBuffer *, const void *))lino_xrce_serialize_TwistStamped, &ts);

    /* Round-trip: deserialize Twist + TwistStamped back. */
    uint8_t data[8192];
    ucdrBuffer ub;
    ucdr_init_buffer(&ub, data, sizeof(data));
    if (lino_xrce_serialize_Twist(&ub, &tw)) {
        geometry_msgs__msg__Twist back;
        ucdrBuffer rb; ucdr_init_buffer(&rb, data, ucdr_buffer_length(&ub));
        if (lino_xrce_deserialize_Twist(&rb, &back))
            printf("ROUNDTRIP Twist %f %f %f %f %f %f\n", back.linear.x, back.linear.y, back.linear.z,
                   back.angular.x, back.angular.y, back.angular.z);
        else printf("ROUNDTRIP Twist ERROR\n");
    }
    ucdr_init_buffer(&ub, data, sizeof(data));
    if (lino_xrce_serialize_TwistStamped(&ub, &ts)) {
        geometry_msgs__msg__TwistStamped back;
        memset(&back, 0, sizeof(back));
        back.header.frame_id.data = (uint8_t *)buf_frame; back.header.frame_id.capacity = 32;
        ucdrBuffer rb; ucdr_init_buffer(&rb, data, ucdr_buffer_length(&ub));
        if (lino_xrce_deserialize_TwistStamped(&rb, &back))
            printf("ROUNDTRIP TwistStamped %ld %u %.*s %f %f %f %f %f %f\n",
                   (long)back.header.stamp.sec, back.header.stamp.nanosec,
                   (int)back.header.frame_id.size, back.header.frame_id.data,
                   back.twist.linear.x, back.twist.linear.y, back.twist.linear.z,
                   back.twist.angular.x, back.twist.angular.y, back.twist.angular.z);
        else printf("ROUNDTRIP TwistStamped ERROR\n");
    }
    return 0;
}
