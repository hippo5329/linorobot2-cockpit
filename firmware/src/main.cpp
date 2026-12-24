// Copyright (c) 2021 Juan Miguel Jimeno
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <Arduino.h>
#if defined(PICO_CYW43_SUPPORTED)
#include <pico/cyw43_arch.h>   // radioField(): the W's radio answers for itself
#include <cyw43.h>
#endif
#if defined(ARDUINO_ARCH_RP2040)
#include <pico/time.h>    // time_us_64(): the epoch's monotonic base, see syncTime()
#endif
#ifdef ESP32
#include <esp_system.h>   // esp_reset_reason(), see printResetReason()
#include <esp_timer.h>    // esp_timer_get_time(): the epoch's monotonic base, see syncTime()
#include <sys/time.h>     // settimeofday(): CLOCK_REALTIME back to 0 at boot, see setup()
#endif
#include <micro_ros_platformio.h>
#ifdef LINO_XRCE_NATIVE
#include "lino_xrce.h"  // root header: pulls the lino_xrce library into LDF
#endif
#include <stdio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <micro_ros_utilities/string_utilities.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/range.h>
#include <sensor_msgs/msg/fluid_pressure.h>
#include <sensor_msgs/msg/temperature.h>
#include <sensor_msgs/msg/relative_humidity.h>
#include <std_msgs/msg/bool.h>
#include <std_msgs/msg/u_int8_multi_array.h>
#if defined(LINO_ZEPHYR) && defined(LINO_MCU_STATS)
#include <std_msgs/msg/u_int32_multi_array.h>
#include "uart_link.h"
#endif
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/twist_stamped.h>
#include <geometry_msgs/msg/vector3.h>

#include "config.h"
#include "syslog.h"
#include "motor.h"
#include "kinematics.h"
#include "pid.h"
#include "odometry.h"
#include "imu.h"
#include "ahrs.h"
#include "mag.h"
#include "sensor_factory.h"
#ifdef LINO_XRCE_NATIVE
// Native build: the transport is lino_xrce's POSIX UDP custom transport
// (lino_xrce_compat.cpp); uros_transport.cpp is not compiled.
bool initUrosTransport(void);
bool urosTransportIsUdp(void);
#else
#include "uros_transport.h"
#endif
#include "board_init.h"
#include "tools/tools.h"
#include "hw_factory.h"
#include "mcu_env.h"
#include "cam_bridge.h"
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <esp_bt.h>
static esp_err_t bt_release_err = ESP_FAIL;
static uint32_t  bt_heap_before = 0, bt_heap_after = 0;
#endif
#include "i2c_probe.h"
#define ENCODER_USE_INTERRUPTS
#define ENCODER_OPTIMIZE_INTERRUPTS
#include "encoder.h"
#include "sim_wheel.h"
#include "sim_ld19.h"
// The synthetic scan can reach the host three ways, and running two at once
// wastes a link that has no headroom to spare -- so exactly one is chosen, at
// BOOT rather than at build time. The publisher below is compiled into every
// image that has the emulator; whether it is created and fed is decided by
// `lidar_comm` in the env, defaulting to LIDAR_COMM_DEFAULT (the build's own
// comm_mode).
//
// This used to be a compile-time gate keyed on LIDAR_RXD and USE_LIDAR_UDP,
// which made the transport a property of the image: the released esp32 image
// is built `udp`, so flashing it onto the gendrv bench -- wired for a serial
// LD19 into a USB-serial bridge -- gave a board that could not be told to use
// the UART, whatever its env said.
#include "battery.h"
#include "range.h"
#include "tof.h"
#include "env.h"
#include "lidar.h"
#include "wifis.h"
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <WiFi.h>   // the banner's ip= field
#endif
#include "ota.h"
#include "base_ident.h"
#include "diag.h"

// The local set_microros_net_transports() that used to live here is gone.
// It duplicated the UDP transport and depended on micro_ros_agent_locator,
// a struct that only exists when board_microros_transport = wifi. With the
// transport set to `custom` both paths live in
// firmware/common/lib/uros_transport and are chosen at boot instead.

#ifndef LIDAR_RXD
#define LIDAR_RXD -1
#endif
#ifndef LIDAR_BAUDRATE
#define LIDAR_BAUDRATE 230400
#endif

#ifndef NODE_NAME
#define NODE_NAME "linorobot_base_node"
#endif
#ifndef TOPIC_PREFIX
#define TOPIC_PREFIX
#endif

// The topic namespace, from the env. It used to be pasted on at COMPILE time
// -- the macro was pasted onto each literal -- so putting two robots on one DDS
// domain meant a rebuild per robot, and the published images (built from the
// generated bare config) could not do it at all.
//
// topicName() is envPrefixed() under its old name: the prefix now covers the
// frame_ids the sensor libs stamp as well as the topic names here, so the arena
// and the cache live in mcu_env beside the env reader they depend on.
static inline const char *topicName(const char *suffix)
{
    return envPrefixed(suffix);
}
#ifndef CONTROL_TIMER
#define CONTROL_TIMER 20 // 50Hz
#endif
#ifndef BATTERY_TIMER
// 1 Hz, carrying the lowest voltage of the second (the sag). It was 2000 from
// the first commit while the docs, the request and sim_base_node all said 1 Hz;
// the host target measured 0.495 Hz on its first run (2026-09-26).
#define BATTERY_TIMER 1000 // 1 sec
#endif
#ifndef RANGE_TIMER
#define RANGE_TIMER 100 // 10Hz
#endif
#ifndef ENV_TIMER
#define ENV_TIMER 1000 // 1Hz (BMP280/BME280 pressure/temperature/humidity)
#endif

// Used only inside createEntities(): a failed step returns false, and the state
// machine (AGENT_AVAILABLE) destroys what was made and waits for the agent again.
// It called rclErrorLoop(), which never returns, so one slow answer from the agent
// stranded the board for good: an entity request times out after 1 s, and an agent
// still creating its DDS participant on a loaded computer (the UNO Q, gate
// rc-20261007.1: node init failed 1.006 s after the session opened) is that slow.
// Only RP2's watchdog got out of it, by rebooting; ESP32 and the Sim MCU sat there.
#ifndef RCCHECK
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){ \
    syslog(LOG_ERR, "%s: %s failed (rc %d), retrying", __FUNCTION__, #fn, (int)temp_rc); \
    return false;}}
#endif
// A discarded return is how a robot goes quiet without anyone noticing. Every
// rcl_publish() in this firmware is wrapped in RCSOFTCHECK, and the empty body
// below meant a board whose publishes all failed looked exactly like a board
// that was publishing -- session up, topics advertised, no data and no
// complaint. Count the failures and say so once a second: rate-limited, because
// a failing publish at 50 Hz would otherwise flood the very link that is sick.
extern void rcSoftFail(int line, int code);
#ifndef RCSOFTCHECK
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; \
    if((temp_rc != RCL_RET_OK)){ rcSoftFail(__LINE__, (int)temp_rc); }}
#endif
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis();} \
  if (uxr_millis() - init > (MS)) { X; init = uxr_millis();} \
} while (0)

// Same as EXECUTE_EVERY_N_MS but the FIRST fire is delayed by PHASE ms. All
// plain EXECUTE_EVERY_N_MS blocks seed their timer on the same publishData()
// call, so low-rate publishers (battery, sonar, barometer) keep landing on the
// same 50 Hz control cycle and burst into one serialization window together
// with imu/odom/mag. Giving each a distinct PHASE (a multiple of CONTROL_TIMER,
// and not a common divisor of the periods) spreads them onto different cycles.
#define EXECUTE_EVERY_N_MS_PHASED(MS, PHASE, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis() - (int64_t)(MS) + (int64_t)(PHASE);} \
  if (uxr_millis() - init > (MS)) { X; init = uxr_millis();} \
} while (0)

// Whether /imu/mag exists is decided at BOOT, not at build time. A released
// image is built for an MCU, not for a robot, so "does this robot have a
// magnetometer" cannot be a macro: the answer is whichever chip answered the
// I2C probe, plus simulated wheel mode, which synthesises a real field from the
// simulated heading -- hard-iron bias and all -- and is exactly what a
// calibration run needs even though no chip is present.
static bool publish_mag = false;
// /imu/data's orientation variance while a field anchors the heading: the env's ori_sd
// (imu_filter_madgwick's orientation_stddev, rad) squared; 0.01 rad if it names none.
static double ori_var_mag = 1.0e-4;
// QoS of every topic the board publishes (odom/unfiltered, imu/data, imu/mag,
// battery, safety_stop, sonar, pressure, temperature, humidity):
// best effort, the ROS convention for sensor data, and measured to matter.
// A reliable rmw_publish on a serial link waits in
// uxr_run_session_until_confirm_delivery for an agent round trip per
// message; on the GenDrv, one core, that was 42 Hz at 1.5 Mbaud and 25/33 Hz
// at 921600 -- best effort holds 50/50 at both, and robot_localization
// subscribes best-effort already, so the launch tree
// receives (measured: /imu/data 49.97 Hz, /odom 49.0 Hz). A best-effort
// writer does NOT match a reliable subscriber: `qos: reliable` in the
// config (env best_effort=0) is for a consumer that insists on it. Needs
// UCLIENT_CUSTOM_TRANSPORT_MTU >= 1024 (the user metas) so an Odometry
// message fits one best-effort frame.
static bool best_effort = true;

rcl_publisher_t odom_publisher;
rcl_publisher_t imu_publisher;
rcl_publisher_t mag_publisher;
// /cmd_vel is geometry_msgs/Twist or TwistStamped, chosen at BOOT from the env
// (`stamped_cmd_vel`), not by the build: nav2 1.4 (kilted) publishes
// TwistStamped, so a lyrical stack stamps and a jazzy one does not, and a base
// subscribed to the other type never moves ("Failed to make progress"). The
// default follows this image's own distro; the env overrides it.
static bool stamped_cmd_vel = false;
rcl_subscription_t twist_stamped_subscriber;
geometry_msgs__msg__TwistStamped twist_stamped_msg;
static char twist_stamped_frame_id[64];
rcl_subscription_t twist_subscriber;
rcl_publisher_t battery_publisher;
// The forward hazard stop. `USE_SAFETY_STOP` guarded all of this and was
// emitted by nothing -- not gen_firmware_header.py, not platformio.ini, not any
// config -- so the reflex has never been compiled into a single image. It is an
// env flag now (`safety_stop`), and it defaults OFF: it brakes the robot, and a
// behaviour that has never run on hardware should be asked for explicitly
// rather than arrive with a firmware update.
rcl_publisher_t safety_stop_publisher;
std_msgs__msg__Bool safety_stop_msg;
bool safety_stopped = false;
static bool safety_stop_on = false;
static float safety_stop_range = 0.25f;   // metres ahead before forward motion is cut
// Track the top speed against the live pack voltage (INA219 / divider) rather
// than the static config voltage. Off by default -- see Kinematics::setMeasuredVoltage.
static bool rpm_track_voltage = false;
// Per-motor stall / encoder-loss guard. A wheel that is COMMANDED but whose
// encoder is not counting has stalled or lost its encoder; both are hazards the
// forward-range stop cannot see. Off by default (needs real encoders to be
// meaningful; a SimEncoder always tracks the command, so it never trips).
static bool stall_detect_on = false;
static uint16_t stall_ms = 1500;          // sustained no-count-while-commanded before tripping
static float stall_rpm_floor = 5.0f;      // |rpm| below this counts as "not turning"
static uint32_t motor_last_ok_ms[4] = {0, 0, 0, 0};
static bool stall_tripped = false;
rcl_publisher_t range_publisher;
rcl_publisher_t pressure_publisher;
rcl_publisher_t temperature_publisher;
rcl_publisher_t humidity_publisher;
sensor_msgs__msg__FluidPressure pressure_msg;
sensor_msgs__msg__Temperature temperature_msg;
sensor_msgs__msg__RelativeHumidity humidity_msg;
static bool env_present = false;
static bool publish_env = false;
static bool publish_battery = false;

nav_msgs__msg__Odometry *odom_msg = nullptr;
sensor_msgs__msg__Imu *imu_msg = nullptr;
// THE ORIENTATION, computed here instead of by imu_filter_madgwick.
//
// imu/data used to be produced off-board: the node paired imu/data_raw with
// imu/mag through an ApproximateTime synchroniser five deep, so imu/data was the
// rate of MATCHED PAIRS, not the rate of the IMU. Both topics cross a
// best-effort micro-ROS session and either can be dropped, so every lost
// magnetometer message cost an IMU sample -- measured on two slowed bench legs
// as /odom holding 33 Hz while imu/data fell to 10.
//
// Here there is nothing to pair: both readings come from the same 50 Hz cycle
// and the same trigger. See firmware/common/lib/imu/ahrs.h -- it is a port of
// the node's own ImuFilter, held to it numerically by
// tests/test_ahrs_is_the_filter_it_replaces.py, so this moves WHERE the filter
// runs without changing WHAT it computes.
//
// A part with on-chip fusion (BNO085) does its best and this stands aside:
// hasFusedOrientation() is the seam.
AHRS ahrs;
sensor_msgs__msg__MagneticField *mag_msg = nullptr;
geometry_msgs__msg__Twist twist_msg;
sensor_msgs__msg__BatteryState *battery_msg = nullptr;
sensor_msgs__msg__Range *range_msg = nullptr;

rclc_executor_t *executor = nullptr;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t control_timer;

unsigned long prev_cmd_time = 0;
unsigned long prev_odom_update = 0;
float prev_voltage;
// The dip detector: a sample more than `bat_dip` percent below the running
// average is logged as a dip. An env key, so a noisy divider can be ruled out
// by raising it -- no rebuild. BATTERY_DIP_PCT is only the fallback.
#ifndef BATTERY_DIP_PCT
#define BATTERY_DIP_PCT 2.0f
#endif
static float battery_dip = 1.0f - BATTERY_DIP_PCT / 100.0f;
#ifndef BATTERY_SAMPLE_MS
#define BATTERY_SAMPLE_MS 100
#endif

// HAS_DUAL_CORE is a CAPABILITY, not a choice: it says this silicon has a
// second core to pin a control loop to. Whether to actually use it is the env
// key `dual_core`, read at boot into the flag below.
//
// It is a run-time decision because a second core costs something: controlTask
// runs moveBase() on core 0 -- the core the Wi-Fi driver and LwIP run on -- every
// CONTROL_TIMER ms. On a released image, built for an MCU rather than for a robot,
// baking that in means every robot on that image pays for it whether or not its
// control loop needs the isolation.
//
// The state the two cores share (twist_msg, the odometry, the motor PIDs) is
// guarded by a recursive FreeRTOS MUTEX, never a portMUX critical section. It
// was portENTER_CRITICAL(&controlMux) around all of moveBase(), and nothing in a
// critical section may block -- yet moveBase() did, every tick: GCC for Xtensa
// emits no inline fast path for a function-local static, so `static const int
// ident_pwm_max = ...` called __cxa_guard_acquire() on every call, and ESP-IDF's
// takes one global mutex each time. loop() takes the same mutex 50 times a second
// (runWifis()'s statics). When the two met, core 0 blocked on a mutex with
// interrupts off, corrupted the scheduler's event list (vListInsert never
// returned) and held the kernel lock; core 1 spun on it until the interrupt
// watchdog reset the board. ESP32 core 3.x (IDF 5), dual-core serial robots only,
// once every few minutes under Nav2 (r155 gate, 2026-10-30: 4 resets on 3 GenDrv
// boards; the panic backtraces of both cores were caught off the USB link).
// Recursive because a portMUX was: the same task may take it again.
#if defined(ESP32) && !defined(CONFIG_FREERTOS_UNICORE)
#define HAS_DUAL_CORE 1
TaskHandle_t controlTaskHandle = NULL;
static SemaphoreHandle_t controlMutex = NULL;
void controlTask(void *pvParameters);
// Off unless the env's `dual_core` asks for it (config `use_dual_core`).
static const bool DUAL_CORE_DEFAULT = false;
static bool dual_core = false;
static inline void controlLock()
{
    if (dual_core && controlMutex)
        xSemaphoreTakeRecursive(controlMutex, portMAX_DELAY);
}
static inline void controlUnlock()
{
    if (dual_core && controlMutex)
        xSemaphoreGiveRecursive(controlMutex);
}
#endif

enum states 
{
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

// How long a serial link may fail its pings before the agent is declared lost.
// It used to be ONE failed 100 ms ping: 23 of 246 GenDrv serial runs (2026-09-22
// to 26) tore the session down mid-run and rebuilt it, and on 2026-09-26 one of
// them landed inside a Nav2 goal (gate 20260926-disp7). A second of silence is
// still a lost agent; one late reply on a busy 1.5 Mbaud link is not.
static const uint32_t AGENT_LOSS_MS = 1000;
// The same on udp4, slower and more tolerant: a ping a second, lost after five
// seconds of failures. It used to be no ping at all ("a 200 ms ping is a way to
// declare a working link dead on one lost datagram"), and then nothing declared
// the agent lost: an agent restarted under a Wi-Fi board (2026-10-06, a second
// launch killed the first's agent and its respawn came straight back) left the
// board publishing into a session the new agent did not have, until a reboot.
// The ping is the session's own (uxr_ping_agent_session sends the session id),
// and an agent drops session traffic from a client it does not know, so a
// restarted agent does not answer it: a failed ping is a lost session, which is
// what needs noticing. Five seconds of a GenDrv's 16/250 ms Wi-Fi is not one
// late datagram.
static const uint32_t AGENT_PING_UDP_MS = 1000;
static const uint32_t AGENT_LOSS_UDP_MS = 5000;
// How long the agent must have been gone for a new session to be a new RUN, and
// the simulated pose to be put back at the origin (createEntities). A blip that
// the session did not survive is the same run: resetting the pose there
// teleported the simulated robot home from 3 m out, the EKF coasted on its last
// velocity through the gap, SLAM jumped 2.3 m and the goal aborted. The
// pipeline's pose reset keeps the agent down for longer than this
// (one_click_pipeline.SIM_POSE_RESET_AFTER_S), so a deliberate reset still is one.
static const uint32_t SIM_POSE_RESET_AFTER_MS = 3000;
static uint32_t agent_ok_ms = 0;      // the last proof the agent answered: a session made or a ping returned
static bool ping_failing = false;     // the current run of failed pings started at ping_fail_since_ms
static uint32_t ping_fail_since_ms = 0;
// A lost udp4 session gets ONE Wi-Fi rejoin if the agent is still silent this long
// after: on 2026-10-17 a GenDrv's downlink died while its uplink kept working (the
// LiDAR stream reached the agent's host for 70 s; no ping answer came back), and the
// board pinged into the void for good. One, not a schedule: the gate stops the agent
// on purpose at the end of every leg, and a rejoin at 10 s is over well before the
// next leg flashes (~50 s on); boot never triggers it (there was no session to lose).
static const uint32_t AGENT_REJOIN_MS = 10000;
static uint32_t session_lost_ms = 0;  // when the last session was lost; 0 = no rejoin pending
static bool had_session = false;      // a session has existed since boot

// Compiled in unconditionally, and that is the point: whether THIS BOARD has
// wheels is a fact about the board, and a board is a configuration, not a build
// (AGENTS.md §10). It used to be `#ifdef USE_SIM_WHEEL`, which meant the bare
// bench module and the same module with an IMU soldered on needed two different
// binaries of the same firmware -- and no env key could undo the difference,
// because an #ifdef had already removed the other path at compile time.
// It costs one small object in images that never simulate anything.
SimIMUFromWheels sim_imu;

// wheelsAreSim() reads the env; it is read once in setup() and used from the
// control loop, which runs on the other core on ESP32.
static bool sim_wheels = false;

// Every battery read: the simulated pack (env `sim_battery`) first takes the
// wheel model's load, so /battery sags when the simulated robot accelerates and
// drains while it drives. Without simulated wheels the pack sees only its idle draw.
static sensor_msgs__msg__BatteryState readBattery()
{
    if (batteryIsSim()) {
        const bool w = sim_wheels;
        setSimPackLoad(w ? SimEncoder::packSagDivisor() : 1.0f, w ? SimEncoder::packLoadAmps() : 0.0f);
    }
    return getBattery();
}
SimLD19 *sim_ld19 = nullptr;
// Whether the emulator runs at all is a robot fact, not an image fact: a
// prebuilt image is built from a simulation-mode reference, and every real robot
// that flashes it would otherwise raycast a room and stream it (env key
// sim_ld19; the compiled-in default is on, so a blank env keeps the bench).
static bool sim_lidar_on = false;

// /sonar, decided at boot rather than by the build.
//
// It used to take `#if defined(ECHO_PIN) || (defined(USE_SIM_SONAR) &&
// defined(USE_SIM_LD19))`. Neither half was ever true in a shipped image: no
// reference config carried sonar pins, so ECHO_PIN was never defined, and
// USE_SIM_SONAR is emitted by nothing at all. The topic has therefore never
// been published by any release, on either path.
//
// publish_range is now rangePresent() -- both pins resolved from the env -- or
// the simulated cone, which follows the emulator. range_sim says which.
static bool publish_range = false;
static bool range_sim = false;
static SimLD19::CommMode sim_lidar_comm = SimLD19::COMM_SERIAL;
rcl_publisher_t raw_scan_publisher;
// The 8x8 ToF on the I2C bus (tof.cpp), at the env's tof_addr: its 64 zones as 128 bytes
// on tof/raw, converted on the robot computer (tof_matrix_node.py). The message borrows
// tof_buf, so it is handed back before __fini, like raw_scan's batch.
rcl_publisher_t tof_publisher;
std_msgs__msg__UInt8MultiArray tof_msg;
static uint8_t tof_buf[TOF_FRAME_BYTES];
static bool tof_present = false;
static bool tof_pub_ready = false;
std_msgs__msg__UInt8MultiArray raw_scan_msg;
// Heap, and only on a board that actually publishes raw_scan. Held statically
// this was 512 bytes of .bss on every image, including every serial robot whose
// scan leaves over a UART and never touches it. Allocated by initRawScan() when
// the emulator is turned on, never freed -- rcl_publish() reads it for the rest
// of the run.
#define RAW_SCAN_BATCH_CAP 512
static uint8_t *raw_scan_batch = NULL;
static size_t raw_scan_batch_len = 0;
bool raw_scan_pub_ready = false;


void initRawScan(void)
{
    if (!raw_scan_batch)
        raw_scan_batch = (uint8_t *)malloc(RAW_SCAN_BATCH_CAP);
    if (!raw_scan_batch)
        Serial.println("[lidar] no heap for the raw_scan batch — raw_scan off");
}

void onRawScanPacket(const uint8_t *pkt, size_t len)
{
    if (!raw_scan_batch) return;
    if (raw_scan_batch_len + len <= RAW_SCAN_BATCH_CAP)
    {
        memcpy(raw_scan_batch + raw_scan_batch_len, pkt, len);
        raw_scan_batch_len += len;
    }
}

void flushRawScan()
{
    if (raw_scan_batch && raw_scan_batch_len > 0)
    {
        if (raw_scan_pub_ready && state == AGENT_CONNECTED)
        {
            raw_scan_msg.data.data = raw_scan_batch;
            raw_scan_msg.data.size = raw_scan_batch_len;
            raw_scan_msg.data.capacity = RAW_SCAN_BATCH_CAP;
            (void)rcl_publish(&raw_scan_publisher, &raw_scan_msg, NULL);
        }
        raw_scan_batch_len = 0;
    }
}

// A PHYSICAL LD19 on one of the MCU's UARTs, sent to the robot computer as raw_scan --
// the same topic, the same 47-byte packets and the same batch as the emulator, so the
// host's LD19 driver (comm_mode topic) cannot tell the two apart. For a board whose only
// link to the robot computer is micro-ROS: the Arduino UNO Q, where the LD19 is wired to
// the STM32 and the QRB2210 sees nothing but /dev/ttyHS1.
//
// The UART is the platform's to open (lidarUartOpen): nullptr where it has no spare UART
// on that pin, and the firmware then says so rather than publishing an empty topic.
// Whole packets only, synced on the 0x54 0x2C header: a byte stream cut at an arbitrary
// point would leave the host re-syncing on every message.
#if defined(LINO_ZEPHYR) || defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
// zephyr/unoq/fw/src/lidar_uart.cpp; common/lib/lidar/lidar.cpp on the ESP32 family
Stream *lidarUartOpen(int rx_pin, uint32_t baud);
#else
static Stream *lidarUartOpen(int, uint32_t) { return nullptr; }
#endif
#define LD19_PACKET_LEN 47
static Stream *real_lidar = nullptr;
static uint8_t real_lidar_pkt[LD19_PACKET_LEN];
static size_t real_lidar_len = 0;
static uint32_t real_lidar_packets = 0;

#if defined(LINO_ZEPHYR) && defined(LINO_MCU_STATS)
// A diagnostic build only (-DLINO_MCU_STATS): once a second on /mcu_stats, what the STM32
// itself counts, so a scan that stops can be placed -- the LD19 stopped sending, the UART
// lost bytes, or the link to the robot computer did (the MC200, 2026-10-16). Order:
// lidar bytes, lidar dropped, lidar uart errors, ld19 packets parsed, link tx bytes, rx
// bytes, tx full waits, tx dropped, rx dropped, link uart errors, uptime ms.
void lidarUartStats(uint32_t *bytes, uint32_t *dropped, uint32_t *errors);
static rcl_publisher_t mcu_stats_publisher;
static std_msgs__msg__UInt32MultiArray mcu_stats_msg;
static uint32_t mcu_stats_data[11];
static bool mcu_stats_ready = false;
static void publishMcuStats();
#endif

static void pumpRealLidar()
{
    // Bounded: the loop also has a robot to run. 512 bytes is ~22 ms of LD19 at 230400.
    for (int n = 0; n < 512 && real_lidar->available() > 0; n++)
    {
        const int c = real_lidar->read();
        if (c < 0)
            break;
        const uint8_t b = (uint8_t)c;
        if (real_lidar_len == 0 && b != 0x54)
            continue;
        if (real_lidar_len == 1 && b != 0x2C)
        {
            real_lidar_len = (b == 0x54) ? 1 : 0;
            continue;
        }
        real_lidar_pkt[real_lidar_len++] = b;
        if (real_lidar_len == LD19_PACKET_LEN)
        {
            onRawScanPacket(real_lidar_pkt, LD19_PACKET_LEN);
            real_lidar_packets++;
            real_lidar_len = 0;
        }
    }
}

#if defined(LINO_ZEPHYR) && defined(LINO_MCU_STATS)
static void publishMcuStats()
{
    if (!mcu_stats_ready || state != AGENT_CONNECTED)
        return;
    static uint32_t last_ms = 0;
    const uint32_t now = millis();
    if (last_ms && now - last_ms < 1000)
        return;
    last_ms = now;
    struct UartLinkStats ls;
    linkStats(&ls);
    lidarUartStats(&mcu_stats_data[0], &mcu_stats_data[1], &mcu_stats_data[2]);
    mcu_stats_data[3] = real_lidar_packets;
    mcu_stats_data[4] = ls.tx_bytes;      mcu_stats_data[5] = ls.rx_bytes;
    mcu_stats_data[6] = ls.tx_full_waits; mcu_stats_data[7] = ls.tx_dropped;
    mcu_stats_data[8] = ls.rx_dropped;    mcu_stats_data[9] = ls.uart_errors;
    mcu_stats_data[10] = now;
    mcu_stats_msg.data.data = mcu_stats_data;
    mcu_stats_msg.data.size = 11;
    mcu_stats_msg.data.capacity = 11;
    (void)rcl_publish(&mcu_stats_publisher, &mcu_stats_msg, NULL);
}
#endif

// The drivetrain is built in setup() from the env partition, not here. Pins,
// wheel geometry, PID gains, the motor driver type and whether the wheels are
// real or simulated used to be macros, which is why two ESP32 robots differing
// only in wiring needed two firmwares. The flash partition holding those values
// cannot be read during static initialisation, so these are pointers.
//
// Indexed 1..4 through the arrays; the named pointers are what the control loop
// reads, kept so the loop stays legible.
EncoderInterface *motor_encoders[4] = {nullptr, nullptr, nullptr, nullptr};
MotorInterface   *motor_controllers[4] = {nullptr, nullptr, nullptr, nullptr};
PID              *motor_pids[4] = {nullptr, nullptr, nullptr, nullptr};
Kinematics       *kinematics = nullptr;

#define motor1_encoder    (*motor_encoders[0])
#define motor2_encoder    (*motor_encoders[1])
#define motor3_encoder    (*motor_encoders[2])
#define motor4_encoder    (*motor_encoders[3])
#define motor1_controller (*motor_controllers[0])
#define motor2_controller (*motor_controllers[1])
#define motor3_controller (*motor_controllers[2])
#define motor4_controller (*motor_controllers[3])
#define motor1_pid        (*motor_pids[0])
#define motor2_pid        (*motor_pids[1])
#define motor3_pid        (*motor_pids[2])
#define motor4_pid        (*motor_pids[3])

static void initDrivetrain(void)
{
    for (int i = 1; i <= 4; i++)
    {
        motor_encoders[i - 1]    = createEncoder(i);
        motor_controllers[i - 1] = createMotor(i);
        motor_pids[i - 1]        = createPID();
    }
    kinematics = createKinematics();
}

Odometry *odometry = nullptr;

// Pointers, constructed in setup() rather than here. The concrete driver is
// named by the env partition, and the flash partition API is not usable during
// static initialisation -- a global built here would have to be chosen at
// compile time, which is exactly what this removes.
IMUInterface *imu = nullptr;
MAGInterface *mag = nullptr;
// Set in setup() once the name is resolved (config, then env, then the bus).
static bool imu_is_sim = false;
// A robot with no IMU at all: env `imu none` (config `imu: NONE`). Nothing is
// created, initialised, read or published for it -- no /imu/data, no fatal LED --
// and bringup leaves the IMU out of the EKF, so the heading comes from the wheels.
// Not the simulated IMU: on real wheels that reported turns nothing measured.
static bool imu_present = true;
// The same for the magnetometer: env `mag none` (config `mag: NONE`, simulated
// field off) creates, reads and publishes nothing -- no /imu/mag. A robot with no
// IMU usually has no magnetometer either, and a simulated field beside no IMU
// would describe a robot that does not exist.
static bool mag_present = true;
// Which of the two simulated sensors actually ride on the simulated wheels.
// Simulated wheels used to imply a simulated IMU and a simulated magnetometer, full stop --
// right for a bare module with nothing on the bus, wrong for a bare custom
// board (the Yahboom YB-EET01 on the bench: no encoders, a real IMU). Now a
// real sensor that the config or the bus names is initialised even when the
// wheels are simulated, and only the sensors that are themselves sim are
// synthesised from the wheels.
static bool imu_from_wheels = false;
static bool mag_from_wheels = false;

#ifndef BAUDRATE
#define BAUDRATE 921600
#endif

// How long setup() waits for a USB-CDC host before printing (see setup()).
#ifndef BOOT_SERIAL_WAIT_MS
#define BOOT_SERIAL_WAIT_MS 2000
#endif

// How long setup() holds the micro-ROS transport back, repeating the banner, so
// a listener that opens the port after boot still hears which build this is
// (see setup(), just before initUrosTransport()). 0 disables the hold.
#ifndef BANNER_HOLD_MS
#define BANNER_HOLD_MS 4000
#endif

// micro-ROS runs over this port, and at 921600 (1500000 on the GenDrv rig) the
// old 1 KB buffers hold 11 ms and 6.8 ms of wire respectively -- less than half
// a control period. An overrun does not slow the link down, it corrupts an XRCE
// frame, which the agent then discards, which looks like an intermittently
// unreliable robot rather than a buffer that is too small. 4 KB each costs
// 8 KB of an ESP32's 320 KB and makes the failure impossible at these rates.
#ifndef SERIAL_RX_BUFFER
#define SERIAL_RX_BUFFER 4096
#endif
#ifndef SERIAL_TX_BUFFER
#define SERIAL_TX_BUFFER 4096
#endif

// ---------------------------------------------------------------------------
// LED helpers.
//
// Boards without an addressable status LED (e.g. Waveshare GenDrv) set
// #define LED_PIN -1 in their config header. On such boards the helpers
// compile to no-ops so no spurious GPIO is touched and nothing is written.
//
// The guard is positive (enabled when defined && >= 0). The preprocessor
// folds integer constants in #if expressions:
//   - #define LED_PIN 25      -> 25 >= 0  true  -> LED enabled
//   - #define LED_PIN -1      -> -1 >= 0  false -> LED disabled (no wiring)
//   - #define LED_PIN LED_BUILTIN -> LED_BUILTIN is a non-macro identifier
//     (a static const in the core pins_arduino.h), so the preprocessor treats
//     it as 0 -> 0 >= 0 true  -> LED enabled, and digitalWrite(LED_BUILTIN,..)
//     still resolves to the core pin at link time.
//   - LED_PIN undefined       -> disabled (no reference, safe to compile)
// ---------------------------------------------------------------------------
// The pin is read from the env, with the generated header as the fallback -- a
// board is a configuration, not a build (AGENTS.md §10). It used to be a pure
// `#if defined(LED_PIN) && (LED_PIN) >= 0`, which meant that whether a board
// could blink was decided by whichever robot's header the image happened to be
// compiled from: the one pico2 image serving a bench module and an assembled
// robot could light the LED on neither or both, never on the one that has it.
//
// -1 keeps the old meaning exactly: no LED wired, every helper a no-op, no
// spurious GPIO touched. That matters on boards like the Waveshare GenDrv.
#ifndef LED_PIN
#define LED_PIN -1
#endif

static int led_pin = -1;

static inline void ledInit() {
#if defined(PICO_CYW43_SUPPORTED)
    // CYW43 boards (picow/pico2w): the onboard LED hangs off the radio
    // chip, and digitalWrite() to it goes through cyw43_arch_gpio_put(),
    // which blocks ~70 ms per call on the RP2350. Disable the LED
    // completely -- even if LED_PIN or the env `led` key names pin 64 --
    // so no pinMode()/digitalWrite() ever touches CYW43 GPIO.
    led_pin = -1;
    return;
#else
    initMcuEnv();
    const char *value = envGet("led", NULL);
    led_pin = (value && *value) ? (int)strtol(value, NULL, 10) : (int)(LED_PIN);
    if (led_pin < 0)
        return;
    pinMode(led_pin, OUTPUT);
    digitalWrite(led_pin, LOW);
#endif
}

static inline void ledWrite(bool level) {
#if defined(PICO_CYW43_SUPPORTED)
    // See ledInit(): LED disabled on CYW43 boards. No GPIO access at all.
    (void)level;
    return;
#else
    if (led_pin < 0)
        return;
    // Write only on a change. The brake check in moveBase() calls this every
    // control cycle while no /cmd_vel is arriving, and on a CYW43 board
    // (led=64) digitalWrite() goes through cyw43_arch_gpio_put(), which
    // blocks ~70 ms per call on the RP2350 -- that alone capped the control
    // loop at ~13 Hz (raw /odom/unfiltered and /imu/data both ~10 Hz, min
    // gap 79 ms) while the RP2040, whose gpio_put returns at once, ran ~37 Hz.
    // The level is already what the pin holds, so a repeat write is a no-op.
    static bool led_level = false;   // ledInit() drives LOW first
    if (level == led_level)
        return;
    led_level = level;
    digitalWrite(led_pin, level ? HIGH : LOW);
#endif
}

static inline bool ledRead() {
    return led_pin >= 0 && digitalRead(led_pin) == HIGH;
}

// Forward declarations
void flashLED(int n_times);
void rclErrorLoop();
bool syncTime();
static void resyncTime();
struct timespec getTime();
bool createEntities();
bool destroyEntities();
void fullStop();
// The wheels stop and the LiDAR forwarder goes quiet before the first OTA byte.
[[maybe_unused]] static void otaStart() { fullStop(); pauseLidar(); pauseCamBridge(); }
void moveBase();
void publishData();
static void reportSampleAge();
void controlCallback(rcl_timer_t * timer, int64_t last_call_time);
void twistCallback(const void * msgin);
void twistStampedCallback(const void * msgin);

static AppMode app_mode = APP_BASE;

// ---------------------------------------------------------------------------
// RP2040/RP2350 hardware watchdog.
//
// This exists for one specific failure, not as general belt-and-braces. The
// 1200-baud touch is handled inside the core, in SerialUSB::checkSerialReset()
// (arduino-pico cores/rp2040/SerialUSB.cpp): it disables USBCTRL_IRQ, resets
// the USB block, calls reset_usb_boot() -- and then sits in
//
//     while (1); // WDT will fire here
//
// On RP2350 reset_usb_boot() is not the RP2040 ROM call any more; it is
// rom_reboot(REBOOT2_FLAG_REBOOT_TYPE_BOOTSEL | NO_RETURN_ON_SUCCESS, 10, ...),
// declared noreturn and with its result discarded. When that reboot does not
// happen the board stays in that while(1) with USB torn down and its IRQ off:
// still enumerated from the host's side, mute at every baud, and answering no
// control transfer -- which is why the host sees ETIMEDOUT (Errno 110) on the
// DTR ioctl.
//
// The core's comment assumes a watchdog is running. Nothing in this image armed
// one, so there was nothing to fire. Arming it is what makes that comment true:
// a failed BOOTSEL request costs a reboot instead of a walk to the bench.
//
// What the watchdog does NOT do is reach BOOTSEL. It converts the hang into a
// reboot back into THIS application, so the board comes back healthy -- it
// enumerates, it answers a micro-ROS agent -- and still refuses the next touch.
// A 2026-09-19 release matrix hit that on four boards, two RP2040 and two
// RP2350, none of them mute. The recovery is a USB device reset
// (USBDEVFS_RESET, `usbreset.py --vid 2e8a`), after which the very next touch
// succeeds; a RESET button press is the fallback, not the only way back.
// How long the board may stop feeding the watchdog before it is reset, in
// seconds, from the env (`wdt_timeout`; 0 disables). Default 8 s: long enough
// that no normal blocking stretch reaches it -- entity creation over a live
// serial link is well under a second, and SerialUSB::write() gives up on an
// undrained host after 1 s -- and short enough that the recovery is a pause
// rather than an outage.
//
// It is ONE key for both families because it is one question. Until now the
// RP2 armed a hardware watchdog at a hardcoded 8000 ms and the ESP32 armed
// NOTHING: `esp_task_wdt_reset()` sat under `#ifdef WDT_TIMEOUT`, which the
// header generator never emitted, and `esp_task_wdt_init()` was called from
// nowhere at all. So the family with the radio -- the one that can actually
// stall waiting on a network -- was the one with no watchdog.
#define WDT_DEFAULT_SEC 8

static uint32_t wdtSeconds()
{
    uint32_t sec = envU32("wdt_timeout", WDT_DEFAULT_SEC);
    if (sec > 300)          // the config engine's ceiling, and past any sane stall
        sec = 300;
    return sec;
}

#if defined(ARDUINO_ARCH_RP2040)
static inline void wdtBegin()
{
    const uint32_t sec = wdtSeconds();
    if (!sec)
        return;
    // 8388 ms is the RP2040/RP2350 ceiling -- ask for more and the hardware
    // silently takes something else.
    uint32_t ms = sec * 1000UL;
    if (ms > 8388) ms = 8388;
    rp2040.wdt_begin(ms);
    Serial.printf("[wdt] hardware watchdog armed at %lu ms\n", (unsigned long)ms);
}
static inline void wdtFeed()  { rp2040.wdt_reset(); }
#elif defined(ESP32)
#include <esp_task_wdt.h>
static bool wdt_armed = false;
static inline void wdtBegin()
{
    const uint32_t sec = wdtSeconds();
    if (!sec)
        return;
    // panic=true so a stall REBOOTS rather than just logging: an unattended
    // robot that has stopped feeding its watchdog is not going to recover by
    // being told about it.
#if ESP_IDF_VERSION_MAJOR >= 5
    // IDF 5 takes a config, and the core has already started the TWDT, which
    // init refuses (ESP_ERR_INVALID_STATE) and reconfigure changes. Keep the
    // idle-task watch the sdkconfig set up, as IDF 4's second init did.
    esp_task_wdt_config_t cfg = {};
    cfg.timeout_ms = sec * 1000;
    cfg.trigger_panic = true;
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU0
    cfg.idle_core_mask |= 1u << 0;
#endif
#if CONFIG_ESP_TASK_WDT_CHECK_IDLE_TASK_CPU1
    cfg.idle_core_mask |= 1u << 1;
#endif
    esp_err_t err = esp_task_wdt_init(&cfg);
    if (err == ESP_ERR_INVALID_STATE)
        err = esp_task_wdt_reconfigure(&cfg);
    if (err != ESP_OK)
        return;
#else
    if (esp_task_wdt_init(sec, true) != ESP_OK)
        return;
#endif
    if (esp_task_wdt_add(NULL) != ESP_OK)
        return;
    wdt_armed = true;
    Serial.printf("[wdt] task watchdog armed at %lu s\n", (unsigned long)sec);
}
static inline void wdtFeed()
{
    if (wdt_armed)
        esp_task_wdt_reset();
}
#else
static inline void wdtBegin() {}
static inline void wdtFeed()  {}
#endif
// The tool's handles on the same watchdog (tools.h).
void linoWdtBegin(void) { wdtBegin(); }
void linoWdtFeed(void)  { wdtFeed(); }

// An env key read as a boolean. hw_factory has its own copy of this three-liner
// and it stays there: one is file-static in a library, this one is file-static
// in main, and exporting it would put a fourth spelling of `env` in the public
// headers for no gain.

// What this board is running, printed before anything else it does.
//
// Everything that describes the ROBOT now lives in the env partition and can be
// rewritten without a compiler (AGENTS.md §10). What the env deliberately cannot
// describe is the IMAGE -- the ROS 2 distro is fixed at link time, and so is
// every line of code -- so "which build is on this board?" had no answer at all
// from the outside. The only safe assumption was "not the one I just compiled",
// which made a reflash the first step of every run; and a reflash is the one
// step that can brick a robot that is already assembled.
//
// So the board says it, unprompted, in one greppable line:
//
//     [fw] linorobot2_hardware app=base built=2026-09-16 git=6aa607f uid=E66138935F63A22A
//
// `app` is the mode this boot runs (base; tool once the escape opened it), `built`
// is the compile date and `git` the 7-character revision of the tree it came from (a trailing '+' means
// that tree had uncommitted edits, so the revision alone does not identify it).
// The last field names the board: `uid=` where the SILICON can identify itself
// (RP2350, ESP32), `flashid=` on an RP2040, whose only unique id belongs to the
// external flash chip. See identityField() below -- the key is the claim.
// The last two come from firmware/common/build_stamp.py through the build flags.
// scripts/mcu_probe.py parses exactly this line -- keep the key=value shape.
#ifndef FW_GIT_REV
#define FW_GIT_REV "unknown"      // built outside a git tree; say so rather than guess
#endif
#ifndef FW_ROS_DISTRO
#define FW_ROS_DISTRO "unknown"   // no board_microros_distro; never guess one
#endif
#ifndef FW_BUILD_DATE
#define FW_BUILD_DATE "unknown"
#endif
// The distro as one string an image can be searched for. build_prebuilt.py and
// release.yml read it with `strings` to prove the /cmd_vel default (chosen from
// the distro, in setup) is the profile's own. A bare "jazzy" cannot prove it:
// that comparison puts the literal into every image, lyrical ones included.
// Leading NUL guarantees a clean string boundary even when the linker places
// `.rodata.fw_distro_tag` immediately after a non-NUL-terminated binary table
// (observed under espressif32@9.0.0 / GCC 15). Read through a volatile pointer
// so the compiler cannot constant-fold away the prefix.
static const char fw_distro_tag[] = "\0FW_ROS_DISTRO=" FW_ROS_DISTRO;
static inline const char *fwDistro() {
    const char *volatile p = fw_distro_tag;
    return p + sizeof("\0FW_ROS_DISTRO=") - 1;
}
#define FW_DISTRO fwDistro()
// A name for the board, so two identical ones on a bench are telling apart from
// their own output. What can honestly answer differs by family, and the KEY says
// which question was answered -- the two are not interchangeable:
//
//   uid=      identifies the SILICON.
//             RP2350  a real chip id, read from ROM (`rom_func_lookup`,
//                     SYS_INFO_CHIP_INFO), burned into the part.
//             ESP32   the 48-bit eFuse MAC, burned per chip at the factory.
//                     Every variant in the family has one.
//
//   flashid=  identifies the external FLASH chip, not the MCU.
//             RP2040  has no chip id of its own; `pico_get_unique_board_id()`
//                     there returns `flash_get_unique_id()`. It still names this
//                     particular board uniquely, which is what a bench needs --
//                     but it moves if the flash is replaced, and two RP2040s
//                     cannot be told apart by silicon at all. Emitting it under
//                     `uid` would be a lie that looks exactly like the truth, so
//                     it gets its own key and every reader can see the difference.
//
// Writes " <key>=<hex>" into `buf`, or an empty string if the board can answer
// neither. Appending to the banner rather than inserting keeps older parsers
// working, and a reader can test for the key it actually trusts.
#if defined(LINO_ZEPHYR)
extern "C" void linoZephyrUid(char *buf, size_t n);
#endif
static void identityField(char *buf, size_t n)
{
    if (!buf || !n)
        return;
    buf[0] = '\0';
#if defined(ESP32)
    const uint64_t mac = ESP.getEfuseMac();       // 48 bits, factory-burned
    snprintf(buf, n, " uid=%04X%08X",
             (unsigned)((mac >> 32) & 0xFFFF), (unsigned)(mac & 0xFFFFFFFF));
#elif defined(LINO_ZEPHYR)
    // The STM32's 96-bit unique device ID (the UNO Q's MCU), via Zephyr's hwinfo.
    char uid[25];
    linoZephyrUid(uid, sizeof(uid));
    snprintf(buf, n, " uid=%s", uid);
#elif defined(ARDUINO_ARCH_RP2350) || defined(PICO_RP2350)
    snprintf(buf, n, " uid=%s", rp2040.getChipID());      // ROM chip info
#elif defined(ARDUINO_ARCH_RP2040) || defined(PICO_RP2040)
    snprintf(buf, n, " flashid=%s", rp2040.getChipID());  // the FLASH's id, not the MCU's
#else
    (void)n;
#endif
}

// ` radio=` names the board's WIRELESS chip, where an RP2 image can have one: the CYW43
// on a Pico W / Pico 2 W, or the RM2 module on a SparkFun XRP. arduino-pico decides
// "W" at boot (CheckPicoW) and assumes yes whenever it cannot tell, so __isPicoW alone
// proves nothing -- only the radio answering does. Asked once (WLC_GET_REVINFO and the
// MAC from the chip's OTP; the first ioctl powers the chip up and loads its firmware)
// and kept:
//   radio=cyw43439r5:2CCF67E7AFA0   the chip number, its revision, its factory MAC
//   radio=none                      the core found no W (a plain Pico / Pico 2)
//   radio=noanswer(-6)              the core assumed a W and nothing answered
// Seen 2026-10-13: a bench board recorded as a Pico 2 W answered noanswer(-6); a real
// one answered cyw43439r5 with a Raspberry Pi MAC (2c:cf:67). The XRP answers only with
// its env's cyw43_pins (26,29,28,27), which are applied before the radio starts.
#if defined(PICO_CYW43_SUPPORTED)
extern bool __isPicoW;
static void radioField(char *buf, size_t n)
{
    static char cached[48] = "";
    if (!buf || !n)
        return;
    if (!cached[0]) {
        if (!__isPicoW) {
            snprintf(cached, sizeof(cached), " radio=none");
        } else {
            // wlc_rev_info: vendorid deviceid radiorev chiprev corerev boardid boardvendor
            // boardrev driverrev ucoderev bus chipnum ... (uint32 each)
            uint32_t rev[17] = {0};
            const uint32_t get_revinfo = 98 << 1;   // WLC_GET_REVINFO; the driver shifts the ioctl number, low bit = set
            int rc = cyw43_ioctl(&cyw43_state, get_revinfo, sizeof(rev), (uint8_t *)rev, CYW43_ITF_STA);
            uint8_t mac[6] = {0};
            if (rc == 0)
                rc = cyw43_wifi_get_mac(&cyw43_state, CYW43_ITF_STA, mac);
            if (rc == 0 && rev[11] != 0) {
                const unsigned chip = rev[11] == 0xA9AF ? 43439u : (unsigned)rev[11];
                snprintf(cached, sizeof(cached), " radio=cyw%ur%lu:%02X%02X%02X%02X%02X%02X",
                         chip, (unsigned long)rev[3], mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
            } else {
                snprintf(cached, sizeof(cached), " radio=noanswer(%d)", rc ? rc : -1);
            }
        }
    }
    snprintf(buf, n, "%s", cached);
}
#else
static void radioField(char *buf, size_t n)
{
    if (buf && n)
        buf[0] = '\0';   // the ESP32's radio is on the die: its uid= is the radio's MAC already
}
#endif

// The banner line itself, without the newlines: the serial console prints it
// and syslog carries it (announceBanner), and both must say the same thing.
//
// `envcrc=` is the CRC-32 of the env block it booted with (0: none), which is how
// the uploader learns that an env it sent over the air took.
// `envota=1` (ESP32/S3 only: the Wi-Fi transport boards) says this image takes an env block over the air (ArduinoOTA's
// filesystem command lands in the env, see firmware/common/lib/wifi/ota.cpp).
// The OTA uploader reads it to refuse an image that does not: sending an env to
// one would be lost, and installing such an image over the air on an ESP32 with
// the retagged partition table leaves the board unable to find its env at all.
static void formatBanner(char *buf, size_t n)
{
    char ident[32];
    identityField(ident, sizeof(ident));
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
    const char *envota = " envota=1";
#else
    const char *envota = "";
#endif
    // The address it has on Wi-Fi, once it has one: a USB flash hears the banner
    // over the cable and so learns where the robot will be after it is unplugged.
    char ip[24] = "";
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
    if (wifiWanted() && WiFi.status() == WL_CONNECTED)
        snprintf(ip, sizeof(ip), " ip=%s", WiFi.localIP().toString().c_str());
#endif
    char radio[48];
    radioField(radio, sizeof(radio));
    snprintf(buf, n, "[fw] linorobot2_hardware app=%s distro=%s built=%s git=%s%s%s envcrc=%08lX%s%s%s",
             toolName(app_mode), FW_DISTRO, FW_BUILD_DATE, FW_GIT_REV, ident, envota,
             (unsigned long)mcuEnvCrc(), ip, radio,
             mcuEnvValid() ? "" : " (env blank or invalid - using header defaults)");
}

// The banner over syslog, for a board that is on Wi-Fi and not on USB: once the
// first USB flash is done the board leaves the computer, and this line is how the
// robot computer learns which board is where (the sender's address), what it runs
// and that it is alive. Every 2 s for the first 30 s -- syslog() drops lines until
// the radio has associated, and a probe should not wait a minute after a boot --
// then every 60 s, so a cockpit started later learns the board within a minute.
// A no-op without a radio, a syslog server or an association (syslog() decides).
// The watchdog feed handed to the OTA responder (ota.h): wdtFeed() is inline.
static void otaFeedWatchdog(void) { wdtFeed(); }

static void announceBanner(void)
{
    static uint32_t last = 0;
    const uint32_t now = millis();
    const uint32_t period = now < 30000 ? 2000 : 60000;
    if (last && (now - last) < period)
        return;
    last = now ? now : 1;
    char line[288];   // longest: 24-digit uid + ip + radio + the env-blank note, ~250
    formatBanner(line, sizeof(line));
    syslog(LOG_NOTICE, "%s", line);
}

static void printBanner(void)
{
    // distro is here and not in the env partition because it cannot be there:
    // it picks the micro_ros library at link time (AGENTS.md §10). It is also
    // the only field that distinguishes the two halves of the release matrix,
    // so mcu_probe.py needs it to avoid calling a jazzy board up_to_date on a
    // lyrical run.
    // The identity field is appended, not inserted: scripts/mcu_probe.py parses
    // this line as key=value pairs, and older hosts reading a newer board must
    // keep working.
    char line[288];   // longest: 24-digit uid + ip + radio + the env-blank note, ~250
    formatBanner(line, sizeof(line));
    Serial.printf("\n%s\n", line);
}

// Why the board restarted. The ROM banner cannot answer this: it prints
// `rst:0xc (SW_CPU_RESET)` for a panic, for a brownout and for a plain
// esp_restart() alike, and the brownout handler's own message is routinely lost
// because the supply is collapsing while it tries to send it. So a board that
// browns out the instant the Wi-Fi PHY powers up boot-loops with NOTHING on the
// console after the last line the app printed -- which reads as a firmware hang
// at exactly that line and sends the reader into the code. It cost a long
// session on 2026-09-16 to identify from the outside; esp_reset_reason() says
// it in one word, so the board now says it unprompted, every boot.
static void printResetReason(void)
{
#ifdef ESP32
    const char *why;
    switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  why = "power-on";                       break;
    case ESP_RST_EXT:      why = "external reset pin";             break;
    case ESP_RST_SW:       why = "software restart";               break;
    case ESP_RST_PANIC:    why = "PANIC (exception/abort)";        break;
    case ESP_RST_INT_WDT:  why = "interrupt watchdog";             break;
    case ESP_RST_TASK_WDT: why = "task watchdog";                  break;
    case ESP_RST_WDT:      why = "other watchdog";                 break;
    case ESP_RST_DEEPSLEEP: why = "deep sleep wake";               break;
    case ESP_RST_BROWNOUT: why = "BROWNOUT - the supply sagged, "
                                 "not a firmware fault";           break;
    case ESP_RST_SDIO:     why = "SDIO";                           break;
    default:               why = "unknown";                        break;
    }
    Serial.printf("[boot] last reset: %s\n", why);
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
    Serial.printf("[boot] cpu %u MHz\n", (unsigned)getCpuFrequencyMhz());
    // ESP_ERR_INVALID_STATE (259) is the NORMAL answer on this core: the Arduino
    // framework already releases the controller when no BT stack is linked, so
    // there is nothing left to hand back. Measured on the GenDrv 2026-09-20 --
    // heap 243492 before and after. The call stays as a guard in case a future
    // core stops doing it; it must not read as a fault when it is working.
    if (bt_release_err == ESP_OK && bt_heap_after > bt_heap_before)
        Serial.printf("[mem] Bluetooth controller released: %lu KB of DRAM back "
                      "(heap %lu -> %lu)\n",
                      (unsigned long)((bt_heap_after - bt_heap_before) / 1024),
                      (unsigned long)bt_heap_before, (unsigned long)bt_heap_after);
    else if (bt_release_err == ESP_ERR_INVALID_STATE)
        Serial.printf("[mem] heap %lu bytes (Bluetooth already released by the core)\n",
                      (unsigned long)bt_heap_after);
    else
        Serial.printf("[mem] heap %lu bytes (Bluetooth release returned %d)\n",
                      (unsigned long)bt_heap_after, (int)bt_release_err);
#endif
#endif
}

// Rate-limited reporter for the RCSOFTCHECK macro above. Serial is the
// micro-ROS link on most boards, so a message there would corrupt the stream
// it is describing -- syslog goes out over Wi-Fi when there is any, and the
// counter is reported on the next boot line otherwise.
static uint32_t rc_soft_fails = 0;
static int32_t  rc_soft_last_line = 0;
static int32_t  rc_soft_last_code = 0;

void rcSoftFail(int line, int code)
{
    rc_soft_fails++;
    diagCount(DIAG_PUBFAIL);
    rc_soft_last_line = line;
    rc_soft_last_code = code;
    EXECUTE_EVERY_N_MS(1000, {
        syslog(LOG_WARNING, "rcl call failed %lu times, last main.cpp:%ld rc=%ld",
               (unsigned long)rc_soft_fails, (long)rc_soft_last_line,
               (long)rc_soft_last_code);
    });
}

void setup() 
{
    // The motors first, before anything else in setup(): every pin of every
    // motor driven to its stop state (default_motor.h motorPinLow). Until this
    // line they are floating inputs, and the banner, the reset reason, the board
    // init and an RP2's USB wait used to come first -- seconds of a real robot's
    // bridges reading noise (user, 2026-10-08: "For real robots, the motor output
    // must be initialized to stop immediately"). The env loads on first use, so
    // the robot's own pins and driver are already known here. What the chip does
    // before setup() -- ROM boot, the bootloader -- only pull-downs on the board
    // can cover.
    initDrivetrain();
    ledInit();

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
    // CLOCK_REALTIME back to 0, before the transport's first exchange. micro-ROS
    // keeps its own time on this clock (uxr_nanos/uxr_millis), and the ESP32 keeps
    // it across every reset that is not a power-on: esp_restart, the watchdogs,
    // the USB reset esptool flashes a native-USB board with. Its time-sync request
    // carries the client's seconds as an int32, so a clock past 2^31 s wraps in the
    // request and the epoch the session hands back is exactly 2^31 s off -- and it
    // stays there, since that wrong epoch is itself past 2^31 s. Firmware up to
    // rc-20261030.2 wrote the epoch into this clock (clock_settime); a bench ESP32-S3 DevKit
    // fell into that state at a reconnect on 2026-10-30 and kept it through two
    // reflashes: every stamp read -354031864 s, robot_localization's EKF threw
    // "cannot store a negative time point" on the first message, and /odom never
    // came up, on serial and on Wi-Fi. The clock is no longer written (syncTime()); this
    // clears what an earlier boot or an older image left in it.
    {
        struct timeval tv0 = {0, 0};
        settimeofday(&tv0, NULL);
    }

    // Hand back the Bluetooth controller's DRAM. Nothing in this firmware uses
    // Bluetooth -- there is no BT stack, no BLE, no pairing, not one reference
    // anywhere in the tree -- but the ESP32 reserves roughly 64 KB of DRAM for
    // its controller whether or not it is ever initialised. On a chip whose
    // DRAM is fixed at 320 KB by the linker script and the silicon, and cannot
    // be enlarged by any build setting, that is a fifth of the budget held for
    // a radio we never switch on.
    //
    // It must happen before anything else claims heap, and it is irreversible
    // for this boot -- which is exactly right here: a board that finds it needs
    // Bluetooth has bigger problems than this call.
    // Measured here and PRINTED later: Serial.begin() has not run yet, so a
    // printf at this point goes nowhere -- which is exactly what happened the
    // first time this shipped, and the release looked like it had not worked.
    {
        const uint32_t before = ESP.getFreeHeap();
        bt_release_err = esp_bt_controller_mem_release(ESP_BT_MODE_BTDM);
        bt_heap_before = before;
        bt_heap_after = ESP.getFreeHeap();
    }
#endif

    // Which application this boot runs (tools.h toolSelect: base, or the tool after a
    // restart into it), decided before anything is sized for it. The 4+4 KB UART rings below exist to carry
    // micro-ROS traffic; a diagnostic that prints a line a second needs neither,
    // and in a unified image that memory would otherwise be spent in every mode.
#if LINO_CONSOLE_SELECTABLE
    // Which port is the console -- decided by the env before the first print,
    // so even the banner lands where this board's USB actually is.
    lino_console.selectFromEnv();
#endif
    app_mode = toolSelect();
    bool micro_ros = (app_mode == APP_BASE);
    // Base's message buffers, the executor and the odometry estimator are
    // allocated only when the base app is the one booting. As statics they
    // were ~2.3 KB of .bss charged to every app in the unified image -- a
    // diagnostic tool that never publishes still paid for them -- and on
    // esp32_lyrical that segment is at its limit. Built once, never freed.
    // The Odometry constructor now also runs after the env partition is
    // readable, which its static-init incarnation could not (see
    // applyEnvCovariance). calloc reproduces the zeroed .bss they had.
    if (micro_ros) {
        odom_msg    = (nav_msgs__msg__Odometry *)calloc(1, sizeof(*odom_msg));
        imu_msg     = (sensor_msgs__msg__Imu *)calloc(1, sizeof(*imu_msg));
        mag_msg     = (sensor_msgs__msg__MagneticField *)calloc(1, sizeof(*mag_msg));
        battery_msg = (sensor_msgs__msg__BatteryState *)calloc(1, sizeof(*battery_msg));
        range_msg   = (sensor_msgs__msg__Range *)calloc(1, sizeof(*range_msg));
        executor    = (rclc_executor_t *)calloc(1, sizeof(*executor));
        odometry    = new Odometry();
        if (!odom_msg || !imu_msg || !mag_msg || !battery_msg || !range_msg
            || !executor || !odometry) {
            Serial.println("[base] out of memory for the base app's buffers");
            rclErrorLoop();
        }
    }
#ifdef ESP32
    Serial.end();
    if (micro_ros) {
        Serial.setRxBufferSize(SERIAL_RX_BUFFER);
        // The TX ring too, on every Serial that has one: a UART, and the S3's
        // USB-Serial/JTAG (HWCDC, ARDUINO_USB_MODE=1). Only TinyUSB's USBCDC
        // (USB_MODE=0) has no setTxBufferSize. HWCDC's default ring is 256
        // bytes, ~7 ms of this link, and when the host is slow to poll it,
        // HWCDC::write() decides the port is disconnected and overwrites queued
        // bytes. A lost XRCE frame then leaves a reliable publisher (battery,
        // sonar) waiting RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT for its
        // acknowledgement: the S3's 1.007 s /odom stalls under Nav2 (stamp and
        // receive time both jumped 1.007 s; none in topic-only runs).
#if !defined(ARDUINO_USB_CDC_ON_BOOT) || !ARDUINO_USB_CDC_ON_BOOT || ARDUINO_USB_MODE
        Serial.setTxBufferSize(SERIAL_TX_BUFFER);
#endif
    }
#endif
    // The rate is an env key, not a build setting. A released image is built
    // for an MCU, not for a robot (scripts/build_prebuilt.py), so the one thing
    // that must match the agent on the other end of the cable cannot be baked
    // in: a GenDrv carrying four I2C sensors at 50 Hz needs 1.5 Mbaud, a bare
    // DevKit is fine at 921600, and both run the same binary. BAUDRATE from the
    // generated header stays the fallback for a board with a blank env.
    Serial.begin(envU32("baud", BAUDRATE));
    // The second UART, when the env names a pin for it (diag_tx). Opened
    // this early so a boot that never reaches the agent still reports.
    if (micro_ros) diagBegin();

    // Wait briefly for a host to open the port, on boards whose Serial IS the
    // USB device.
    //
    // On an ESP32 with a USB-UART bridge the bridge stays enumerated across a
    // reset, so the boot lines land in whatever monitor is attached. On an
    // RP2040/RP2350 -- and an S3 with CDC-on-boot -- the port IS the MCU: it
    // disappears on reboot, reappears about a second later, and everything
    // written before the host opens it is discarded by the core. That silently
    // made the most useful output in this firmware unobservable: the banner, the
    // reset reason and the I2C listing are all printed in the first
    // milliseconds, and any monitor, including our own flasher, connects long
    // after them. It reads as a firmware that prints nothing.
    //
    // Bounded, so a robot that boots with nothing attached loses at most this
    // much; `boot_serial_wait` in the env sets it (0 disables the wait).
#if defined(ARDUINO_ARCH_RP2040) || defined(ARDUINO_ARCH_RP2350) || defined(ARDUINO_USB_CDC_ON_BOOT)
    {
        const uint32_t wait_ms = envU16("boot_serial_wait", BOOT_SERIAL_WAIT_MS);
        for (uint32_t t0 = millis(); !Serial && (millis() - t0) < wait_ms; )
            delay(10);
        if (Serial)
            delay(50);   // let the host's terminal finish opening before the first line
    }
#endif
    printBanner();
    printResetReason();

    // I2C bus and any GPIO the board must drive at boot. This replaced the
    // BOARD_INIT macro, which was a block of setup() pasted into the config
    // header -- see firmware/common/lib/board_init. Note the bus pins were
    // only ever honoured through that macro, so a config carrying SDA_PIN /
    // SCL_PIN and no BOARD_INIT silently ran the bus on the core defaults.
    initBoard();

    // initDrivetrain() ran first thing in setup() -- see there. fullStop() and the
    // control loop both dereference what it built.
    // Read once. Every use below -- the sensor path, the pose reset, the control
    // loop -- asks this rather than the compiler, so one image serves a bare
    // bench module and the same board with an IMU on it.
    sim_wheels = wheelsAreSim();
#ifdef HAS_DUAL_CORE
    dual_core = envFlag("dual_core", DUAL_CORE_DEFAULT);
    // Dual core is the SERIAL robot's tool: it takes moveBase() off the core
    // that services micro-ROS, and on the GenDrv over 1.5 Mbaud with four real
    // sensors that is the difference between 43 and 49 Hz. It is not for a
    // robot with the radio on. controlTask's critical section disables
    // interrupts on core 0, where the Wi-Fi driver and lwIP live; measured
    // with wifi=1 the same binary froze inside a publish for 6 s and dropped
    // /imu/data_raw to 4 Hz. So the radio wins: wifi=1 or transport=udp4
    // means single core, whatever dual_core says.
    if (dual_core && wifiWanted()) {
        dual_core = false;
        Serial.println("[core] dual_core=1 ignored: the radio is on (wifi=1 or "
                       "transport=udp4). Dual core is for a serial robot with "
                       "wifi=0.");
    }
    Serial.printf("[core] control loop on %s\n",
                  dual_core ? "core 0 (dual core)" : "the micro-ROS core");
#endif

    initWifis();
    // After initWifis, not before: the syslog server address comes out of the
    // env partition, and there is nowhere to send a log line until the radio is
    // associated anyway.
    initSyslog();
    // Only when the radio actually came up. ArduinoOTA.begin() ends in lwIP
    // (mDNS + a UDP socket) and asserts the same way syslog did when there is
    // no tcpip thread. initWifis() returns early for a serial robot, so this
    // used to abort every ESP32 that flashed a released image -- which compiles
    // OTA in, because the image is built from a Wi-Fi robot's config.
    if (wifiWanted()) {
        initOta(otaStart, otaFeedWatchdog);
        initPing(formatBanner);
    }

    // Everything above is what every application needs: the bus, the drivetrain,
    // the radio, a log sink. Everything below it is micro-ROS, which only the
    // robot firmware uses -- so a tool takes over here.
    // One mode: base waits a moment for the tool's escape before it starts micro-ROS
    // (tools.h toolEscape). Typed `tool` + Enter, or "lino-tool" -- the tool this boot.
    if (micro_ros && toolEscape()) {
        app_mode = APP_TOOL;
        micro_ros = false;
    }
    if (!micro_ros) {
        // The tool (tools.cpp) tees its console to syslog on a Wi-Fi robot itself; the
        // base application never does: on a serial robot its console carries micro-ROS.
        toolSetup();
        return;
    }
    // Which IMU and magnetometer this board has is read from the env partition,
    // falling back to what the config was generated for. This is the first use
    // of the env, so initMcuEnv() runs here -- it is safe now and was not during
    // static initialisation.
    initMcuEnv();
    // A robot with real wheels must NEVER run any simulated sensor, battery,
    // barometer, sonar, or LiDAR -- enforce real-only mode before any sensor init.
    if (!sim_wheels) {
        envSetRealOnly(true);
    }
    // Before anything asks for a topic name or stamps a frame. The compiled-in
    // TOPIC_PREFIX stays the fallback for a board with a blank env.
    envPrefixInit(TOPIC_PREFIX "");
    const char *imu_name = envGet("imu", defaultIMUName());
    const char *mag_name = envGet("mag", defaultMAGName());

    // On a real robot, ask the bus before believing the config.
    //
    // The names above are a description of the robot written by a human, and the
    // failure mode when that description is wrong is the worst one this firmware
    // has: imu->init() returns false, setup() enters the fatal `flashLED(3)`
    // loop, and the board never reaches micro-ROS at all -- so the Cockpit sees
    // a board that will not connect and nothing that says why. Meanwhile the
    // i2c_detect application, two flash pages away in this same image, could
    // have read the right answer off the bus in 30 ms.
    //
    // So it reads it here. Detection wins over the configured name when this
    // image carries a driver for what answered, because the bus is the ground
    // truth and the YAML is a claim about it -- and the override is printed, so
    // a config that disagrees with the hardware is visible rather than silently
    // routed around.
    //
    // Skipped only on a board that is sim all the way through: no wheels, no
    // IMU, no magnetometer. That is the bare bench module, where the bus is
    // empty by definition and the simulated IMU is computed from the simulated
    // wheels anyway.
    //
    // Keying this on wheelsAreSim() alone was wrong, and the bench board that
    // exists to test this feature is exactly the counter-example: an RP2350 with
    // a real MPU6050 on GP0/GP1 and no drivetrain at all. Real sensors are a
    // fact about the BUS; simulated wheels are a fact about the drivetrain.
    // `i2c_scan` in the env forces the answer either way.
    // `none` counts as simulated here: nothing real on the bus to look for.
    const bool all_sim = wheelsAreSim()
                          && (strcasecmp(imu_name, "sim") == 0 || strcasecmp(imu_name, "none") == 0)
                          && (strcasecmp(mag_name, "sim") == 0 || strcasecmp(mag_name, "none") == 0);
    // `none` is a statement, not a guess: the probe may not adopt a chip for it.
    // And a probe that finds nothing turns the name into `none` (i2c_probe.cpp):
    // an empty bus is a robot without an IMU or magnetometer, not an error.
    if (envFlag("i2c_scan", !all_sim))
        i2cProbeSelect(strcasecmp(imu_name, "none") != 0 ? &imu_name : nullptr,
                       strcasecmp(mag_name, "none") != 0 ? &mag_name : nullptr);
    // AUTO that nobody resolved -- the probe switched off (`i2c_scan 0`) -- is not
    // a licence to simulate: createIMU() would make a SimIMU of a name it does not
    // know. Nothing decided means nothing there.
    if (strcasecmp(imu_name, "auto") == 0) imu_name = "none";
    if (strcasecmp(mag_name, "auto") == 0) mag_name = "none";
    imu_present = (strcasecmp(imu_name, "none") != 0);
    mag_present = (strcasecmp(mag_name, "none") != 0);

    if (imu_present) {
        imu = createIMU(imu_name);
        if (!imu) {
            imu_present = false;
            Serial.println("[imu] real-only mode refused simulated IMU -- /imu/data disabled");
        }
    } else
        Serial.println("[imu] none: this robot has no IMU -- /imu/data is not published");
    if (mag_present) {
        mag = createMAG(mag_name);
        if (!mag) {
            mag_present = false;
            Serial.println("[mag] real-only mode refused simulated MAG -- /imu/mag disabled");
        }
    } else
        Serial.println("[mag] none: this robot has no magnetometer -- /imu/mag is not published");
    // Which driver was actually built, after the probe has had its say. The
    // simulated IMU has no gyro of its own, so the loop below takes yaw rate
    // from the odometry instead -- that used to be `#ifdef USE_SIM_IMU`, which
    // asked the BUILD a question only the boot can answer, and got it wrong on
    // any board whose IMU was chosen by detection rather than by the config.
    imu_is_sim = (strcasecmp(imu_name, "sim") == 0);

    // A real magnetometer answered the bus, or simulated wheels are synthesising a
    // field to calibrate against. Either way there is something to publish; a
    // SimMAG standing in for absent hardware has nothing to say and the topic
    // stays off the wire.
    publish_mag = mag_present && envFlag("pub_mag",
                              (strcasecmp(mag_name, "sim") != 0) || sim_wheels);

    imu_from_wheels = sim_wheels && imu_is_sim;
    mag_from_wheels = mag_present && sim_wheels && (strcasecmp(mag_name, "sim") == 0);
    if (sim_wheels) {
        // The simulated IMU and magnetometer are computed from the simulated
        // wheels; prepare the two messages whether or not they end up used.
        sim_imu.initMsgs(*imu_msg, *mag_msg);
    }
    if (imu_present && !imu_from_wheels) {
        if (!imu->init())
        {
            if (sim_wheels) {
                // A bare board whose IMU did not answer is still a working
                // simulated robot; say so loudly and carry on with the
                // simulation rather than trapping the board before it connects.
                Serial.println("[imu] init FAILED on a simulated-wheel board - falling back to the simulated IMU");
                syslog(LOG_INFO, "%s IMU init failed, simulated IMU instead %lu", __FUNCTION__, millis());
                imu_from_wheels = true;
                imu_is_sim = true;
            } else {
                Serial.println("IMU init failed");   // take IMU failure as fatal
                syslog(LOG_INFO, "%s IMU init failed %lu", __FUNCTION__, millis());
                while (1)
                {
                    flashLED(3); // flash 3 times
                    runWifis();
                    runOta();
                }
            }
        }
    }
    if (mag_present && !mag_from_wheels) {
        if (!mag->init())
        {
            if (sim_wheels) {
                Serial.println("[mag] init FAILED on a simulated-wheel board - falling back to the simulated field");
                syslog(LOG_INFO, "%s MAG init failed, simulated field instead %lu", __FUNCTION__, millis());
                mag_from_wheels = true;
            } else {
                Serial.println("MAG init failed");   // take mag failure as fatal
                syslog(LOG_INFO, "%s MAG init failed %lu", __FUNCTION__, millis());
                while (1)
                {
                    flashLED(4); // flash 4 times
                    runWifis();
                    runOta();
                }
            }
        }
    }
    initBattery();
    // Simulation mode masks the sonar. `sim_ld19` is read directly rather than
    // waiting for sim_lidar_on below, because initRange() has to happen before
    // the LiDAR block and the answer is the same either way.
    const bool sonar_simd = !envRealOnly() && (sim_wheels || envFlag("sim_ld19", SIM_LD19_DEFAULT));
    initRange(!sonar_simd);
    // The 8x8 ToF, read here only when the config put it on this board's I2C bus
    // (tof_addr, mcu_env.py: 0 for none, for one on the robot computer's USB, and under
    // simulation mode, where the host renders it). Masked like the sonar.
    tof_present = !sonar_simd && initTof((uint8_t)envInt("tof_addr", 0));
    env_present = initEnv();
    // Three states, carried by one optional env key:
    //
    //   key absent  auto    -- publish what answered the I2C probe
    //   pub_x=0     disable -- never publish, even though the chip is there.
    //                          Six publishers at 50 Hz do not fit through a
    //                          921600 serial link, so this is a real knob.
    //   pub_x=1     enable  -- publish even if the probe missed it, so a wiring
    //                          fault reads as a dead topic rather than as a
    //                          topic that was never configured.
    publish_env = envFlag("pub_env", env_present);
    publish_battery = envFlag("pub_battery", batteryPresent());
    {
        float pct = envFloat("bat_dip", BATTERY_DIP_PCT);
        if (pct < 0.1f) pct = 0.1f;          // a 0 % threshold logs every sample
        if (pct > 50.0f) pct = 50.0f;
        battery_dip = 1.0f - pct / 100.0f;
    }
    best_effort = envFlag("best_effort", true);
    {
        // Runtime selection, not compile-time: the env partition's
        // `stamped_cmd_vel` (written by the flasher / host_firmware from the
        // run's ROS distro) decides Twist vs TwistStamped, so one native
        // binary serves Jazzy, Lyrical and Rolling. Only a legacy
        // distro-stamped image (FW_ROS_DISTRO=jazzy/lyrical/rolling) falls
        // back to its stamp when the env is unset; a native image
        // (FW_ROS_DISTRO=native) defaults to unstamped Twist, the
        // backward-compatible default, and the env writers always set it.
        const char *d = FW_DISTRO;
        const bool unstamped = !strcmp(d, "humble") || !strcmp(d, "iron") || !strcmp(d, "jazzy");
        const bool stamped_default = strcmp(d, "native") && strcmp(d, "unknown") ? !unstamped : false;
        stamped_cmd_vel = envFlag("stamped_cmd_vel", stamped_default);
    }
    if (env_present)
    {
        pressure_msg.header.frame_id = micro_ros_string_utilities_set(pressure_msg.header.frame_id, envPrefixed("base_link"));
        temperature_msg.header.frame_id = micro_ros_string_utilities_set(temperature_msg.header.frame_id, envPrefixed("base_link"));
        humidity_msg.header.frame_id = micro_ros_string_utilities_set(humidity_msg.header.frame_id, envPrefixed("base_link"));
        // { pressure Pa^2, temperature C^2, humidity (0..1)^2 }. The env wins;
        // the macro, where a build defines one, is the fallback.
        {
            float env_cov[3] = {0.0f, 0.0f, 0.0f};
            bool have_cov = false;
            have_cov = envFloatVec("env_cov", env_cov, 3);
            if (have_cov)
            {
                pressure_msg.variance = env_cov[0];
                temperature_msg.variance = env_cov[1];
                humidity_msg.variance = env_cov[2];
            }
        }
        syslog(LOG_INFO, "%s %s ready @ 1Hz %lu", __FUNCTION__, envHasHumidity() ? "BME280" : "BMP280", millis());
    }
    else
    {
        syslog(LOG_WARNING, "%s BMP280/BME280 not found (0x76/0x77) %lu", __FUNCTION__, millis());
    }
    // The globals read their env here, not in their constructors: static
    // initialisation runs before the flash partition API is usable. The frames
    // go on for the same reason, and must: under a topic_prefix a message
    // stamped "odom" names a frame absent from this robot's own TF tree, and
    // the EKF drops every one of them without a word (two-robot bench,
    // 2026-09-21).
    odometry->applyEnvCovariance();
    odometry->applyEnvFrames();
    if (!imu_from_wheels && imu) imu->applyEnvFrames();
    if (!mag_from_wheels && mag) mag->applyEnvFrames();
    // The SIMULATED sonar fills range_msg field by field and never touches the
    // header, so without this it published an empty frame_id -- a Range that no
    // consumer can place anywhere. The real path overwrites the whole message
    // from getRange(), which carries the same frame, so setting it here is
    // right for both. (Empty on every simulation-mode board until 2026-09-21; nothing
    // in the pipeline subscribes to /sonar yet, which is why it went unseen.)
    if (range_msg)
        range_msg->header.frame_id =
            micro_ros_string_utilities_set(range_msg->header.frame_id, envPrefixed("sonar_link"));
    initLidar(); // after wifi connected
    initCamBridge();
    sim_lidar_on = !envRealOnly() && !lidarForwardingActive() && envFlag("sim_ld19", SIM_LD19_DEFAULT);
    // The emulator is built only when simulation mode asks for it. As a static
    // object its 176 bytes sat in .bss on every board, real LiDAR or not; on
    // esp32_lyrical that segment is at its limit. Built once, never freed.
    if (sim_lidar_on && !sim_ld19)
        sim_ld19 = new SimLD19();
    if (sim_lidar_on && !sim_ld19)
    {
        Serial.println("[lidar] out of memory for the LD19 emulator -- running without it");
        sim_lidar_on = false;
    }
    if (sim_lidar_on)
    {
        // The mode, before begin(): it decides whether a UART is opened, which
        // sink is armed and how many packets a step() may emit.
        sim_lidar_comm = SimLD19::parseCommMode(envGet("lidar_comm", NULL),
                                                  SimLD19::parseCommMode(LIDAR_COMM_DEFAULT,
                                                                          SimLD19::COMM_SERIAL));
        sim_ld19->setCommMode(sim_lidar_comm);
        Serial.printf("[lidar] comm=%s (default %s)\n",
                      sim_lidar_comm == SimLD19::COMM_SERIAL ? "serial"
                      : sim_lidar_comm == SimLD19::COMM_UDP ? "udp" : "topic",
                      LIDAR_COMM_DEFAULT);
        if (sim_lidar_comm == SimLD19::COMM_TOPIC)
        {
            initRawScan();
            sim_ld19->setPacketCallback(onRawScanPacket);
        }
        // Where on the robot the scan is taken from: geometry.laser.x, the
        // same number the URDF puts the laser frame at.
        {
            const char *x_env = envGet("lidar_x", NULL);
            if (x_env && *x_env)
                sim_ld19->setOffsetX((float)atof(x_env));
        }
        // Which pin the simulated scan goes out of, and how fast, are wiring
        // facts about one board -- so they come from the env with the generated
        // header as the fallback, like every other pin. -1 means no UART: the
        // scan then leaves over UDP or micro-ROS instead.
        const int rx = envInt("lidar_rx", LIDAR_RXD);
        if (rx >= 0)
            sim_ld19->begin(rx, envU32("lidar_baud", LIDAR_BAUDRATE));
        else
            sim_ld19->begin();
    }
    else
    {
        Serial.println("[lidar] sim_ld19=0: the LiDAR emulator is off (a real LiDAR on this robot)");
        const int rx = envInt("lidar_rx", LIDAR_RXD);
        const bool topic = SimLD19::parseCommMode(envGet("lidar_comm", NULL),
                               SimLD19::parseCommMode(LIDAR_COMM_DEFAULT, SimLD19::COMM_SERIAL))
                           == SimLD19::COMM_TOPIC;
        if (topic && rx >= 0)
        {
            const uint32_t baud = envU32("lidar_baud", LIDAR_BAUDRATE);
            real_lidar = lidarUartOpen(rx, baud);
            if (real_lidar)
            {
                initRawScan();
                Serial.printf("[lidar] a real LD19 on pin %d at %lu baud -> raw_scan\n",
                              rx, (unsigned long)baud);
            }
            else
                Serial.printf("[lidar] lidar_comm=topic with lidar_rx=%d, but this board has no "
                              "UART for that pin -- no raw_scan\n", rx);
        }
    }

    // /sonar: a real HC-SR04 if the env named both pins, else the simulated
    // cone when the emulator is running to raycast it. `sim_sonar` can turn
    // the simulated one off on a bench that does not want it; it cannot
    // conjure one without the emulator.
    safety_stop_on = envFlag("safety_stop", lidarForwardingActive());
    safety_stop_range = (float)atof(envGet("safety_stop_m", "0.30"));
    {
        const double sd = atof(envGet("ori_sd", "0.01"));
        ori_var_mag = (sd > 0.0) ? sd * sd : 1.0e-4;
    }
    rpm_track_voltage = envFlag("rpm_track_voltage", false);
    stall_detect_on = envFlag("stall_detect", false);
    stall_ms = (uint16_t)constrain(atoi(envGet("stall_ms", "1500")), 200, 10000);
    stall_rpm_floor = (float)atof(envGet("stall_rpm_floor", "5.0"));
    // The simulated cone when anything is simulated, the real sensor only on a
    // robot that is entirely real. rangePresent() is already false in simulation mode
    // -- initRange() dropped the pins -- so this cannot drive hardware either
    // way; it decides what, if anything, /sonar carries.
    range_sim = sim_lidar_on && envFlag("sim_sonar", true);
    publish_range = rangePresent() || range_sim;
    Serial.printf("[range] /sonar %s\n",
                  !publish_range ? "off (no sonar pins, no emulator)"
                  : range_sim ? "simulated (raycast from the sim LiDAR room)"
                               : "from the HC-SR04");

    if (battery_msg) *battery_msg = readBattery();   // null for a tool app
    prev_voltage = battery_msg->voltage;

    // HOLD THE TRANSPORT, REPEATING THE BANNER, so the board's own word on which
    // build it runs is actually heard (user, 2026-09-25).
    //
    // The banner is printed once, in the first milliseconds, and nobody was
    // listening: on an RP2 the port IS the MCU and re-enumerates on every boot,
    // and in a bench cell the node only reappears after the tty watcher re-attaches
    // it, 2-3 s later -- past boot_serial_wait's 2 s, so the line went to nobody on
    // every flash. The GenDrv missed it too. The flasher then logged "flashed and
    // verified" with `banner_confirmed: false`, which verified the bytes it wrote
    // and not what the board is running.
    //
    // So: before the transport owns the port, repeat the banner every 500 ms for
    // `banner_hold` ms (env; 0 disables). Any listener that opens inside the
    // window catches a whole line. It MUST end before initUrosTransport(): once
    // XRCE frames are on this port, text would be noise in the agent's stream.
    // Base application only -- the tools start no transport. Before wdtBegin(),
    // so no watchdog is armed yet; the robot is not driving during setup().
    if (micro_ros)
    {
        const uint32_t hold_ms = envU16("banner_hold", BANNER_HOLD_MS);
        if (hold_ms)
        {
            Serial.printf("[boot] holding the micro-ROS transport %lu ms so the banner can be read\n",
                          (unsigned long)hold_ms);
            for (uint32_t t0 = millis(); (millis() - t0) < hold_ms; )
            {
                printBanner();
                delay(500);
            }
        }
    }

    // One call for both transports. Which one is installed comes from the env
    // partition (`transport=serial|udp4`), not from how this was compiled --
    // see firmware/common/lib/uros_transport. For udp4 this must run after
    // initWifis(), which it does: the radio is brought up earlier in setup().
    initUrosTransport();

    // Output pins that had to wait for the stack -- a motor-driver enable line
    // that should stay low while the PWM pins were still being decided.
    initBoardLate();
#ifdef HAS_DUAL_CORE
    if (dual_core && !(controlMutex = xSemaphoreCreateRecursiveMutex())) {
      // No mutex, no second core: loop() then runs moveBase() itself (controlCallback).
      dual_core = false;
      Serial.println("[core] dual_core=1 dropped: no memory for the control mutex");
    }
    if (dual_core)
      xTaskCreatePinnedToCore(
        controlTask,
        "controlTask",
        4096,
        NULL,
        configMAX_PRIORITIES - 2,
        &controlTaskHandle,
        0
    );
#endif
    syslog(LOG_INFO, "%s Ready %lu", __FUNCTION__, millis());

    // Last thing in setup(): sensor probing and Wi-Fi association above are
    // allowed to take as long as they take, and a watchdog armed before them
    // would turn a slow boot into a boot loop.
    wdtBegin();
}

// Simulated wall contact indicator.
//
// LED_PIN may be -1 on boards with no addressable status LED, or LED_BUILTIN,
// which is a non-macro identifier the preprocessor evaluates as 0 -- so the
// guard is "defined and >= 0" and LED_BUILTIN boards stay enabled.
//
// The flash is timed rather than delayed: this runs inside the 50 Hz control
// path, and a delay() here would stall the whole loop.
// CYW43 boards: LED disabled (see ledInit()/ledWrite()), so the wall
// indicator must not digitalWrite() pin 64 either.
#if defined(LED_PIN) && (LED_PIN) >= 0 && !defined(PICO_CYW43_SUPPORTED)
#define SIM_WALL_LED
#endif

static unsigned long sim_wall_led_off_at = 0;

static inline void simWallLedOn()
{
#ifdef SIM_WALL_LED
    digitalWrite(LED_PIN, HIGH);
    sim_wall_led_off_at = millis() + 120;
#endif
}

static inline void simWallLedService()
{
#ifdef SIM_WALL_LED
    if (sim_wall_led_off_at != 0 && (long)(millis() - sim_wall_led_off_at) >= 0)
    {
        digitalWrite(LED_PIN, LOW);
        sim_wall_led_off_at = 0;
    }
#endif
}

// The longest rclc_executor_spin_all() may run per loop(): one control period (50 Hz).
#ifndef SPIN_ALL_MAX_MS
#define SPIN_ALL_MAX_MS 20
#endif
// spin_all is on unless the Sim MCU is told otherwise (LINO_SPIN_ALL=0), which is how the
// before/after comparison runs one binary.
static bool spinAllEnabled()
{
#ifdef LINO_HOST
    static int on = -1;
    if (on < 0) { const char *e = getenv("LINO_SPIN_ALL"); on = (e && strcmp(e, "0") == 0) ? 0 : 1; }
    return on == 1;
#else
    return true;
#endif
}
#ifdef LINO_HOST
// The Sim MCU's loop() runs far faster than a board's; LINO_LOOP_DELAY_MS slows it to one
// (an ESP32 with its radio up and a session connected: ~125 ms) for the executor comparison.
static void hostLoopDelay()
{
    static int ms = -1;
    if (ms < 0) { const char *e = getenv("LINO_LOOP_DELAY_MS"); ms = e ? atoi(e) : 0; }
    if (ms > 0) delay(ms);
}
#endif

void loop() {
    announceBanner();
    if (app_mode != APP_BASE) {
        // The radio is the dispatcher's: a tool that serviced it as well would
        // run OTA twice per iteration.
        runWifis();
        runOta();
        toolLoop();
        wdtFeed();
        return;
    }
    // "lino-tool" on the ping port: restart into the tool (tools.h toolRestart). The
    // drivetrain stops first -- on a dual-core robot the control task would otherwise
    // drive the last twist on the other core until the reset.
    if (hostToolRequested()) {
#ifdef HAS_DUAL_CORE
        // Lock first: a control task suspended while it holds the mutex would leave
        // fullStop() waiting for it forever. Never released: toolRestart() resets.
        controlLock();
        if (dual_core && controlTaskHandle)
            vTaskSuspend(controlTaskHandle);
#endif
        fullStop();
        toolRestart(true);
    }
    simWallLedService();
    reportSampleAge();
    diagCount(DIAG_LOOP);
    diagState((int)state);
    // One small non-blocking step of the ToF's I2C exchange (tof.cpp), agent or not: the
    // board keeps ranging and the next frame is ready the moment the agent is.
    if (tof_present)
        tofPoll();
    switch (state) 
    {
        case WAITING_AGENT:
            EXECUTE_EVERY_N_MS(500, {
                const bool ok = (RMW_RET_OK == rmw_uros_ping_agent(100, 1));
                diagCount(ok ? DIAG_PING_OK : DIAG_PING_FAIL);
                if (urosTransportIsUdp()) camBridgeNotifyAgentStatus(ok);
                state = ok ? AGENT_AVAILABLE : WAITING_AGENT;
                if (ok) {
                    session_lost_ms = 0;
                } else if (session_lost_ms && millis() - session_lost_ms >= AGENT_REJOIN_MS) {
                    session_lost_ms = 0;
                    wifiRejoin("agent silent 10 s after the session was lost");
                }
            });
            break;
        case AGENT_AVAILABLE:
            syslog(LOG_INFO, "%s agent available %lu", __FUNCTION__, millis());
            state = (true == createEntities()) ? AGENT_CONNECTED : WAITING_AGENT;
            if (state == WAITING_AGENT) 
            {
                destroyEntities();
            }
            break;
        case AGENT_CONNECTED:
            // Pinging is a property of the transport, decided at run time along
            // with the transport itself: every 200 ms on serial, where the ping
            // is how a disappeared agent is noticed at all; every second on
            // udp4, lost only after AGENT_LOSS_UDP_MS of failures, so one
            // dropped datagram on the LAN is not a lost agent.
            resyncTime();
            {
                const bool udp = urosTransportIsUdp();
                const uint32_t loss_ms = udp ? AGENT_LOSS_UDP_MS : AGENT_LOSS_MS;
                EXECUTE_EVERY_N_MS(udp ? AGENT_PING_UDP_MS : 200, {
                    const bool ok = (RMW_RET_OK == rmw_uros_ping_agent(100, 1));
                    diagCount(ok ? DIAG_PING_OK : DIAG_PING_FAIL);
                    if (udp) camBridgeNotifyAgentStatus(ok);
                    if (ok) {
                        ping_failing = false;
                        agent_ok_ms = millis();
                    } else if (!ping_failing) {
                        ping_failing = true;
                        ping_fail_since_ms = millis();
                    } else if (millis() - ping_fail_since_ms >= loss_ms) {
                        state = AGENT_DISCONNECTED;
                    }
                });
            }
            if (state == AGENT_CONNECTED) 
            {
                // 100 ms, which is what this was for most of its life. It was
                // cut to 10 recently; put it back. The timeout is how long the
                // executor may spend servicing the session per loop(), and
                // starving it does not give the rest of loop() more useful work
                // -- it gives the micro-ROS transport less time to drain, on a
                // board where the radio path is already the scarce resource.
                const uint32_t spin_t0 = micros();
                rcl_ret_t spin_rc = rclc_executor_spin_some(executor, RCL_MS_TO_NS(100));
#ifdef RCLC_EXECUTOR_HAS_SPIN_ALL
                // Dormant: upstream rclc has no spin_all, and no fork is built (2026-10-07).
                // Measured before it was dropped: at MAX_HISTORY=1 the client holds ONE
                // message, so there is nothing more to drain (Sim MCU 833 -> 823 ms), and
                // history 4 + spin_all on the GenDrv over Wi-Fi was within noise (median
                // 283 -> 264 ms, no better tail); history 4 WITHOUT it was worse (810 ms max).
                // ...then everything else that is ready. spin_some takes one message per
                // handle per call, so a loop slower than /cmd_vel fell behind it and ran
                // on commands up to ~0.5 s old (rclc benchmark, 2026-10-06: 8 Hz loop,
                // 20 Hz topic, mean age 470 ms; with spin_all 60 ms). Bounded, so a flood
                // cannot hold the control loop: one control period.
                if (spinAllEnabled() && (RCL_RET_OK == spin_rc || RCL_RET_TIMEOUT == spin_rc))
                    spin_rc = rclc_executor_spin_all(executor, RCL_MS_TO_NS(SPIN_ALL_MAX_MS));
#endif
                diagSpin((int)spin_rc, micros() - spin_t0);
            }
            break;
        case AGENT_DISCONNECTED:
            syslog(LOG_WARNING, "%s agent disconnected: no ping answered for %lu ms %lu",
                   __FUNCTION__, (unsigned long)(millis() - agent_ok_ms), millis());
            ping_failing = false;
            fullStop();
            destroyEntities();
            if (urosTransportIsUdp())
                session_lost_ms = millis() | 1;   // 0 means none pending
            state = WAITING_AGENT;
            break;
        default:
            break;
    }
    if (!camBridgeBackupActive()) {
        runWifis();
        runOta();
    }
    pollCamBridge();
    wdtFeed();
#ifdef LINO_HOST
    hostLoopDelay();
#endif
#ifdef BOARD_LOOP // board specific loop
    BOARD_LOOP
#endif
    if (sim_ld19)
        sim_ld19->step();
    if (real_lidar)
        pumpRealLidar();
    flushRawScan();
#if defined(LINO_ZEPHYR) && defined(LINO_MCU_STATS)
    publishMcuStats();
#endif
    // The emulator's own account of itself every 5 s, over syslog (verified to
    // arrive with the agent up). Cumulative counters; read the deltas. Not
    // UDP-only: a serial robot's scan goes out of a UART pin, and "the
    // emulator is running" and "bytes are leaving that pin" are different
    // claims -- the bench saw no /scan with both sinks and could not say which.
    // A serial-transport robot with the radio off has no channel for this; the
    // UART1 diagnostic is the instrument there (`diag_tx`), and it cannot be
    // the same UART the emulator streams out of.
    if (sim_lidar_on)
    {
        EXECUTE_EVERY_N_MS(5000, {
            char stats[192];
            sim_ld19->statsLine(stats, sizeof(stats));
            syslog(LOG_INFO, "sim_ld19 %s state=%d", stats, (int)state);
        });
    }
    diagTick();
}

void controlCallback(rcl_timer_t * timer, int64_t last_call_time) 
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL) 
    {
       diagCount(DIAG_TIMER);
       const uint32_t mv_t0 = micros();
#ifdef HAS_DUAL_CORE
       if (!dual_core)
#endif
       moveBase();
       diagTime(DIAGT_MOVE, micros() - mv_t0);
       publishData();
       diagCount(DIAG_PUBLISH);
    }
}

void twistStampedCallback(const void * msgin) 
{
    (void)msgin;
    diagCount(DIAG_CMD);
    ledWrite(!ledRead());

    prev_cmd_time = millis();
#ifdef HAS_DUAL_CORE
    controlLock();
#endif
    twist_msg = twist_stamped_msg.twist;
#ifdef HAS_DUAL_CORE
    controlUnlock();
#endif
}

void twistCallback(const void * msgin) 
{
    (void)msgin;
    diagCount(DIAG_CMD);
    ledWrite(!ledRead());

    prev_cmd_time = millis();
}

// /cmd_vel is subscribed BEST EFFORT, keep-last 1. rclc's default (reliable, keep-last 10)
// is the wrong pair for a board built with RMW_UXRCE_MAX_HISTORY=1: the client has ONE
// static input buffer, shared by every subscription, and with depth 10 a command arriving
// while one is buffered asks the empty pool for another and is DROPPED -- the board keeps
// the oldest command, not the newest. Depth 1 makes the one buffer hold the newest, and
// best effort costs no acknowledgements on a stream where the next command is worth more
// than a retransmitted old one (as raw_scan and the 50 Hz topics already are). Nav2's
// reliable publisher matches a best-effort subscriber. Measured on the Sim MCU at an
// ESP32's 8 Hz loop, 20 Hz /cmd_vel (2026-10-06): step to motion 825 ms -> 645 ms with
// spin_all; history 4 without spin_all was the worst case, 1206 ms.
// LINO_CMD_QOS=default (Sim MCU only) brings back rclc's default, for comparisons.
static rcl_ret_t cmdSubscriptionInit(rcl_subscription_t *sub, rcl_node_t *node,
                                     const rosidl_message_type_support_t *ts, const char *topic)
{
#ifdef LINO_HOST
    const char *q = getenv("LINO_CMD_QOS");
    if (q && strcmp(q, "default") == 0)
        return rclc_subscription_init_default(sub, node, ts, topic);
#endif
    rmw_qos_profile_t qos = rmw_qos_profile_default;
    qos.history = RMW_QOS_POLICY_HISTORY_KEEP_LAST;
    qos.depth = 1;
    qos.reliability = RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT;
    return rclc_subscription_init(sub, node, ts, topic, &qos);
}

bool createEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    allocator = rcl_get_default_allocator();
    // The DDS domain the agent creates this client's participant in: the env's
    // `domain_id`, 0 when unset, as every board has always been. The CLIENT
    // decides it: rmw_microxrcedds sends it in the create-participant request and
    // the agent obeys, whatever the agent's own ROS_DOMAIN_ID (it never reads that
    // variable; only a request for 255 is redirected, to XRCE_DOMAIN_ID_OVERRIDE).
    // It is said here rather than left to rcl, which on a board has no environment
    // and on the host target (the Sim MCU) would read the process's ROS_DOMAIN_ID
    // -- the same rcl_get_default_domain_id() on every distro. The env is the one
    // place the domain is set, board and host alike. The pattern is
    // rclc_support_init()'s own: rcl_init copies the options, which are finalised
    // straight after.
    rcl_init_options_t init_options = rcl_get_zero_initialized_init_options();
    RCCHECK(rcl_init_options_init(&init_options, allocator));
    const rcl_ret_t domain_rc = rcl_init_options_set_domain_id(&init_options, (size_t)envInt("domain_id", 0));
    if (domain_rc != RCL_RET_OK)
        (void)rcl_init_options_fini(&init_options);
    RCCHECK(domain_rc);
    const rcl_ret_t support_rc = rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator);
    (void)rcl_init_options_fini(&init_options);
    RCCHECK(support_rc);
    // create node
    RCCHECK(rclc_node_init_default(&node, envGet("node", NODE_NAME), "", &support));
    // Every publisher takes the env's QoS (see best_effort above): the 50 Hz
    // topics and the slow ones alike. A reliable rmw_publish blocks the loop until
    // the agent acknowledges it, up to RMW_UXRCE_PUBLISH_RELIABLE_TIMEOUT (1 s): one
    // lost frame on the S3's USB link stopped /odom for 1.007 s, through the
    // reliable battery and sonar publishers. Every one of them is a stream that
    // republishes its state (safety_stop every pass), so the next message replaces
    // a lost one, and every host consumer subscribes with sensor-data QoS.
    rcl_ret_t (*init_pub)(rcl_publisher_t *, const rcl_node_t *,
                           const rosidl_message_type_support_t *, const char *) =
        best_effort ? rclc_publisher_init_best_effort : rclc_publisher_init_default;
    // create odometry publisher
    RCCHECK(init_pub(
        &odom_publisher, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        topicName("odom/unfiltered")
    ));
    // ONE IMU TOPIC, always: imu/data, orientation included.
    //
    // This used to fork. With a magnetometer the board published imu/data_raw
    // and imu/mag and imu_filter_madgwick paired them into imu/data; without
    // one, the board published imu/data itself carrying an identity quaternion.
    // Two topologies, two launch-time rules to keep in step with them, and the
    // 9-axis half depended on a pair of best-effort messages both surviving a
    // serial link -- imu/data was the rate of MATCHED PAIRS through an
    // ApproximateTime synchroniser five deep. Measured on two slowed bench legs:
    // /odom (no partner needed) at 33 Hz beside imu/data at 10.
    //
    // The board holds both readings in the same cycle, from the same trigger,
    // with nothing to synchronise. So it fuses them itself (ahrs.h, a port of
    // that node's own filter) and publishes the consumer topic directly.
    // imu/mag is still published -- magnetometer_calibration needs it -- but
    // nothing pairs against it any more.
    const char *imu_topic = "imu/data";
    Serial.printf("[imu] publishing %s (%s)\n", imu_topic,
                  publish_mag ? "9-axis: gyro, accel and field fused on the board"
                              : "6-axis: gyro and accel fused on the board, yaw unanchored");
    if (imu_present)
        RCCHECK(init_pub(
            &imu_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
            topicName(imu_topic)
        ));
    if (publish_mag)
        RCCHECK(init_pub(
            &mag_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField),
            topicName("imu/mag")
        ));
    // create battery publisher, if this robot can measure a voltage at all
    if (publish_battery)
        RCCHECK(init_pub(
        &battery_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
        topicName("battery")
        ));
    if (safety_stop_on)
    {
        // Tells ROS the robot stopped itself. The stop is a firmware reflex --
        // it has to keep working when the ROS side is busy, wedged or
        // disconnected -- so this publisher only reports the state, it never
        // decides it.
        RCCHECK(init_pub(
        &safety_stop_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
        topicName("safety_stop")
        ));
    }
    if (publish_range)
    {
        RCCHECK(init_pub(
        &range_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
        topicName("sonar")
        ));
    }
    if (publish_env)
    {
        RCCHECK(init_pub(
            &pressure_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, FluidPressure),
            topicName("pressure")));
        RCCHECK(init_pub(
            &temperature_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
            topicName("temperature")));
        if (envHasHumidity())
            RCCHECK(init_pub(
                &humidity_publisher, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, RelativeHumidity),
                topicName("humidity")));
    }
    // create raw_scan publisher for sim LiDAR -- only in topic mode. The
    // publisher is compiled into every image now, so `sim_lidar_on` alone
    // would put an unread raw_scan on the wire for every serial and udp robot,
    // and spend one of RMW_UXRCE_MAX_PUBLISHERS doing it.
    // Best effort, like the 50 Hz topics: a scan is a stream, where the next packet is
    // worth more than a retransmitted old one, and a reliable topic costs acknowledgements
    // and the reliable stream's history slots -- the backlog that sent the UNO Q's scan in
    // bursts of 6-10 packets a message. The host's LD19 driver subscribes best effort
    // (ldlidar_stl_ros2 demo.cpp). A best-effort message cannot be fragmented, so the
    // batch (RAW_SCAN_BATCH_CAP, 512) must fit the transport MTU: 1024 on every board.
    if ((sim_lidar_on && sim_lidar_comm == SimLD19::COMM_TOPIC) || real_lidar)
    {
        RCCHECK(rclc_publisher_init_best_effort(
            &raw_scan_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray),
            topicName("raw_scan")
        ));
        std_msgs__msg__UInt8MultiArray__init(&raw_scan_msg);
        raw_scan_pub_ready = true;
    }
    // The 8x8 ToF's frames: 128 bytes, best effort like raw_scan (a stream; well inside one
    // 1024-byte transport frame, which a best-effort message cannot exceed).
    if (tof_present)
    {
        RCCHECK(rclc_publisher_init_best_effort(
            &tof_publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8MultiArray),
            topicName("tof/raw")
        ));
        std_msgs__msg__UInt8MultiArray__init(&tof_msg);
        tof_pub_ready = true;
    }
#if defined(LINO_ZEPHYR) && defined(LINO_MCU_STATS)
    RCCHECK(rclc_publisher_init_best_effort(&mcu_stats_publisher, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray), topicName("mcu_stats")));
    std_msgs__msg__UInt32MultiArray__init(&mcu_stats_msg);
    mcu_stats_ready = true;
#endif
    size_t executor_handles = 2;
    if (stamped_cmd_vel) {
    // create stamped twist subscriber for Nav2 on /cmd_vel
    RCCHECK(cmdSubscriptionInit( 
        &twist_stamped_subscriber, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, TwistStamped),
        topicName("cmd_vel")
    ));
    geometry_msgs__msg__TwistStamped__init(&twist_stamped_msg);
    twist_stamped_msg.header.frame_id.data = twist_stamped_frame_id;
    twist_stamped_msg.header.frame_id.size = 0;
    twist_stamped_msg.header.frame_id.capacity = sizeof(twist_stamped_frame_id);

    // create unstamped fallback subscriber on /cmd_vel_unstamped for legacy teleop tools
    RCCHECK(cmdSubscriptionInit( 
        &twist_subscriber, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        topicName("cmd_vel_unstamped")
    ));
    executor_handles = 3;
    } else {
    // create standard unstamped twist command subscriber on /cmd_vel
    RCCHECK(cmdSubscriptionInit( 
        &twist_subscriber, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        topicName("cmd_vel")
    ));
    }
    // create timer for actuating the motors at 50 Hz (1000/20)
    const unsigned int control_timeout = 20;
    RCCHECK(rclc_timer_init_default2( 
        &control_timer, 
        &support,
        RCL_MS_TO_NS(control_timeout),
        (rcl_timer_callback_t) controlCallback,
        true
    ));
    *executor = rclc_executor_get_zero_initialized_executor();
    RCCHECK(rclc_executor_init(executor, &support.context, executor_handles, & allocator));
    if (stamped_cmd_vel)
    RCCHECK(rclc_executor_add_subscription(
        executor, 
        &twist_stamped_subscriber, 
        &twist_stamped_msg, 
        &twistStampedCallback, 
        ON_NEW_DATA
    ));
    RCCHECK(rclc_executor_add_subscription(
        executor, 
        &twist_subscriber, 
        &twist_msg, 
        &twistCallback, 
        ON_NEW_DATA
    ));
    RCCHECK(rclc_executor_add_timer(executor, &control_timer));

    // synchronize time with the agent
    syncTime();
    ledWrite(HIGH);

    if (sim_wheels) {
        // A simulated robot has no way to be picked up and put back at the start,
        // and its pose is board state: it survives the host container, the agent
        // and the whole ROS stack being torn down and rebuilt. So a second test run
        // silently begins wherever the first one parked the robot -- and once that
        // is against a simulated wall, the safety stop zeroes forward velocity and
        // navigation fails as "goal outside map" or "failed to make progress",
        // neither of which points at inherited state. A new RUN starts from the
        // origin -- and a new run is the first session since boot, or one after
        // the agent was gone for SIM_POSE_RESET_AFTER_MS. A shorter gap is the same
        // run's session rebuilt after a blip, and the robot stays where it is
        // (see SIM_POSE_RESET_AFTER_MS for what resetting it there did).
        //
        // Real robots deliberately do not do this: odometry must stay continuous
        // across a reconnect, or the transform tree jumps under whatever is
        // localising against it.
        const uint32_t gone_ms = millis() - agent_ok_ms;
        if (!had_session || gone_ms >= SIM_POSE_RESET_AFTER_MS) {
            odometry->reset();
            if (sim_ld19)
                sim_ld19->updatePose(0.0f, 0.0f, 0.0f);
            syslog(LOG_INFO, "%s simulated pose reset to origin (new run) %lu", __FUNCTION__, millis());
        } else {
            syslog(LOG_WARNING, "%s agent back after %lu ms: the same run, simulated pose kept %lu",
                   __FUNCTION__, (unsigned long)gone_ms, millis());
        }
    }
    had_session = true;
    agent_ok_ms = millis();
    ping_failing = false;

    return true;
}

bool destroyEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
    (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);

    RCSOFTCHECK(rcl_publisher_fini(&odom_publisher, &node));
    if (imu_present)
        RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
    if (publish_mag)
        RCSOFTCHECK(rcl_publisher_fini(&mag_publisher, &node));
    if (publish_battery)
        RCSOFTCHECK(rcl_publisher_fini(&battery_publisher, &node));
    if (safety_stop_on)
        RCSOFTCHECK(rcl_publisher_fini(&safety_stop_publisher, &node));
    if (publish_range)
        RCSOFTCHECK(rcl_publisher_fini(&range_publisher, &node));
    if (publish_env)
    {
        RCSOFTCHECK(rcl_publisher_fini(&pressure_publisher, &node));
        RCSOFTCHECK(rcl_publisher_fini(&temperature_publisher, &node));
        if (envHasHumidity())
            RCSOFTCHECK(rcl_publisher_fini(&humidity_publisher, &node));
    }
    if (raw_scan_pub_ready)
    {
        raw_scan_pub_ready = false;
        // The message BORROWS raw_scan_batch (flushRawScan points data.data at it),
        // and __fini frees data.data. Freeing the batch here -- which initRawScan()
        // allocates once and the LiDAR keeps writing into -- corrupted the heap on
        // every agent reconnect: the next allocation walked a freed chunk the scan was
        // still filling (bus faults inside the allocator on the UNO Q, 2026-10-05,
        // both at a reconnect). Hand the buffer back before __fini releases what the
        // message owns.
        raw_scan_msg.data.data = NULL;
        raw_scan_msg.data.size = 0;
        raw_scan_msg.data.capacity = 0;
        std_msgs__msg__UInt8MultiArray__fini(&raw_scan_msg);
        RCSOFTCHECK(rcl_publisher_fini(&raw_scan_publisher, &node));
    }
    if (tof_pub_ready)
    {
        tof_pub_ready = false;
        // tof_msg borrows the static tof_buf: hand it back before __fini frees data.data.
        tof_msg.data.data = NULL;
        tof_msg.data.size = 0;
        tof_msg.data.capacity = 0;
        std_msgs__msg__UInt8MultiArray__fini(&tof_msg);
        RCSOFTCHECK(rcl_publisher_fini(&tof_publisher, &node));
    }
#if defined(LINO_ZEPHYR) && defined(LINO_MCU_STATS)
    if (mcu_stats_ready) {
        mcu_stats_ready = false;
        mcu_stats_msg.data.data = NULL; mcu_stats_msg.data.size = 0; mcu_stats_msg.data.capacity = 0;
        std_msgs__msg__UInt32MultiArray__fini(&mcu_stats_msg);
        RCSOFTCHECK(rcl_publisher_fini(&mcu_stats_publisher, &node));
    }
#endif
    if (stamped_cmd_vel)
        RCSOFTCHECK(rcl_subscription_fini(&twist_stamped_subscriber, &node));
    RCSOFTCHECK(rcl_subscription_fini(&twist_subscriber, &node));
    RCSOFTCHECK(rcl_timer_fini(&control_timer));
    RCSOFTCHECK(rclc_executor_fini(executor));
    RCSOFTCHECK(rcl_node_fini(&node))
    RCSOFTCHECK(rclc_support_fini(&support));

    ledWrite(HIGH);

    return true;
}

void fullStop()
{
#ifdef HAS_DUAL_CORE
    controlLock();
#endif
    twist_msg.linear.x = 0.0;
    twist_msg.linear.y = 0.0;
    twist_msg.angular.z = 0.0;

    motor1_controller.brake();
    motor2_controller.brake();
    motor3_controller.brake();
    motor4_controller.brake();
#ifdef HAS_DUAL_CORE
    controlUnlock();
#endif
}

#ifdef HAS_DUAL_CORE
void controlTask(void *pvParameters)
{
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(CONTROL_TIMER);
    for (;;)
    {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        if (state == AGENT_CONNECTED)
        {
            controlLock();
            moveBase();
            controlUnlock();
        }
    }
}
#endif

// Forward range from whichever sensor is live, or -1 when there is none to
// consult -- in which case nothing is blocked, because a missing sensor must
// not brake the robot.
static inline float rangeAheadOrNegative()
{
    if (!publish_range)
        return -1.0f;
    if (range_sim)
        return (sim_lidar_on && sim_ld19) ? sim_ld19->rangeAheadM() : -1.0f;
    const float r = getRange().range;
    return isfinite(r) ? r : -1.0f;
}

void moveBase()
{
    // brake if there's no command received, or when it's only the first command sent
    if(((millis() - prev_cmd_time) >= 200))
    {
        twist_msg.linear.x = 0.0;
        twist_msg.linear.y = 0.0;
        twist_msg.angular.z = 0.0;

        ledWrite(HIGH);
    }

    // Forward hazard stop, decided here rather than in ROS. A stop that has to
    // travel out on a topic, be reasoned about, and come back as cmd_vel is one
    // network round trip too slow, and does nothing at all if the ROS side is
    // wedged or the link drops. This runs every control cycle regardless.
    //
    // Only forward motion is blocked: reverse and rotation stay available, or
    // the robot would be stuck against the obstacle with no way to back off.
    if (safety_stop_on)
    {
        const bool use_real_lidar = lidarForwardingActive();
        const float range = use_real_lidar ? lidarFrontMinM(500) : rangeAheadOrNegative();
        const float rear  = use_real_lidar ? lidarRearMinM(500)  : -1.0f;
        const bool blocked = (range >= 0.0f) && (range < safety_stop_range);
        const bool rear_blocked = (rear >= 0.0f) && (rear < safety_stop_range);
        if (blocked && twist_msg.linear.x > 0.0)
        {
            twist_msg.linear.x = 0.0;
            twist_msg.linear.y = 0.0;
        }
        if (rear_blocked && twist_msg.linear.x < 0.0)
        {
            twist_msg.linear.x = 0.0;
            twist_msg.linear.y = 0.0;
        }
        const bool any_blocked = blocked || rear_blocked;
        if (any_blocked != safety_stopped)
        {
            safety_stopped = any_blocked;
            syslog(LOG_INFO, "%s safety stop %s (front=%.2f m rear=%.2f m) %lu", __FUNCTION__,
                   any_blocked ? "engaged" : "cleared", range, rear, millis());
        }
    }

    // get the required rpm for each motor based on required velocities, and base used
    Kinematics::rpm req_rpm = kinematics->getRPM(
        twist_msg.linear.x,
        twist_msg.linear.y,
        twist_msg.angular.z
    );

    // get the current speed of each motor
    float current_rpm1 = motor1_encoder.getRPM();
    float current_rpm2 = motor2_encoder.getRPM();
    float current_rpm3 = motor3_encoder.getRPM();
    float current_rpm4 = motor4_encoder.getRPM();

    // Track the speed ceiling against the live pack voltage, throttled -- the
    // battery read is I2C and the value moves slowly. Uses the smoothed voltage
    // the publish path already maintains in battery_msg->
    if (rpm_track_voltage && publish_battery) {
        EXECUTE_EVERY_N_MS(500, {
            // The running average, not the published sag: the wheels should
            // track the pack's level, not the bottom of each acceleration.
            if (prev_voltage > 1.0f) kinematics->setMeasuredVoltage(prev_voltage);
        });
    }

    // Stall / encoder-loss guard. For each wheel that exists: if it is being
    // commanded but its encoder is not counting, and that persists past
    // stall_ms, the wheel has stalled or lost its encoder -- stop the base and
    // say so. A SimEncoder tracks the command, so this never trips in sim
    // mode; it is a real-hardware guard.
    if (stall_detect_on) {
        // Unused motors (e.g. motor3/4 on a 2WD) get req≈0 from getRPM(), so
        // they are never "commanded" and never trip -- no wheel count needed.
        const float req[4]  = {req_rpm.motor1, req_rpm.motor2, req_rpm.motor3, req_rpm.motor4};
        const float cur[4]  = {current_rpm1, current_rpm2, current_rpm3, current_rpm4};
        const uint32_t now_ms = millis();
        bool any_stalled = false;
        for (int i = 0; i < 4; i++) {
            const bool commanded = fabs(req[i]) > stall_rpm_floor;
            const bool turning   = fabs(cur[i]) > stall_rpm_floor * 0.2f;
            if (!commanded || turning) motor_last_ok_ms[i] = now_ms;
            if (commanded && (now_ms - motor_last_ok_ms[i]) > stall_ms) any_stalled = true;
        }
        if (any_stalled) {
            if (!stall_tripped) {
                stall_tripped = true;
                syslog(LOG_WARNING, "%s stall/encoder-loss: a commanded wheel is not counting -- stopping %lu",
                       __FUNCTION__, (unsigned long)now_ms);
            }
            // Zero the REQUESTED rpm (already computed above) so the PID drives
            // the motors to a stop, and clear the command it came from.
            req_rpm.motor1 = req_rpm.motor2 = req_rpm.motor3 = req_rpm.motor4 = 0.0f;
            twist_msg.linear.x = twist_msg.linear.y = twist_msg.angular.z = 0.0;
        } else if (stall_tripped) {
            stall_tripped = false;
            syslog(LOG_INFO, "%s stall cleared %lu", __FUNCTION__, (unsigned long)millis());
        }
    }

    // the required rpm is capped at -/+ MAX_RPM to prevent the PID from having too much error
    // the PWM value sent to the motor driver is the calculated PID based on required RPM vs measured RPM
    int pwm1, pwm2, pwm3, pwm4;
    // The drivetrain identification in place (base_ident.h): when it is running, IT
    // drives the motors this tick and the /cmd_vel PID is not consulted. Everything
    // else in this function -- encoders, odometry, the publishers -- carries on, so
    // the robot computer watches the run live. A non-zero /cmd_vel stops it.
    const float ident_cur[4] = {current_rpm1, current_rpm2, current_rpm3, current_rpm4};
    int ident_pwm[4];
    const bool operator_cmd = (millis() - prev_cmd_time) < 200
        && (fabs(twist_msg.linear.x) > 1e-3 || fabs(twist_msg.linear.y) > 1e-3 || fabs(twist_msg.angular.z) > 1e-3);
    const unsigned ident_motors = (kinematics->base_platform_ == Kinematics::DIFFERENTIAL_DRIVE) ? 2 : 4;
    static const int ident_pwm_max = (1 << envU16("pwm_bits", PWM_BITS)) - 1;   // once: the env is loaded by now
    if (baseIdentTick(ident_cur, ident_pwm, motor_pids, kinematics, ident_motors, ident_pwm_max,
                      operator_cmd, sim_wheels)) {
        pwm1 = ident_pwm[0]; pwm2 = ident_pwm[1]; pwm3 = ident_pwm[2]; pwm4 = ident_pwm[3];
    } else {
    pwm1 = motor1_pid.compute(req_rpm.motor1, current_rpm1);
    pwm2 = motor2_pid.compute(req_rpm.motor2, current_rpm2);
    pwm3 = motor3_pid.compute(req_rpm.motor3, current_rpm3);
    pwm4 = motor4_pid.compute(req_rpm.motor4, current_rpm4);
    }
    motor1_controller.spin(pwm1);
    motor2_controller.spin(pwm2);
    motor3_controller.spin(pwm3);
    motor4_controller.spin(pwm4);
    // Close the loop in software when the wheels are simulated. No #ifdef: a
    // real encoder's feed() does nothing, so the same binary runs both and the
    // choice is the env's, not the compiler's.
    motor1_encoder.feed(pwm1);
    motor2_encoder.feed(pwm2);
    motor3_encoder.feed(pwm3);
    motor4_encoder.feed(pwm4);

    Kinematics::velocities current_vel = kinematics->getVelocities(
        current_rpm1, 
        current_rpm2, 
        current_rpm3, 
        current_rpm4
    );

    unsigned long now = millis();
    float vel_dt = (now - prev_odom_update) / 1000.0;
    prev_odom_update = now;
    odometry->update(
        vel_dt, 
        current_vel.linear_x, 
        current_vel.linear_y, 
        current_vel.angular_z
    );
    // Stop the simulated robot at the simulated walls, and correct the
    // odometry to match, so /odom and /scan never disagree about where it is.
    // sim_lidar_on is the only gate: on a real robot the emulator is off and
    // clampToRoom() is never consulted, so the walls do not exist.
    float sim_x = odometry->getX();
    float sim_y = odometry->getY();
    const bool hit_wall = sim_lidar_on && sim_ld19->clampToRoom(sim_x, sim_y);
    if (hit_wall)
        odometry->setPosition(sim_x, sim_y);
    if (sim_lidar_on)
        sim_ld19->updatePose(sim_x, sim_y, odometry->getHeading());
    if (sim_wheels) {
        // The IMU rides on how the body actually moved, which is not what the
        // wheels claim once the robot is against a wall. Real hardware behaves
        // the same way: the wheels slip and keep reporting speed, while the IMU
        // feels no acceleration and the robot goes nowhere. Keeping that
        // disagreement is the only feedback there is that something was hit --
        // there is no bump sensor, and odometry velocity alone never reveals it.
        // Rotation survives, since a robot pinned against a wall can still turn.
        sim_imu.update(
            hit_wall ? 0.0f : current_vel.linear_x,
            hit_wall ? 0.0f : current_vel.linear_y,
            current_vel.angular_z,
            vel_dt
        );
        sim_imu.setHeading(odometry->getHeading());
    }
    // Announce the contact once, on the way in. Driving into a wall holds the
    // clamp active for as long as the command lasts, so logging every 20 ms
    // cycle would bury the syslog in identical lines.
    static bool was_clamped = false;
    if (hit_wall && !was_clamped)
    {
        syslog(LOG_INFO, "%s sim wall contact at x %.2f y %.2f %lu",
               __FUNCTION__, sim_x, sim_y, millis());
        simWallLedOn();
    }
    was_clamped = hit_wall;
}


// What the stamp correction is actually doing, once, a few seconds in.
//
// This used to hang off the data-ready verdict, which is gone with the
// interrupt path. It belongs on its own: the correction now comes from the
// chip's own timestamp counter, which has nothing to do with a pin, and a
// feature that cannot be observed cannot be verified.
//
// The SPREAD is the number that matters. A constant age is a constant offset
// and harms nothing; a varying one is the jitter the AHRS integrates the gyro
// through, and it lands in the heading the EKF takes as absolute.
//
// Reported from loop() rather than publishData() so it does not wait for an
// agent -- on a board whose console shares the micro-ROS port, anything printed
// after the session opens is lost in the XRCE stream.
static void reportSampleAge()
{
    static bool reported = false;
    if (reported || imu_from_wheels || !imu)
        return;
    if (millis() < 8000)
        return;
    reported = true;
    if (imu->ageCount())
        Serial.printf("[imu] sample age from %s: %lu..%lu us, mean %lu over %lu samples "
                      "(stamps dated back by this much)\n",
                      imu->ageSource(),
                      (unsigned long)imu->ageMinUs(), (unsigned long)imu->ageMaxUs(),
                      (unsigned long)imu->ageMeanUs(), (unsigned long)imu->ageCount());
    else
        Serial.printf("[imu] sample age unavailable (%s): stamps are taken at publish\n",
                      imu->ageSource());
}


void publishData()
{
    static unsigned skip_dip = 0;
#ifdef HAS_DUAL_CORE
    controlLock();
#endif
    *odom_msg = odometry->getData();
#ifdef HAS_DUAL_CORE
    controlUnlock();
#endif
    const uint32_t sens_t0 = micros();
    if (!imu_present) {
        // No IMU: nothing to read, fuse or publish (imu_present, above).
    } else if (imu_from_wheels) {
        // Every field the driver would return is overwritten here, and on a bare
        // module the read is a failing I2C transaction per publish, stalling the
        // loop for the bus timeout. Skip it.
        sim_imu.apply(*imu_msg);
    } else {
        *imu_msg = imu->getData();
        if (imu_is_sim)
            imu_msg->angular_velocity.z = odom_msg->twist.twist.angular.z;
    }
    if (!mag_present) {
        // No magnetometer: nothing to read (mag_present, above).
    } else if (mag_from_wheels) {
        // Simulated wheels mean a simulated heading, so a simulated magnetometer
        // follows it; a real one is read as itself.
        sim_imu.applyMag(*mag_msg);
    } else {
        *mag_msg = mag->getData();
    }
    // Hard-iron offsets, from the env like everything else about this robot.
    // Read once -- this runs at the publish rate -- and applied only when the
    // robot has actually been calibrated, because subtracting a bias nobody
    // measured is worse than subtracting none.
    {
        static bool mag_bias_read = false;
        static bool mag_bias_set = false;
        static float mag_bias[3] = {0.0f, 0.0f, 0.0f};
        if (!mag_bias_read)
        {
            mag_bias_read = true;
#ifdef MAG_BIAS
            const float compiled[3] = MAG_BIAS;
            mag_bias[0] = compiled[0];
            mag_bias[1] = compiled[1];
            mag_bias[2] = compiled[2];
#endif
            // A SIMULATED magnetometer ships calibrated, because a real robot
            // that has been through magnetometer_calibration does. The sim
            // hard-iron offset is still injected (applyMag) so the calibration
            // routine has a real offset to find -- this only means the default
            // robot is one that has already found it.
            //
            // It is not cosmetic. The EKF fuses absolute yaw from the board's
            // AHRS, and its heading comes off this field: uncorrected, the
            // simulated (6, -4, 2.5) uT drags the heading 7.4 deg at rest and
            // 8.3 deg worst-case round a turn. Measured on the bench before
            // this: madgwick -137.3 deg against wheels -129.1, and SLAM quietly
            // absorbing the difference into map->odom.
            //
            // Writing `mag_bias 0,0,0` in the env puts the robot back to
            // uncalibrated, which is how the calibration leg is run.
            if (mag_from_wheels && !mag_bias[0] && !mag_bias[1] && !mag_bias[2])
            {
                mag_bias[0] = (float)SIM_MAG_BIAS_X;
                mag_bias[1] = (float)SIM_MAG_BIAS_Y;
                mag_bias[2] = (float)SIM_MAG_BIAS_Z;
            }
            envFloatVec("mag_bias", mag_bias, 3);
            mag_bias_set = (mag_bias[0] != 0.0f || mag_bias[1] != 0.0f
                            || mag_bias[2] != 0.0f);
        }
        if (mag_bias_set)
        {
            mag_msg->magnetic_field.x -= mag_bias[0];
            mag_msg->magnetic_field.y -= mag_bias[1];
            mag_msg->magnetic_field.z -= mag_bias[2];
        }
    }
    // Soft iron, after the hard iron: the 2x2 that turns the horizontal field's ellipse
    // back into a circle (env `mag_soft` a,b,c,d row-major; x' = a x + b y, y' = c x + d y).
    // z is left alone -- a turn on the floor, the only calibration a robot can do by
    // itself, cannot see it. The tracked test robot's motors and pack squash its circle 1.19:1, which
    // is +-7 deg of heading twice per turn (2026-10-08). Absent or the identity: nothing.
    {
        static bool mag_soft_read = false;
        static bool mag_soft_set = false;
        static float mag_soft[4] = {1.0f, 0.0f, 0.0f, 1.0f};
        if (!mag_soft_read)
        {
            mag_soft_read = true;
            float s[4] = {1.0f, 0.0f, 0.0f, 1.0f};
            if (envFloatVec("mag_soft", s, 4)
                && !(s[0] == 1.0f && s[1] == 0.0f && s[2] == 0.0f && s[3] == 1.0f)
                && fabsf(s[0] * s[3] - s[1] * s[2]) > 0.25f)     // a usable, non-collapsing map
            {
                for (int k = 0; k < 4; k++) mag_soft[k] = s[k];
                mag_soft_set = true;
            }
        }
        if (mag_soft_set)
        {
            const double x = mag_msg->magnetic_field.x, y = mag_msg->magnetic_field.y;
            mag_msg->magnetic_field.x = mag_soft[0] * x + mag_soft[1] * y;
            mag_msg->magnetic_field.y = mag_soft[2] * x + mag_soft[3] * y;
        }
    }

    // ---- fuse, now that gyro, accel and a hard-iron-corrected field are all in
    //
    // dt comes from micros() rather than the nominal period: this runs in the
    // publish path, and the interval that actually passed is the one the
    // integration needs.
    //
    // The first call is handled by a FLAG, not by the rollover guard. sim_wheel.h
    // leans on `dt > 1 s` to catch it, which only works while micros() is still
    // below a second -- true there because the wheels are fed from boot, and not
    // true here, because publishing starts only after the agent handshake. An
    // unseeded first interval would be micros() itself, integrated as real
    // rotation.
    //
    // `imu` is never null -- createIMU falls back to `new SimIMU()` -- but it is a
    // raw pointer initialised to nullptr and line ~1108 already guards it, so this
    // guards it the same way rather than leaving the reader to go and check.
    if (imu_present && (!imu || !imu->hasFusedOrientation()))
    {
        static bool ahrs_seeded = false;
        static uint32_t ahrs_prev_us = 0;
        const uint32_t ahrs_now_us = micros();
        const float ax = (float)imu_msg->linear_acceleration.x;
        const float ay = (float)imu_msg->linear_acceleration.y;
        const float az = (float)imu_msg->linear_acceleration.z;
        bool fused = false;
        if (!ahrs_seeded)
        {
            // The first sample SEEDS the estimate from gravity and the field, as
            // imu_filter_madgwick does, so the first orientation published is the
            // heading the robot has -- not the identity, which an EKF fusing yaw
            // relatively (imu0_relative) would take as its zero (ahrs.h seed()).
            // Not seeded (free fall, no field yet): nothing is fused, and the next
            // sample tries again.
            fused = ahrs_seeded = publish_mag
                ? ahrs.seed(ax, ay, az, (float)mag_msg->magnetic_field.x,
                            (float)mag_msg->magnetic_field.y, (float)mag_msg->magnetic_field.z)
                : ahrs.seedIMU(ax, ay, az);
            ahrs_prev_us = ahrs_now_us;
        }
        else
        {
            const uint32_t ahrs_dt_us = ahrs_now_us - ahrs_prev_us;
            ahrs_prev_us = ahrs_now_us;
            // A stalled loop is not motion. Same bound as the wheel model's.
            if (ahrs_dt_us != 0 && ahrs_dt_us <= 1000000UL)
            {
                const float dt = (float)ahrs_dt_us / 1000000.0f;
                const float gx = (float)imu_msg->angular_velocity.x;
                const float gy = (float)imu_msg->angular_velocity.y;
                const float gz = (float)imu_msg->angular_velocity.z;
                if (publish_mag)
                    ahrs.update(gx, gy, gz, ax, ay, az,
                                (float)mag_msg->magnetic_field.x,
                                (float)mag_msg->magnetic_field.y,
                                (float)mag_msg->magnetic_field.z, dt);
                else
                    ahrs.updateIMU(gx, gy, gz, ax, ay, az, dt);
                fused = true;
            }
        }
        // EVERY seeded sample carries the estimate -- advanced when this sample was
        // fused, HELD when it was not. The message is rewritten from the driver on
        // every sample (identity orientation), so a skipped sample used to go out as
        // yaw 0 with a valid covariance: the first sample of a new agent session
        // follows a gap of minutes, the stall guard skips it, and an EKF fusing yaw
        // relatively took that identity as its zero and then the compass heading as
        // the robot's -- a real tracked robot's map came up 31-91 deg off its start pose
        // (2026-10-10). The Sim MCU never showed it: its session starts at boot.
        (void)fused;
        if (ahrs_seeded)
        {
            ahrs.quaternion(imu_msg->orientation.x, imu_msg->orientation.y,
                            imu_msg->orientation.z, imu_msg->orientation.w);

            // What the EKF is told about that heading: the env's ori_sd squared,
            // as the madgwick node's orientation_stddev (0.01 rad, a variance of
            // 1e-4, unless the config says otherwise -- a bent field wants a large
            // one). With no field there is no absolute heading at all:
            // bringup.launch.py clears imu0_config[5] so it is not fused, and the
            // covariance must not claim otherwise either.
            const double ori_var = publish_mag ? ori_var_mag : 1.0e6;
            imu_msg->orientation_covariance[0] = ori_var;
            imu_msg->orientation_covariance[4] = ori_var;
            imu_msg->orientation_covariance[8] = ori_var;
        }
        else if (!ahrs_seeded)
        {
            // REP 145's "no orientation estimate": until the seed takes, the
            // message's quaternion is the identity, and a consumer must not fuse it.
            imu_msg->orientation_covariance[0] = -1.0;
        }
    }

    // ---- gravity out, ONCE, whoever computed the orientation
    //
    // Not inside the branch above. A BNO085 fuses on-chip, so the filter stands
    // aside for it -- and it reports raw specific force, so gravity would have
    // stayed in ax and ay on exactly that part, while bringup.launch.py tells the
    // EKF not to remove it because the board normally has. One part, silently
    // feeding a constant 9.8 into a fused acceleration.
    //
    // So this reads whatever quaternion the message now carries, ours or the
    // chip's, and subtracts the gravity it implies. Before the estimate has
    // converged the quaternion is identity and this subtracts [0,0,g], which is
    // right for a level robot and self-correcting for any other.
    if (imu_present)
    {
        float ggx, ggy, ggz;
        AHRS::gravityFrom(imu_msg->orientation.x, imu_msg->orientation.y,
                          imu_msg->orientation.z, imu_msg->orientation.w,
                          (float)AHRS_GRAVITY, ggx, ggy, ggz);
        imu_msg->linear_acceleration.x -= ggx;
        imu_msg->linear_acceleration.y -= ggy;
        imu_msg->linear_acceleration.z -= ggz;
    }

    diagTime(DIAGT_SENSORS, micros() - sens_t0);
    const uint32_t pub_t0 = micros();
    struct timespec time_stamp = getTime();

    odom_msg->header.stamp.sec = time_stamp.tv_sec;
    odom_msg->header.stamp.nanosec = time_stamp.tv_nsec;

    // The IMU gets its OWN stamp, dated back to when the sample was taken.
    //
    // time_stamp is read here, after every sensor on the bus has been polled,
    // so using it for the IMU dates the sample to when the MCU got round to
    // publishing it. The error is not constant -- it moves with bus traffic,
    // with how many optional sensors are fitted, and with whatever else the
    // loop did that cycle -- and the EKF fuses each message at its stamp, so
    // it goes straight into the state it then predicts forward from.
    //
    // sampleAgeUs() answers from the chip's own timestamp counter, where the
    // driver can read one. It returns 0 when the driver has none, and 0 here
    // means "leave the stamp alone" -- which is the behaviour every board had
    // before this, and the behaviour every board without a counter keeps.
    if (imu_present)
    {
        const uint32_t imu_age_us = imu->sampleAgeUs();
        imu->noteSampleAge(imu_age_us);
        int64_t imu_ns = (int64_t)time_stamp.tv_sec * 1000000000LL + time_stamp.tv_nsec
                         - (int64_t)imu_age_us * 1000LL;
        if (imu_ns < 0)                      // before the epoch sync landed: the
            imu_ns = (int64_t)time_stamp.tv_sec * 1000000000LL + time_stamp.tv_nsec;   // odom stamp, never 0
        imu_msg->header.stamp.sec = (int32_t)(imu_ns / 1000000000LL);
        imu_msg->header.stamp.nanosec = (uint32_t)(imu_ns % 1000000000LL);
    }

    if (publish_mag)
    {
        mag_msg->header.stamp.sec = time_stamp.tv_sec;
        mag_msg->header.stamp.nanosec = time_stamp.tv_nsec;
    }

    // One XRCE flush for the whole cycle instead of one per rcl_publish():
    // the messages leave in a single framed transport write.
    lino_xrce_batch_begin();
    if (imu_present)
        RCSOFTCHECK(rcl_publish(&imu_publisher, imu_msg, NULL));
    if (publish_mag)
        RCSOFTCHECK(rcl_publish(&mag_publisher, mag_msg, NULL));
    RCSOFTCHECK(rcl_publish(&odom_publisher, odom_msg, NULL));
    if (publish_battery) {
    // Sampled at 10 Hz, published at 1 Hz ONLY. The dip detector used to send an
    // extra message on the spot, so /battery's rate followed the load -- and it
    // sat behind #ifdef BATTERY_DIP, which nothing ever defined, so no image had
    // it at all. Now it is always on: the 1 Hz message carries the SAG, the
    // lowest voltage the pack reached during that second, instead of an average
    // that hides it; a dip is logged, never published. 10 Hz catches a sag (the
    // pack's own time constant is ~400 ms) without an I2C read every cycle. The
    // running average stays: the percentage is read from it (a percentage that
    // jumped with every acceleration would mean nothing), and so is the voltage
    // the kinematics track (rpm_track_voltage).
    static float sag_v = 0.0f;
    static sensor_msgs__msg__BatteryState sample;
    EXECUTE_EVERY_N_MS(BATTERY_SAMPLE_MS, {
        sample = readBattery();
        if (sample.voltage > 1.0f) {
            if (sag_v <= 0.0f || sample.voltage < sag_v) sag_v = sample.voltage;
            if (prev_voltage <= 1.0f) prev_voltage = sample.voltage;
            if (!skip_dip && sample.voltage < prev_voltage * battery_dip) {
                syslog(LOG_WARNING, "%s voltage dip %.2f (average %.2f)", __FUNCTION__,
                       sample.voltage, prev_voltage);
                skip_dip = 1000 / BATTERY_SAMPLE_MS;     // at most one line a second
            }
            prev_voltage = sample.voltage * 0.1f + prev_voltage * 0.9f;
        }
        if (skip_dip) skip_dip--;
    });
    // PHASE 40 ms — keep /battery off the cycle /sonar and /pressure ride on.
    EXECUTE_EVERY_N_MS_PHASED(BATTERY_TIMER, 40, {
        *battery_msg = sample;
        battery_msg->header.stamp.sec = time_stamp.tv_sec;
        battery_msg->header.stamp.nanosec = time_stamp.tv_nsec;
        battery_msg->voltage = prev_voltage;
        getBatteryPercentage(battery_msg);           // from the average
        if (sag_v > 0.0f) battery_msg->voltage = sag_v;
        sag_v = 0.0f;
        RCSOFTCHECK(rcl_publish(&battery_publisher, battery_msg, NULL));
    });
    }
    if (safety_stop_on)
    {
        safety_stop_msg.data = safety_stopped;
        RCSOFTCHECK(rcl_publish(&safety_stop_publisher, &safety_stop_msg, NULL));
    }
    if (publish_range)
    {
        // Either a real HC-SR04 on the pins the env named, or a simulated
        // ultrasonic cone raycast from the same room the simulated LiDAR uses.
        // The simulated one is the robot's own feedback that something is
        // ahead -- wheel odometry cannot provide it, because the wheels keep
        // turning when the robot is stopped against something.
        EXECUTE_EVERY_N_MS(RANGE_TIMER, {
            if (range_sim)
            {
                // rangeAheadM() answers -1 for "nothing in the cone", which is
                // the right answer for the hazard stop below ROS (a missing
                // return must not brake the robot) and the WRONG one to put on
                // the wire: nav2_collision_monitor rejects any Range outside
                // [min_range, max_range] and treats a rejected source as a
                // DEAD one -- "Robot to stop due to invalid source" -- so an
                // open room reads exactly like a failed sensor and the robot
                // never moves again. Clear is max_range, and it is inside the
                // span. Same rule as the real sensor: see range.cpp.
                const float ahead = sim_ld19->rangeAheadM();
                range_msg->field_of_view = (float)SIM_SONAR_CONE_DEG * (float)DEG_TO_RAD;
                range_msg->min_range = SIM_SONAR_MIN_RANGE_M;
                range_msg->max_range = SIM_SONAR_MAX_RANGE_M;
                range_msg->range =
                    (ahead < 0.0f || ahead > SIM_SONAR_MAX_RANGE_M) ? SIM_SONAR_MAX_RANGE_M
                    : (ahead < SIM_SONAR_MIN_RANGE_M)               ? SIM_SONAR_MIN_RANGE_M
                                                                     : ahead;
                range_msg->radiation_type = sensor_msgs__msg__Range__ULTRASOUND;
            }
            else
            {
                *range_msg = getRange();
            }
            range_msg->header.stamp.sec = time_stamp.tv_sec;
            range_msg->header.stamp.nanosec = time_stamp.tv_nsec;
            RCSOFTCHECK(rcl_publish(&range_publisher, range_msg, NULL)) });
    }
    // The 8x8 ToF: each frame as it completes (15 Hz, tof.cpp paces the requests).
    if (tof_pub_ready && tofTakeFrame(tof_buf))
    {
        tof_msg.data.data = tof_buf;
        tof_msg.data.size = TOF_FRAME_BYTES;
        tof_msg.data.capacity = TOF_FRAME_BYTES;
        RCSOFTCHECK(rcl_publish(&tof_publisher, &tof_msg, NULL));
    }
    // PHASE 60 ms — the barometer's 1 Hz burst lands between the /sonar (≈20 ms)
    // and /battery (40 ms) cycles, not on top of them.
    if (publish_env)
        EXECUTE_EVERY_N_MS_PHASED(ENV_TIMER, 60, {
            EnvData e = readEnv();
            if (e.valid)
            {
                pressure_msg.header.stamp.sec = time_stamp.tv_sec;
                pressure_msg.header.stamp.nanosec = time_stamp.tv_nsec;
                pressure_msg.fluid_pressure = e.pressure;
                temperature_msg.header.stamp = pressure_msg.header.stamp;
                temperature_msg.temperature = e.temperature;
                RCSOFTCHECK(rcl_publish(&pressure_publisher, &pressure_msg, NULL));
                RCSOFTCHECK(rcl_publish(&temperature_publisher, &temperature_msg, NULL));
                if (envHasHumidity())
                {
                    humidity_msg.header.stamp = pressure_msg.header.stamp;
                    humidity_msg.relative_humidity = e.humidity;
                    RCSOFTCHECK(rcl_publish(&humidity_publisher, &humidity_msg, NULL));
                }
            }
        });
    lino_xrce_batch_end();
    diagTime(DIAGT_PUB, micros() - pub_t0);
}

#if defined(LINO_ZEPHYR)
// The UNO Q's STM32 (Zephyr). Two things differ from the branches below, and both
// cost timestamps.
//
// 1. XRCE keeps its own time with clock_gettime(CLOCK_REALTIME) on Zephyr (its
//    util/time.c), so the _POSIX_TIMERS branch's clock_settime(CLOCK_REALTIME) moved
//    the very clock the session's sync offset and timeouts are measured against. Here
//    the epoch is an offset to the monotonic uptime, at microseconds, and XRCE's clock
//    is never touched.
// 2. One exchange at connect, then never again, left every stamp of a session ~140 ms
//    behind the robot computer's clock (2026-10-05): scans stamped by the host driver
//    then sat "in the future" of the EKF's odom TF, collision_monitor dropped the laser
//    as an invalid source and stopped the robot mid-leg. So the sync is NTP's: at
//    connect the exchange with the shortest round trip of five (the least-delayed one
//    has the least asymmetry error), then the best of three every 10 s.
// 3. A resync is kept when its error (at most half its round trip) is smaller than how
//    far the clock may have drifted since the last one kept (TIME_DRIFT_PPM_BOUND of the
//    time since), or when it is as quick as the best seen. Kept only when "no worse than
//    twice the best seen" (2 ms), every resync of a loaded link -- odometry, IMU and the
//    LiDAR's raw packets on the same UART -- was refused: the offset was set once at
//    connect and the stamps fell 280 ppm behind for the whole session, 168 ms after ten
//    minutes, and slam_toolbox's one-scan queue dropped the scans waiting for an odom TF
//    that old (MC200, 2026-10-17).
#include <zephyr/sys/printk.h>     // the RAM console: syslog has no Wi-Fi to leave by here
extern uint64_t _lino_zephyr_now_us();
static int64_t zephyr_epoch_offset_us = 0;      // epoch_us - uptime_us
static bool zephyr_time_ok = false;
static int64_t zephyr_best_rtt_us = INT64_MAX;
static uint64_t zephyr_synced_at_us = 0;        // uptime of the last offset kept
#define TIME_DRIFT_PPM_BOUND 1000               // the most a board clock is taken to drift

static bool zephyrSyncOnce(int timeout_ms, int64_t *rtt_us, int64_t *offset_us)
{
    const uint64_t t0 = _lino_zephyr_now_us();
    if (rmw_uros_sync_session(timeout_ms) != RMW_RET_OK || !rmw_uros_epoch_synchronized())
        return false;
    const int64_t epoch_us = rmw_uros_epoch_nanos() / 1000;
    const uint64_t t1 = _lino_zephyr_now_us();
    *rtt_us = (int64_t)(t1 - t0);
    *offset_us = epoch_us - (int64_t)t1;
    return true;
}

static bool zephyrSync(int tries, int timeout_ms)
{
    int64_t best_rtt = INT64_MAX, best_off = 0;
    for (int i = 0; i < tries; i++) {
        int64_t rtt, off;
        if (zephyrSyncOnce(timeout_ms, &rtt, &off) && rtt < best_rtt) {
            best_rtt = rtt;
            best_off = off;
        }
    }
    if (best_rtt == INT64_MAX)
        return false;
    if (zephyr_time_ok && best_rtt > 2 * zephyr_best_rtt_us && best_rtt > 2000) {
        // A delayed exchange may be off by half its round trip; keep it only when the
        // clock may by now be off by more than that.
        const int64_t since_us = (int64_t)(_lino_zephyr_now_us() - zephyr_synced_at_us);
        const int64_t drift_us = since_us / 1000000 * TIME_DRIFT_PPM_BOUND;
        if (best_rtt / 2 >= drift_us)
            return true;
    }
    if (best_rtt < zephyr_best_rtt_us)
        zephyr_best_rtt_us = best_rtt;
    printk("[time] sync: rtt %ld us, offset moved %ld us\n",
           (long)best_rtt, (long)(zephyr_time_ok ? best_off - zephyr_epoch_offset_us : 0));
    zephyr_epoch_offset_us = best_off;
    zephyr_synced_at_us = _lino_zephyr_now_us();
    zephyr_time_ok = true;
    return true;
}

bool syncTime()
{
    zephyr_best_rtt_us = INT64_MAX;     // a new session: its own round trips
    return zephyrSync(5, 100);
}

static void resyncTime()
{
    EXECUTE_EVERY_N_MS(10000, { zephyrSync(3, 20); });
}

struct timespec getTime()
{
    struct timespec tp = {0};
    const int64_t us = (int64_t)_lino_zephyr_now_us() + zephyr_epoch_offset_us;
    tp.tv_sec = (time_t)(us / 1000000);
    tp.tv_nsec = (long)((us % 1000000) * 1000);
    return tp;
}
#else
// ESP32 and RP2: the epoch is an offset to a monotonic microsecond counter, as on
// Zephyr above, and the clock micro-ROS keeps its own time on (CLOCK_REALTIME,
// uxr_nanos) is never written. Writing the epoch into it, as this did up to
// rc-20261030.2, moved the clock the next session's sync is measured against, and
// once that clock read past 2^31 s the sync request's int32 seconds wrapped and
// every later epoch came back exactly 2^31 s off (see setup()). A sync is also
// held to a plausible epoch -- int32 seconds, after 2023 -- and, until one lands,
// retried every second (resyncTime) instead of leaving the session on uptime stamps.
#define TIME_EPOCH_MIN_S 1700000000LL           // 2023-11: no agent clock is older
#ifndef TIME_RESYNC_MS
#define TIME_RESYNC_MS 30000                    // periodic resync for RTC-less hosts (e.g. Pi NTP step)
#endif
static int64_t epoch_offset_us = 0;             // epoch_us - monotonic_us
static bool time_ok = false;

static inline int64_t monotonicUs()
{
#if defined(LINO_HOST)
    return (int64_t)_lino_host_now_us();        // the Sim MCU: CLOCK_MONOTONIC (shim/Arduino.h)
#elif defined(ESP32)
    return (int64_t)esp_timer_get_time();
#else
    return (int64_t)time_us_64();               // RP2 (pico SDK)
#endif
}

static bool syncTimeWithTimeout(int timeout_ms)
{
    if (rmw_uros_sync_session(timeout_ms) != RMW_RET_OK || !rmw_uros_epoch_synchronized())
        return false;
    const int64_t epoch_us = rmw_uros_epoch_nanos() / 1000;
    const int64_t now_us = monotonicUs();
    const int64_t epoch_s = epoch_us / 1000000;
    if (epoch_s < TIME_EPOCH_MIN_S || epoch_s > INT32_MAX) {
        syslog(LOG_WARNING, "%s implausible epoch %lld s refused %lu",
               __FUNCTION__, (long long)epoch_s, millis());
        return false;
    }
    epoch_offset_us = epoch_us - now_us;
    time_ok = true;
    return true;
}

bool syncTime()
{
    return syncTimeWithTimeout(1000);
}

static void resyncTime()
{
    if (!time_ok)
        EXECUTE_EVERY_N_MS(1000, { syncTimeWithTimeout(50); });
    else if (TIME_RESYNC_MS > 0)
        EXECUTE_EVERY_N_MS(TIME_RESYNC_MS, { syncTimeWithTimeout(50); });
}

struct timespec getTime()
{
    struct timespec tp = {0};
    const int64_t us = monotonicUs() + epoch_offset_us;
    tp.tv_sec = (time_t)(us / 1000000);
    tp.tv_nsec = (long)((us % 1000000) * 1000);
    return tp;
}
#endif

void rclErrorLoop() 
{
    // Deliberately does not feed the watchdog. On ESP32 this loop is a recovery
    // path -- runOta() can still take a new image over the air -- so it must be
    // allowed to run forever. On RP2 there is no OTA to wait for and no watchdog
    // was armed before this change, which made a failed createEntities() a
    // permanent blinking board; now it reboots and retries.
    while(true)
    {
        flashLED(2); // flash 2 times
        runOta();
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
        wdtFeed();
#endif
    }
}

void flashLED(int n_times)
{
    for(int i=0; i<n_times; i++)
    {
        ledWrite(HIGH);
        delay(150);
        ledWrite(LOW);
        delay(150);
    }
    delay(1000);
}
