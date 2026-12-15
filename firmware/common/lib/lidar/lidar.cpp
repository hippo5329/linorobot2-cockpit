// Copyright (c) 2023 Thomas Chou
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
//
// Push lidar data to a UDP server, which will push laser scan message
// TODO: add PWM closed loop control the scan frequency
// TODO: add TCP for reliable data packet sequence
//
#include <Arduino.h>
#include "config.h"
#include "syslog.h"
#include "mcu_env.h"
#include "cam_bridge.h"
#include <string.h>

// Forwarding a PHYSICAL LiDAR's bytes to a UDP server. The gate was
// `#if defined(USE_LIDAR_UDP) && !defined(USE_SIM_LD19)`, which made this an
// either/or decided by the build: an image that carried the emulator could
// never forward a real LiDAR, and an image that forwarded one could never
// simulate. Both now compile, and initLidar() picks at boot from `lidar_comm`
// and `sim_ld19`.
//
// The remaining gate is ARCHITECTURE: this needs WiFiUdp and a spare
// HardwareSerial, neither of which exists on a bare RP2040/RP2350.
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Ticker.h>
#define BUFSIZE 512

#ifndef LIDAR_SERIAL
#define LIDAR_SERIAL 1
#endif
#ifndef LIDAR_RXD
#define LIDAR_RXD -1
#endif
#ifndef LIDAR_BAUDRATE
#define LIDAR_BAUDRATE 230400
#endif
// Read from the env at every use; these answer only for a board whose env has
// never been written. A released image names no host -- see sim_ld19.h.
#ifndef LIDAR_SERVER_DEFAULT
#define LIDAR_SERVER_DEFAULT IPAddress(192, 168, 1, 100)
#endif
#ifndef LIDAR_PORT_DEFAULT
#define LIDAR_PORT_DEFAULT 8889
#endif
#ifndef LIDAR_SERVER
#define LIDAR_SERVER envIP("lidar_ip", LIDAR_SERVER_DEFAULT)
#endif
#ifndef LIDAR_PORT
#define LIDAR_PORT   envU16("lidar_port", LIDAR_PORT_DEFAULT)
#endif
#ifndef LIDAR_POWEROFF
#define LIDAR_POWEROFF -1
#endif

HardwareSerial comm(LIDAR_SERIAL);
WiFiUDP udp;
uint8_t buf[BUFSIZE];

// Resolved in initLidar(): -1 for "not wired", and forwarding stays off unless
// this board is actually the tap for a real LiDAR.
static int  lidar_rx = -1;
static int  lidar_poweroff = -1;
static bool forwarding = false;

// Bytes the board sends the LiDAR once its UART is open (env lidar_init, hex;
// written for a model that needs telling -- the LDROBOT LD14P does not spin until
// it receives 54 A0 04 00 00 00 00 5E). Sent three times, a second apart: the
// LiDAR may still be booting from the gpio_out that powered it, and a start
// command to a running LiDAR is harmless. Needs lidar_tx, the pin wired to the
// LiDAR's RX; the firmware knows no model, only the bytes.
static uint8_t lidar_init_bytes[32];
static size_t  lidar_init_len = 0;
static int     lidar_init_sent = 0;
static Ticker  lidar_init_ticker;

static size_t parseHex(const char *hex, uint8_t *out, size_t max)
{
    size_t n = 0;
    while (hex && *hex && n < max)
    {
        while (*hex == ' ' || *hex == ':' || *hex == ',')
            hex++;
        if (!hex[0] || !hex[1])
            break;
        char pair[3] = {hex[0], hex[1], 0};
        char *end = NULL;
        long v = strtol(pair, &end, 16);
        if (end != pair + 2)
            return 0;   // not hex: send nothing rather than garbage
        out[n++] = (uint8_t)v;
        hex += 2;
    }
    return n;
}

static void sendLidarInit(void)
{
    comm.write(lidar_init_bytes, lidar_init_len);
    if (++lidar_init_sent >= 3)
        lidar_init_ticker.detach();
}



// One line per second at most, with the count. Every error was a syslog packet,
// and an OTA write stalls this UART long enough to overflow its FIFO hundreds of
// times a second: a real tracked robot's flood of "err 3" over Wi-Fi starved the update,
// which died at 69 % and 97 % (2026-10-10).
static volatile bool paused = false;
void rx_err_callback(hardwareSerial_error_t err)
{
  static uint32_t last_ms = 0, count = 0;
  count++;
  if (paused)
    return;
  const uint32_t now = millis();
  if (last_ms && now - last_ms < 1000)
    return;
  syslog(LOG_INFO, "%s err %d (x%u)", __FUNCTION__, err, (unsigned)count);
  last_ms = now;
  count = 0;
}

// The OTA hook: nothing goes out on the radio but the update. The UART is still
// drained (rx_callback drops the bytes) so the driver never blocks on it.
void pauseLidar(void)
{
  paused = true;
}

static IPAddress lidar_server_ip;
static uint16_t  lidar_server_port = LIDAR_PORT_DEFAULT;

// On-board LD19 packet parser for hardware-level MCU collision avoidance.
// Inspects the 47-byte LD19 packets as lidar_udp_task drains the UART so the
// MCU enforces front/rear obstacle stops directly in moveBase() even without
// Wi-Fi, ROS 2, or Nav2 collision_monitor.
static const uint8_t kLd19CrcTable[256] = {
  0x00,0x4d,0x9a,0xd7,0x79,0x34,0xe3,0xae,0xf2,0xbf,0x68,0x25,0x8b,0xc6,0x11,0x5c,
  0xa9,0xe4,0x33,0x7e,0xd0,0x9d,0x4a,0x07,0x5b,0x16,0xc1,0x8c,0x22,0x6f,0xb8,0xf5,
  0x1f,0x52,0x85,0xc8,0x66,0x2b,0xfc,0xb1,0xed,0xa0,0x77,0x3a,0x94,0xd9,0x0e,0x43,
  0xb6,0xfb,0x2c,0x61,0xcf,0x82,0x55,0x18,0x44,0x09,0xde,0x93,0x3d,0x70,0xa7,0xea,
  0x3e,0x73,0xa4,0xe9,0x47,0x0a,0xdd,0x90,0xcc,0x81,0x56,0x1b,0xb5,0xf8,0x2f,0x62,
  0x97,0xda,0x0d,0x40,0xee,0xa3,0x74,0x39,0x65,0x28,0xff,0xb2,0x1c,0x51,0x86,0xcb,
  0x21,0x6c,0xbb,0xf6,0x58,0x15,0xc2,0x8f,0xd3,0x9e,0x49,0x04,0xaa,0xe7,0x30,0x7d,
  0x88,0xc5,0x12,0x5f,0xf1,0xbc,0x6b,0x26,0x7a,0x37,0xe0,0xad,0x03,0x4e,0x99,0xd4,
  0x7c,0x31,0xe6,0xab,0x05,0x48,0x9f,0xd2,0x8e,0xc3,0x14,0x59,0xf7,0xba,0x6d,0x20,
  0xd5,0x98,0x4f,0x02,0xac,0xe1,0x36,0x7b,0x27,0x6a,0xbd,0xf0,0x5e,0x13,0xc4,0x89,
  0x63,0x2e,0xf9,0xb4,0x1a,0x57,0x80,0xcd,0x91,0xdc,0x0b,0x46,0xe8,0xa5,0x72,0x3f,
  0xca,0x87,0x50,0x1d,0xb3,0xfe,0x29,0x64,0x38,0x75,0xa2,0xef,0x41,0x0c,0xdb,0x96,
  0x42,0x0f,0xd8,0x95,0x3b,0x76,0xa1,0xec,0xb0,0xfd,0x2a,0x67,0xc9,0x84,0x53,0x1e,
  0xeb,0xa6,0x71,0x3c,0x92,0xdf,0x08,0x45,0x19,0x54,0x83,0xce,0x60,0x2d,0xfa,0xb7,
  0x5d,0x10,0xc7,0x8a,0x24,0x69,0xbe,0xf3,0xaf,0xe2,0x35,0x78,0xd6,0x9b,0x4c,0x01,
  0xf4,0xb9,0x6e,0x23,0x8d,0xc0,0x17,0x5a,0x06,0x4b,0x9c,0xd1,0x7f,0x32,0xe5,0xa8
};

static volatile uint16_t ld19_front_min_mm = 0xFFFF;
static volatile uint16_t ld19_rear_min_mm  = 0xFFFF;
static volatile uint32_t ld19_last_pkt_ms  = 0;

static uint8_t  ld19_pkt[47];
static uint8_t  ld19_pos = 0;
static uint16_t ld19_cur_front_mm = 0xFFFF;
static uint16_t ld19_cur_rear_mm  = 0xFFFF;
static uint16_t ld19_last_ang_cdeg = 0;

static void ld19_parse_bytes(const uint8_t *data, size_t n)
{
  for (size_t k = 0; k < n; k++) {
    uint8_t b = data[k];
    if (ld19_pos == 0) {
      if (b == 0x54) ld19_pkt[ld19_pos++] = b;
      continue;
    }
    if (ld19_pos == 1) {
      if (b == 0x2C) {
        ld19_pkt[ld19_pos++] = b;
      } else {
        ld19_pos = (b == 0x54) ? 1 : 0;
        if (ld19_pos) ld19_pkt[0] = 0x54;
      }
      continue;
    }
    ld19_pkt[ld19_pos++] = b;
    if (ld19_pos < 47) continue;
    ld19_pos = 0;

    uint8_t crc = 0;
    for (int i = 0; i < 46; i++) crc = kLd19CrcTable[(crc ^ ld19_pkt[i]) & 0xFF];
    if (crc != ld19_pkt[46]) continue;

    uint16_t start_ang = (uint16_t)ld19_pkt[4] | ((uint16_t)ld19_pkt[5] << 8);
    uint16_t end_ang   = (uint16_t)ld19_pkt[42] | ((uint16_t)ld19_pkt[43] << 8);
    uint32_t diff = (end_ang >= start_ang) ? (end_ang - start_ang) : (36000u + end_ang - start_ang);
    if (diff > 4500u) continue;  // reject implausible angle span (>45 deg per 12 pts)

    // Revolution wrap: latch completed revolution's min ranges
    if (start_ang < 2000u && ld19_last_ang_cdeg > 34000u) {
      ld19_front_min_mm = ld19_cur_front_mm;
      ld19_rear_min_mm  = ld19_cur_rear_mm;
      ld19_cur_front_mm = 0xFFFF;
      ld19_cur_rear_mm  = 0xFFFF;
    }
    ld19_last_ang_cdeg = end_ang;

    for (int i = 0; i < 12; i++) {
      const uint8_t *pt = &ld19_pkt[6 + i * 3];
      uint16_t dist_mm = (uint16_t)pt[0] | ((uint16_t)pt[1] << 8);
      uint8_t  inten   = pt[2];
      // Ignore self-returns (<150 mm) and noise/out-of-range
      if (dist_mm < 150u || dist_mm > 12000u || inten < 15u) continue;
      uint32_t ang = (start_ang + (diff * (uint32_t)i) / 11u) % 36000u;
      if (ang <= 3000u || ang >= 33000u) {
        if (dist_mm < ld19_cur_front_mm) ld19_cur_front_mm = dist_mm;
        if (dist_mm < ld19_front_min_mm) ld19_front_min_mm = dist_mm;
      } else if (ang >= 15000u && ang <= 21000u) {
        if (dist_mm < ld19_cur_rear_mm) ld19_cur_rear_mm = dist_mm;
        if (dist_mm < ld19_rear_min_mm) ld19_rear_min_mm = dist_mm;
      }
    }
    ld19_last_pkt_ms = millis();
  }
}

bool lidarForwardingActive(void)
{
  return forwarding;
}

float lidarFrontMinM(uint32_t max_age_ms)
{
  if (!forwarding) return -1.0f;
  const uint32_t last = ld19_last_pkt_ms;
  if (last == 0 || (uint32_t)(millis() - last) > max_age_ms) return 0.0f;  // fail-closed
  const uint16_t mm = ld19_front_min_mm;
  return (mm == 0xFFFF) ? -1.0f : (float)mm / 1000.0f;
}

float lidarRearMinM(uint32_t max_age_ms)
{
  if (!forwarding) return -1.0f;
  const uint32_t last = ld19_last_pkt_ms;
  if (last == 0 || (uint32_t)(millis() - last) > max_age_ms) return 0.0f;  // fail-closed
  const uint16_t mm = ld19_rear_min_mm;
  return (mm == 0xFFFF) ? -1.0f : (float)mm / 1000.0f;
}

// Dedicated FreeRTOS task drains the LiDAR UART and sends UDP datagrams off the
// UART event task. Calling lwIP udp.endPacket() inside comm.onReceive() starved
// the UART RX FIFO on ESP32 core 3, desyncing LD19 frames down to 7-10/456 valid
// beams per revolution (reproduced on TS100 GenDrv 2026-12-15).
static void lidar_udp_task(void *arg)
{
  (void)arg;
  size_t len = 0;
  for (;;) {
    int avail = comm.available();
    if (avail > 0) {
      size_t want = BUFSIZE - len;
      if ((size_t)avail < want) want = (size_t)avail;
      size_t cc = comm.read(buf + len, want);
      if (!forwarding || paused) {
        len = 0;
        continue;
      }
      ld19_parse_bytes(buf + len, cc);
      len += cc;
      if (len >= 128) {
        if (camBridgeBackupActive()) {
          camBridgeSendLidar(buf, len);
        } else if (WiFi.status() == WL_CONNECTED) {
          udp.beginPacket(lidar_server_ip, lidar_server_port);
          udp.write(buf, len);
          udp.endPacket();
        }
        len = 0;
      }
    } else {
      vTaskDelay(pdMS_TO_TICKS(2));
    }
  }
}

void poweronLidar(void)
{
    if (lidar_poweroff >= 0)
        digitalWrite(lidar_poweroff, LOW);
}

void poweroffLidar(void)
{
    if (lidar_poweroff >= 0)
        digitalWrite(lidar_poweroff, HIGH);
}

// A generous default, because the cost of getting it wrong is asymmetric. An
// LD19 streams ~17.6 KB/s (375 packets/s of 47 bytes); at the old 1024 the
// buffer holds 58 ms of scan, and any control-loop iteration that overruns
// that drops bytes mid-packet -- which does not degrade the scan, it desyncs
// the framing until the next header. 4 KB buys ~230 ms, comfortably longer
// than any stall the control loop can produce, for 3 KB of an ESP32's 320 KB.
#ifndef LIDAR_RX_BUFFER_SIZE
#define LIDAR_RX_BUFFER_SIZE 4096
#endif

// The firmware's lidarUartOpen() hook (src/main.cpp) for the ESP32 family: a real LD19 on
// `rx_pin`, read by the raw_scan forwarder (pumpRealLidar) and sent to the robot computer as
// /raw_scan over micro-ROS -- lidar_comm `topic`, on the serial link (the GenDrv's 1.5 Mbaud)
// or over Wi-Fi. It is the UDP forwarder's own UART: the two are exclusive (initLidar()
// forwards only for lidar_comm udp), so in topic mode nothing else opens `comm`. Only the RX
// pin is used; the LD19 needs nothing sent to it. Same 4 KB buffer as the forwarder, for the
// same reason. Until 2026-10-08 only the UNO Q (Zephyr) had this hook, and a GenDrv set to
// topic with a real LD19 published no /raw_scan at all.
Stream *lidarUartOpen(int rx_pin, uint32_t baud)
{
  if (rx_pin < 0)
    return nullptr;
  comm.setRxBufferSize(LIDAR_RX_BUFFER_SIZE);
  comm.begin(baud, SERIAL_8N1, rx_pin, -1);
  return &comm;
}

void initLidar(void) {
  initMcuEnv();
  lidar_rx = envInt("lidar_rx", LIDAR_RXD);
  lidar_poweroff = envInt("lidar_poweroff", LIDAR_POWEROFF);

  if (lidar_poweroff >= 0)
    pinMode(lidar_poweroff, OUTPUT);
  poweronLidar();

  // Forward only when this board is the tap for a REAL LiDAR going out over
  // UDP. `sim_ld19` means the scan is synthesised instead, and the emulator
  // owns the same UART -- starting both would leave whichever began last
  // holding the pin.
  const char *comm_mode = envGet("lidar_comm", LIDAR_COMM_DEFAULT);
  const bool sim = !envRealOnly() && envFlag("sim_ld19", SIM_LD19_DEFAULT);
  forwarding = (lidar_rx >= 0) && !sim
               && (strcasecmp(comm_mode, "udp") == 0
                   || strcasecmp(comm_mode, "udp_server") == 0);
  if (!forwarding) {
    Serial.printf("[lidar] UDP forwarder off (rx=%d sim_ld19=%d comm=%s)\n",
                  lidar_rx, (int)sim, comm_mode);
    return;
  }

  lidar_server_ip = LIDAR_SERVER;
  lidar_server_port = LIDAR_PORT;
  pinMode(lidar_rx, INPUT);
  comm.setRxBufferSize(LIDAR_RX_BUFFER_SIZE);
  comm.onReceiveError(rx_err_callback);
  const int lidar_tx = envInt("lidar_tx", -1);
  comm.begin(envU32("lidar_baud", LIDAR_BAUDRATE), SERIAL_8N1, lidar_rx, lidar_tx);
  xTaskCreate(lidar_udp_task, "lidar_udp", 4096, NULL, 2, NULL);
  Serial.printf("[lidar] forwarding a real LiDAR from GPIO %d to %s:%u (task)\n",
                lidar_rx, lidar_server_ip.toString().c_str(), (unsigned)lidar_server_port);
  lidar_init_len = (lidar_tx >= 0) ? parseHex(envGet("lidar_init", ""), lidar_init_bytes, sizeof(lidar_init_bytes)) : 0;
  if (lidar_init_len)
  {
    Serial.printf("[lidar] sending %u init bytes to the LiDAR on GPIO %d (x3, 1 s apart)\n",
                  (unsigned)lidar_init_len, lidar_tx);
    sendLidarInit();
    lidar_init_ticker.attach(1.0f, sendLidarInit);
  }
};
#else
void initLidar(void) {};
void poweronLidar(void) {};
void poweroffLidar(void) {};
void pauseLidar(void) {};
bool lidarForwardingActive(void) { return false; }
float lidarFrontMinM(uint32_t) { return -1.0f; }
float lidarRearMinM(uint32_t) { return -1.0f; }
#endif
