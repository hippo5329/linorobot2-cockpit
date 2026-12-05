#include "cam_bridge.h"

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_wifi.h>
#include "mcu_env.h"
#include "syslog.h"
#include "wifis.h"

namespace {

constexpr uint8_t kSync0 = 0xAA;
constexpr uint8_t kSync1 = 0x55;
constexpr uint8_t kTypeJpeg = 0x01;
constexpr uint8_t kTypeStatus = 0x02;
constexpr uint8_t kTypeUrosTx = 0x04;
constexpr uint8_t kTypeUrosRx = 0x05;
constexpr uint8_t kTypeLidarTx = 0x06;
constexpr uint8_t kTypeCtrl = 0x07;

constexpr size_t kHdrLen = 14;
constexpr size_t kMaxPayload = 1024;
constexpr size_t kMaxFrame = kHdrLen + kMaxPayload + 2;
constexpr uint32_t kCamBaud = 2000000;  // 2 Mbaud (exact 80 MHz / 40 divisor on ESP32-S3)

// Failover thresholds
constexpr uint32_t kPrimaryStallMs = 8000;   // Yahboom agent silent 8 s -> switch to S3-CAM Wi-Fi
constexpr uint32_t kBackupStallMs = 20000;   // S3-CAM agent silent 20 s -> switch back to Yahboom Wi-Fi

HardwareSerial cam_uart(2);
WiFiUDP cam_tx_udp;
WiFiUDP cam_ctrl_udp;

bool active = false;
volatile bool paused = false;
bool ctrl_listening = false;
IPAddress dest_ip;
uint16_t dest_port = 8890;
IPAddress agent_ip;
uint16_t agent_port = 8888;
uint16_t lidar_port = 8889;
uint16_t ctrl_port = 8891;

// Redundant Wi-Fi failover state
volatile bool backup_active = false;
uint32_t agent_silent_since_ms = 0;
uint32_t mode_switch_ms = 0;
uint16_t tx_seq = 0;
uint32_t uros_tx_cnt = 0;
uint32_t uros_rx_cnt = 0;
uint32_t ld_tx_cnt = 0;

// Framing parser state (S3-CAM -> Yahboom)
// Heap-allocated on demand in initCamBridge() rather than static .bss:
// frame_buf + uros_rx_q + lidar_tx_q total ~9.2 KB of DRAM, which otherwise
// overflows ESP32 dram0_0_seg under espressif32@9.0.0 even on boards with no
// camera bridge configured.
enum ParseState : uint8_t { WAIT_S0, WAIT_S1, READ_HDR, READ_BODY };
ParseState pstate = WAIT_S0;
uint8_t *frame_buf = nullptr;
size_t frame_pos = 0;
size_t frame_need = 0;

uint32_t last_ping_ms = 0;
uint32_t pkts_fwd = 0;
uint32_t crc_bad = 0;
int lidar_power_pin = -1;
int lidar_power_state = -1;

// micro-ROS RX datagram ring buffer (filled by pollCamBridge from 0x05 frames, drained by uros_transport)
constexpr size_t kUrosQSlots = 12;
constexpr size_t kUrosQMax = 512;
struct UrosSlot {
    uint16_t len;
    uint8_t data[kUrosQMax];
};
UrosSlot *uros_rx_q = nullptr;
volatile uint8_t uros_rx_head = 0;
volatile uint8_t uros_rx_tail = 0;

// LD19 TX byte ring buffer (filled by lidar.cpp UART1 callback, drained by pollCamBridge onto UART2)
constexpr size_t kLidarQSize = 2048;
uint8_t *lidar_tx_q = nullptr;
volatile size_t lidar_tx_head = 0;
volatile size_t lidar_tx_tail = 0;
portMUX_TYPE lidar_mux = portMUX_INITIALIZER_UNLOCKED;

uint16_t crc16_ccitt(const uint8_t *data, size_t len, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

void uart_send_binary(uint8_t type, const uint8_t *payload, uint16_t plen) {
    if (!active || plen > kMaxPayload) return;
    const uint32_t ts = millis();
    const uint16_t fid = ++tx_seq;
    uint8_t hdr[kHdrLen];
    hdr[0] = kSync0;
    hdr[1] = kSync1;
    hdr[2] = type;
    hdr[3] = static_cast<uint8_t>(fid & 0xFF);
    hdr[4] = static_cast<uint8_t>(fid >> 8);
    hdr[5] = 0;
    hdr[6] = 1;
    hdr[7] = static_cast<uint8_t>(ts & 0xFF);
    hdr[8] = static_cast<uint8_t>((ts >> 8) & 0xFF);
    hdr[9] = static_cast<uint8_t>((ts >> 16) & 0xFF);
    hdr[10] = static_cast<uint8_t>((ts >> 24) & 0xFF);
    hdr[11] = static_cast<uint8_t>(plen & 0xFF);
    hdr[12] = static_cast<uint8_t>(plen >> 8);
    hdr[13] = backup_active ? 0x08 : 0x00;

    uint16_t crc = crc16_ccitt(hdr + 2, 12);
    if (plen > 0) crc = crc16_ccitt(payload, plen, crc);
    uint8_t tail[2] = {static_cast<uint8_t>(crc & 0xFF), static_cast<uint8_t>(crc >> 8)};

    cam_uart.write(hdr, sizeof hdr);
    if (plen > 0) cam_uart.write(payload, plen);
    cam_uart.write(tail, 2);
}

bool handle_local_cmd(const char *cmd) {
    if (lidar_power_pin >= 0) {
        if (strcasecmp(cmd, "LIDAR off") == 0 || strcasecmp(cmd, "LIDAR low") == 0) {
            pinMode(lidar_power_pin, OUTPUT);
            digitalWrite(lidar_power_pin, LOW);
            lidar_power_state = 0;
            return true;
        }
        if (strcasecmp(cmd, "LIDAR on") == 0 || strcasecmp(cmd, "LIDAR high") == 0) {
            pinMode(lidar_power_pin, OUTPUT);
            digitalWrite(lidar_power_pin, HIGH);
            lidar_power_state = 1;
            return true;
        }
        if (strcasecmp(cmd, "LIDAR rel") == 0) {
            pinMode(lidar_power_pin, INPUT);
            lidar_power_state = -1;
            return true;
        }
    }
    if (strcasecmp(cmd, "FAILOVER") == 0) {
        camBridgeSetBackup(true, "manual FAILOVER cmd");
        return true;
    }
    if (strcasecmp(cmd, "FAILBACK") == 0 || strcasecmp(cmd, "BACKUP_DOWN") == 0) {
        camBridgeSetBackup(false, cmd);
        return true;
    }
    return false;
}

void handle_rx_frame(size_t payload_len) {
    const uint8_t type = frame_buf[2];
    const uint8_t *payload = frame_buf + kHdrLen;
    if (type == kTypeUrosRx) {
        if (payload_len > 0 && payload_len <= kUrosQMax) {
            const uint8_t next = static_cast<uint8_t>((uros_rx_head + 1) % kUrosQSlots);
            if (next != uros_rx_tail) {
                uros_rx_q[uros_rx_head].len = static_cast<uint16_t>(payload_len);
                memcpy(uros_rx_q[uros_rx_head].data, payload, payload_len);
                uros_rx_head = next;
                ++uros_rx_cnt;
            }
        }
        return;
    }
    if (type == kTypeCtrl) {
        char cmd[128];
        const size_t n = payload_len < sizeof(cmd) - 1 ? payload_len : sizeof(cmd) - 1;
        memcpy(cmd, payload, n);
        cmd[n] = '\0';
        handle_local_cmd(cmd);
        return;
    }
    // Normal camera/status frame (0x01 / 0x02): forward over Yahboom Wi-Fi when primary
    if (paused || backup_active || WiFi.status() != WL_CONNECTED) return;
    if (type == kTypeJpeg || type == kTypeStatus) {
        cam_tx_udp.beginPacket(dest_ip, dest_port);
        cam_tx_udp.write(frame_buf, kHdrLen + payload_len);
        if (cam_tx_udp.endPacket()) {
            ++pkts_fwd;
        }
    }
}

void feed_byte(uint8_t b) {
    switch (pstate) {
        case WAIT_S0:
            if (b == kSync0) {
                frame_buf[0] = b;
                pstate = WAIT_S1;
            }
            break;
        case WAIT_S1:
            if (b == kSync1) {
                frame_buf[1] = b;
                frame_pos = 2;
                pstate = READ_HDR;
            } else if (b != kSync0) {
                pstate = WAIT_S0;
            }
            break;
        case READ_HDR:
            frame_buf[frame_pos++] = b;
            if (frame_pos == kHdrLen) {
                const uint16_t plen = static_cast<uint16_t>(frame_buf[11]) |
                                      (static_cast<uint16_t>(frame_buf[12]) << 8);
                if (plen > kMaxPayload) {
                    pstate = WAIT_S0;
                } else {
                    frame_need = kHdrLen + plen + 2;
                    pstate = READ_BODY;
                }
            }
            break;
        case READ_BODY:
            frame_buf[frame_pos++] = b;
            if (frame_pos >= frame_need) {
                const size_t plen = frame_need - kHdrLen - 2;
                const uint16_t got_crc = static_cast<uint16_t>(frame_buf[kHdrLen + plen]) |
                                         (static_cast<uint16_t>(frame_buf[kHdrLen + plen + 1]) << 8);
                const uint16_t calc_crc = crc16_ccitt(frame_buf + 2, (kHdrLen - 2) + plen);
                if (got_crc == calc_crc) {
                    handle_rx_frame(plen);
                } else {
                    ++crc_bad;
                }
                pstate = WAIT_S0;
            }
            break;
    }
}

void drain_lidar_tx_queue() {
    if (!backup_active) {
        portENTER_CRITICAL(&lidar_mux);
        lidar_tx_tail = lidar_tx_head;
        portEXIT_CRITICAL(&lidar_mux);
        return;
    }
    uint8_t tmp[512];
    size_t n = 0;
    portENTER_CRITICAL(&lidar_mux);
    while (lidar_tx_tail != lidar_tx_head && n < sizeof(tmp)) {
        tmp[n++] = lidar_tx_q[lidar_tx_tail];
        lidar_tx_tail = (lidar_tx_tail + 1) % kLidarQSize;
    }
    portEXIT_CRITICAL(&lidar_mux);
    if (n > 0) {
        uart_send_binary(kTypeLidarTx, tmp, static_cast<uint16_t>(n));
        ++ld_tx_cnt;
    }
}

}  // namespace

void initCamBridge(void) {
    initMcuEnv();
    const int rx = envInt("cam_rx", -1);
    const int tx = envInt("cam_tx", -1);
    if (rx < 0) {
        active = false;
        return;
    }
    if (!frame_buf) frame_buf = static_cast<uint8_t *>(malloc(kMaxFrame));
    if (!uros_rx_q) uros_rx_q = static_cast<UrosSlot *>(malloc(sizeof(UrosSlot) * kUrosQSlots));
    if (!lidar_tx_q) lidar_tx_q = static_cast<uint8_t *>(malloc(kLidarQSize));
    if (!frame_buf || !uros_rx_q || !lidar_tx_q) {
        Serial.println("[cam_bridge] OOM allocating bridge buffers; disabled");
        active = false;
        return;
    }
    agent_ip = envIP("agent_ip", IPAddress(192, 168, 1, 100));
    agent_port = envU16("agent_port", 8888);
    lidar_port = envU16("lidar_port", 8889);
    dest_ip = envIP("cam_ip", envIP("lidar_ip", agent_ip));
    dest_port = envU16("cam_port", 8890);
    ctrl_port = envU16("cam_ctrl_port", 8891);
    const uint32_t baud = envU32("cam_baud", kCamBaud);

    cam_uart.setRxBufferSize(16384);
    cam_uart.setTxBufferSize(16384);
    cam_uart.begin(baud, SERIAL_8N1, rx, tx);
    cam_uart.setRxFIFOFull(32);
    active = true;
    paused = false;
    backup_active = false;
    ctrl_listening = false;
    last_ping_ms = 0;
    agent_silent_since_ms = 0;
    mode_switch_ms = millis();
    const int default_pwr_pin = (envInt("lidar_rx", -1) == 35) ? 36 : -1;
    lidar_power_pin = envInt("lidar_power_pin", default_pwr_pin);
    if (lidar_power_pin >= 0) {
        pinMode(lidar_power_pin, OUTPUT);
        digitalWrite(lidar_power_pin, HIGH);
        lidar_power_state = 1;
    }
    Serial.printf("[cam_bridge] UART2 rx=%d tx=%d baud=%lu -> cam %s:%u (ctrl udp:%u ld_pwr=%d failover=1)\n",
                  rx, tx, (unsigned long)baud, dest_ip.toString().c_str(), (unsigned)dest_port,
                  (unsigned)ctrl_port, lidar_power_pin);
}

void pauseCamBridge(void) {
    paused = true;
}

bool camBridgeBackupActive(void) {
    return active && backup_active;
}

void camBridgeSetBackup(bool enable, const char *reason) {
    if (!active) return;
    if (enable == backup_active) return;
    backup_active = enable;
    agent_silent_since_ms = 0;
    mode_switch_ms = millis();
    uros_rx_head = uros_rx_tail = 0;
    if (enable) {
        if (ctrl_listening) {
            cam_ctrl_udp.stop();
            ctrl_listening = false;
        }
        cam_uart.printf("\nBACKUP ON %s %u %u %u %u\n", agent_ip.toString().c_str(),
                        (unsigned)agent_port, (unsigned)lidar_port, (unsigned)dest_port, (unsigned)ctrl_port);
        cam_uart.flush();
        WiFi.disconnect(false, false);
        WiFi.mode(WIFI_OFF);
        Serial.printf("[cam_bridge] FAILOVER -> S3-CAM backup Wi-Fi (%s)\n", reason ? reason : "");
    } else {
        cam_uart.print("\nBACKUP OFF\n");
        cam_uart.flush();
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        esp_wifi_set_max_tx_power(60);
        WiFi.reconnect();
        wifiForceReconnect();
        Serial.printf("[cam_bridge] FAILBACK -> Yahboom primary Wi-Fi (%s)\n", reason ? reason : "");
    }
}

void camBridgeNotifyAgentStatus(bool agent_ok) {
    if (!active || paused) return;
    const uint32_t now = millis();
    if (agent_ok) {
        agent_silent_since_ms = 0;
        return;
    }
    if (!agent_silent_since_ms) {
        agent_silent_since_ms = now;
        return;
    }
    const uint32_t silent_ms = now - agent_silent_since_ms;
    if (!backup_active) {
        if (silent_ms >= kPrimaryStallMs) {
            camBridgeSetBackup(true, "agent silent 8s on Yahboom Wi-Fi");
        }
    } else {
        if (silent_ms >= kBackupStallMs) {
            camBridgeSetBackup(false, "agent silent 20s on S3-CAM backup Wi-Fi");
        }
    }
}

size_t camBridgeSendUros(const uint8_t *buf, size_t len) {
    if (!active || !backup_active || !buf || len == 0 || len > kMaxPayload) return 0;
    uart_send_binary(kTypeUrosTx, buf, static_cast<uint16_t>(len));
    ++uros_tx_cnt;
    return len;
}

size_t camBridgeRecvUros(uint8_t *buf, size_t max_len) {
    if (!active || !backup_active || !buf || max_len == 0) return 0;
    if (uros_rx_tail == uros_rx_head) return 0;
    const uint16_t n = uros_rx_q[uros_rx_tail].len;
    const size_t copy_n = n <= max_len ? n : max_len;
    memcpy(buf, uros_rx_q[uros_rx_tail].data, copy_n);
    uros_rx_tail = static_cast<uint8_t>((uros_rx_tail + 1) % kUrosQSlots);
    return copy_n;
}

void camBridgeSendLidar(const uint8_t *buf, size_t len) {
    if (!active || !backup_active || !buf || len == 0) return;
    portENTER_CRITICAL(&lidar_mux);
    for (size_t i = 0; i < len; ++i) {
        const size_t next = (lidar_tx_head + 1) % kLidarQSize;
        if (next == lidar_tx_tail) break;
        lidar_tx_q[lidar_tx_head] = buf[i];
        lidar_tx_head = next;
    }
    portEXIT_CRITICAL(&lidar_mux);
}

void pollCamBridge(void) {
    if (!active) return;

    // Drain UART2 in bounded bursts so the micro-ROS control loop stays crisp.
    uint8_t chunk[512];
    for (int iter = 0; iter < 8; ++iter) {
        int avail = cam_uart.available();
        if (avail <= 0) break;
        int n = cam_uart.read(chunk, avail < (int)sizeof(chunk) ? avail : (int)sizeof(chunk));
        if (n <= 0) break;
        if (!paused) {
            for (int i = 0; i < n; ++i) feed_byte(chunk[i]);
        }
    }

    if (paused) return;

    drain_lidar_tx_queue();

    // Keep-alive PING every 3 s (in primary mode keeps S3-CAM Wi-Fi OFF; in backup mode keeps host_seen fresh).
    const uint32_t now = millis();
    if (now - last_ping_ms >= 3000) {
        last_ping_ms = now;
        if (!backup_active) {
            cam_uart.print("PING\n");
        }
    }

    // UDP control listener (only when Yahboom primary Wi-Fi is active).
    if (!backup_active && WiFi.status() == WL_CONNECTED) {
        if (!ctrl_listening) {
            ctrl_listening = cam_ctrl_udp.begin(ctrl_port);
        }
        if (ctrl_listening) {
            int pkt = cam_ctrl_udp.parsePacket();
            if (pkt > 0) {
                char cmd[128];
                int r = cam_ctrl_udp.read(cmd, min(pkt, (int)sizeof(cmd) - 1));
                if (r > 0) {
                    cmd[r] = '\0';
                    while (r > 0 && (cmd[r - 1] == '\r' || cmd[r - 1] == '\n' || cmd[r - 1] == ' '))
                        cmd[--r] = '\0';
                    if (r > 0) {
                        const bool local = handle_local_cmd(cmd);
                        if (!local) {
                            cam_uart.print(cmd);
                            cam_uart.print('\n');
                        }
                        syslog(LOG_INFO, "cam_bridge: cmd '%s' (%s, ld_pin=%d backup=%d)", cmd,
                               local ? "local" : "UART2", lidar_power_state, (int)backup_active);
                        if (!backup_active) {
                            cam_ctrl_udp.beginPacket(cam_ctrl_udp.remoteIP(), cam_ctrl_udp.remotePort());
                            cam_ctrl_udp.printf("OK %s (fwd=%u crc_bad=%u ld_pin=%d backup=%d)\n", cmd,
                                                (unsigned)pkts_fwd, (unsigned)crc_bad, lidar_power_state,
                                                (int)backup_active);
                            cam_ctrl_udp.endPacket();
                        }
                    }
                }
            }
        }
    }
}

#else
void initCamBridge(void) {}
void pollCamBridge(void) {}
void pauseCamBridge(void) {}
bool camBridgeBackupActive(void) { return false; }
void camBridgeSetBackup(bool, const char *) {}
void camBridgeNotifyAgentStatus(bool) {}
size_t camBridgeSendUros(const uint8_t *, size_t) { return 0; }
size_t camBridgeRecvUros(uint8_t *, size_t) { return 0; }
void camBridgeSendLidar(const uint8_t *, size_t) {}
#endif
