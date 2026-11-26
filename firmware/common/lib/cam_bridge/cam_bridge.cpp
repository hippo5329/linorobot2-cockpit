#include "cam_bridge.h"

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#include <Arduino.h>
#include <HardwareSerial.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "mcu_env.h"
#include "syslog.h"

namespace {

constexpr uint8_t kSync0 = 0xAA;
constexpr uint8_t kSync1 = 0x55;
constexpr size_t kHdrLen = 14;
constexpr size_t kMaxPayload = 1024;
constexpr size_t kMaxFrame = kHdrLen + kMaxPayload + 2;

HardwareSerial cam_uart(2);
WiFiUDP cam_tx_udp;
WiFiUDP cam_ctrl_udp;

bool active = false;
volatile bool paused = false;
bool ctrl_listening = false;
IPAddress dest_ip;
uint16_t dest_port = 8890;
uint16_t ctrl_port = 8891;

// Framing parser state
enum ParseState : uint8_t { WAIT_S0, WAIT_S1, READ_HDR, READ_BODY };
ParseState pstate = WAIT_S0;
uint8_t frame_buf[kMaxFrame];
size_t frame_pos = 0;
size_t frame_need = 0;

uint32_t last_ping_ms = 0;
uint32_t pkts_fwd = 0;
uint32_t crc_bad = 0;

uint16_t crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                                 : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

void forward_frame(size_t payload_len) {
    if (paused || WiFi.status() != WL_CONNECTED) return;
    cam_tx_udp.beginPacket(dest_ip, dest_port);
    cam_tx_udp.write(frame_buf, kHdrLen + payload_len);
    cam_tx_udp.endPacket();
    ++pkts_fwd;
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
                    forward_frame(plen);
                } else {
                    ++crc_bad;
                }
                pstate = WAIT_S0;
            }
            break;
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
    const uint32_t baud = envU32("cam_baud", 1500000);
    dest_ip = envIP("cam_ip", envIP("lidar_ip", envIP("agent_ip", IPAddress(192, 168, 1, 100))));
    dest_port = envU16("cam_port", 8890);
    ctrl_port = envU16("cam_ctrl_port", 8891);

    cam_uart.setRxBufferSize(16384);
    cam_uart.setTxBufferSize(2048);
    cam_uart.begin(baud, SERIAL_8N1, rx, tx);
    cam_uart.setRxFIFOFull(32);
    active = true;
    paused = false;
    ctrl_listening = false;
    last_ping_ms = 0;
    Serial.printf("[cam_bridge] UART2 rx=%d tx=%d baud=%lu -> %s:%u (ctrl udp:%u)\n",
                  rx, tx, (unsigned long)baud, dest_ip.toString().c_str(),
                  (unsigned)dest_port, (unsigned)ctrl_port);
}

void pauseCamBridge(void) {
    paused = true;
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

    // Send periodic PING so S3-CAM knows the base controller is alive and keeps its Wi-Fi OFF.
    const uint32_t now = millis();
    if (now - last_ping_ms >= 3000) {
        last_ping_ms = now;
        cam_uart.print("PING\n");
    }

    // UDP control listener: relay host commands (e.g. "OTA 300", "CFG fps=5") to S3-CAM UART.
    if (WiFi.status() == WL_CONNECTED) {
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
                        cam_uart.print(cmd);
                        cam_uart.print('\n');
                        syslog(LOG_INFO, "cam_bridge: cmd '%s' -> UART2", cmd);
                        cam_ctrl_udp.beginPacket(cam_ctrl_udp.remoteIP(), cam_ctrl_udp.remotePort());
                        cam_ctrl_udp.printf("OK %s (fwd=%u crc_bad=%u)\n", cmd,
                                            (unsigned)pkts_fwd, (unsigned)crc_bad);
                        cam_ctrl_udp.endPacket();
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
#endif
