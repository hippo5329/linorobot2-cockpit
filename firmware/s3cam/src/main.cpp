// s3cam: ESP32-S3-CAM companion firmware for linorobot2-cockpit.
//
// Captures JPEG frames (QVGA default) and streams CRC16-framed chunks over UART1
// (RX=GPIO1, TX=GPIO2, 1.5 Mbaud 8N1) to the robot's base controller, which forwards
// them over its single Wi-Fi radio.
//
// Wi-Fi + ArduinoOTA (:3232) + HTTP (:80 /status /capture /control, :81 /stream):
//   - wifi_mode=always    : Wi-Fi stays on (bench testing / standalone).
//   - wifi_mode=on_demand : Wi-Fi stays OFF during normal UART operation.
//       * Wakes Wi-Fi + OTA for N seconds on UART command `OTA <sec>\n`.
//       * Failsafe: if no UART command/PING is heard within 30 s of boot,
//         Wi-Fi + OTA automatically turns on so the board is never stranded.
//       * When a UART `PING\n` arrives and OTA wasn't explicitly requested,
//         Wi-Fi turns back OFF automatically.
//
// Commands (UART1 from base controller, USB Serial 115200, or HTTP /control):
//   SET ssid=<val> | psk=<val> | ota_pw=<val> | name=<val> | wifi_mode=always|on_demand
//   SET fps=<1-30> | quality=<10-40> | frame=<qqvga|qvga|vga> | vflip=<0|1> | hmirror=<0|1> | xclk=<5-24>
//   STATUS | REBOOT | OTA <sec>

#include <Arduino.h>
#include <ArduinoOTA.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_camera.h>
#include <esp_http_server.h>
#include <esp_wifi.h>

namespace {

// UART1 link to base controller (matches hexacam / GOOUUU S3-CAM free pins)
constexpr int kUartRx = 1;
constexpr int kUartTx = 2;
constexpr uint32_t kUartBaud = 2000000;
constexpr size_t kChunkMax = 1024;
constexpr size_t kHdrLen = 14;
constexpr size_t kMaxFrame = kHdrLen + kChunkMax + 2;
constexpr uint32_t kNoHostFailsafeMs = 30000;

// Binary packet header (14 bytes) + payload + 2-byte CRC16-CCITT
// [0..1]   0xAA 0x55
// [2]      type (0x01=JPEG, 0x02=status, 0x04=uROS TX, 0x05=uROS RX, 0x06=LD19 TX, 0x07=ctrl/event)
// [3..4]   frame_id (uint16 LE)
// [5]      chunk_idx (uint8)
// [6]      chunk_cnt (uint8)
// [7..10]  timestamp_ms (uint32 LE)
// [11..12] payload_len (uint16 LE)
// [13]     flags (bit0=wifi_on, bit1=cam_ok, bit2=ota_requested, bit3=backup_active)
constexpr uint8_t kSync0 = 0xAA;
constexpr uint8_t kSync1 = 0x55;
constexpr uint8_t kTypeJpeg = 0x01;
constexpr uint8_t kTypeStatus = 0x02;
constexpr uint8_t kTypeUrosTx = 0x04;
constexpr uint8_t kTypeUrosRx = 0x05;
constexpr uint8_t kTypeLidarTx = 0x06;
constexpr uint8_t kTypeCtrl = 0x07;

struct FrameDef {
    const char* name;
    framesize_t size;
};
const FrameDef kFrames[] = {
    {"qqvga", FRAMESIZE_QQVGA},
    {"qvga", FRAMESIZE_QVGA},
    {"vga", FRAMESIZE_VGA},
};

const char* frame_name(framesize_t f) {
    for (const auto& k : kFrames) {
        if (k.size == f) return k.name;
    }
    return "qvga";
}

uint16_t crc16_ccitt(const uint8_t* data, size_t len, uint16_t crc = 0xFFFF) {
    for (size_t i = 0; i < len; ++i) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021) : static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

// Persistent settings (NVS namespace "s3cam")
Preferences prefs;
String ssid, psk, ota_pw, dev_name = "mc200-cam";
String wifi_mode = "always";  // "always" (OTA always reachable) or "on_demand"
framesize_t frame_sz = FRAMESIZE_QVGA;
int quality = 12;
int fps = 5;
int xclk_mhz = 12;
bool vflip = false, hmirror = false;
float tx_dbm = 15.0f;

// Runtime state
bool cam_ok = false;
bool wifi_on = false;
bool net_started = false;
bool ota_in_progress = false;
bool ota_requested = false;
uint32_t ota_until_ms = 0;
uint32_t last_host_rx_ms = 0;
bool host_seen = false;
uint32_t restart_at_ms = 0;

httpd_handle_t ctl_httpd = nullptr;
httpd_handle_t str_httpd = nullptr;

uint16_t frame_seq = 0;
uint32_t uart_frames_sent = 0;
uint32_t uart_bytes_sent = 0;
uint32_t uart_cmds_rx = 0;
uint32_t http_frames_sent = 0;
uint32_t capture_fails = 0;
uint32_t last_frame_ms = 0;
uint32_t last_status_ms = 0;
uint32_t last_wifi_retry_ms = 0;

// Redundant backup Wi-Fi relay state (when Yahboom Wi-Fi stalls, S3-CAM takes over UDP :8888/:8889/:8890/:8891)
bool backup_active = false;
bool backup_udp_open = false;
IPAddress backup_host_ip(10, 7, 0, 31);
uint16_t backup_agent_port = 8888;
uint16_t backup_lidar_port = 8889;
uint16_t backup_cam_port = 8890;
uint16_t backup_ctrl_port = 8891;
uint32_t backup_down_since_ms = 0;
uint32_t b_uros_tx = 0;
uint32_t b_uros_rx = 0;
uint32_t b_ld_tx = 0;
uint32_t b_cam_tx = 0;
WiFiUDP backup_uros_udp;
WiFiUDP backup_tx_udp;
WiFiUDP backup_ctrl_udp;

void load_settings() {
    prefs.begin("s3cam", true);
    ssid = prefs.getString("ssid", "");
    psk = prefs.getString("psk", "");
    ota_pw = prefs.getString("ota_pw", "");
    dev_name = prefs.getString("name", "mc200-cam");
    wifi_mode = prefs.getString("wifi_mode", "always");
    if (wifi_mode != "always" && wifi_mode != "on_demand") wifi_mode = "always";
    const String f = prefs.getString("frame", "qvga");
    frame_sz = FRAMESIZE_QVGA;
    for (const auto& k : kFrames) {
        if (f == k.name) frame_sz = k.size;
    }
    quality = constrain(prefs.getString("quality", "12").toInt(), 10, 40);
    fps = constrain(prefs.getString("fps", "5").toInt(), 1, 30);
    xclk_mhz = constrain(prefs.getString("xclk", "12").toInt(), 5, 24);
    vflip = prefs.getString("vflip", "0") == "1";
    hmirror = prefs.getString("hmirror", "0") == "1";
    tx_dbm = constrain(prefs.getString("tx_dbm", "15").toFloat(), 2.0f, 20.0f);
    prefs.end();
}

void save_kv(const char* key, const String& val) {
    prefs.begin("s3cam", false);
    prefs.putString(key, val);
    prefs.end();
}

// GOOUUU ESP32-S3-CAM / ESP32-S3-EYE / Freenove pin map (OV3660/OV2640)
const char* sensor_name = "none";
bool camera_begin() {
    camera_config_t c = {};
    c.pin_pwdn = -1;
    c.pin_reset = -1;
    c.pin_xclk = 15;
    c.pin_sccb_sda = 4;
    c.pin_sccb_scl = 5;
    c.pin_d7 = 16;
    c.pin_d6 = 17;
    c.pin_d5 = 18;
    c.pin_d4 = 12;
    c.pin_d3 = 10;
    c.pin_d2 = 8;
    c.pin_d1 = 9;
    c.pin_d0 = 11;
    c.pin_vsync = 6;
    c.pin_href = 7;
    c.pin_pclk = 13;
    c.xclk_freq_hz = xclk_mhz * 1000000;
    c.ledc_timer = LEDC_TIMER_0;
    c.ledc_channel = LEDC_CHANNEL_0;
    c.pixel_format = PIXFORMAT_JPEG;
    c.frame_size = frame_sz;
    c.jpeg_quality = quality;
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
    if (esp_camera_init(&c) != ESP_OK) return false;
    sensor_t* s = esp_camera_sensor_get();
    sensor_name = s->id.PID == OV3660_PID ? "OV3660" : s->id.PID == OV2640_PID ? "OV2640"
                : s->id.PID == OV5640_PID ? "OV5640" : "other";
    s->set_vflip(s, vflip);
    s->set_hmirror(s, hmirror);
    return true;
}

void uart_send_packet(uint8_t type, uint16_t fid, uint8_t cidx, uint8_t ccnt, uint32_t ts_ms, const uint8_t* payload,
                      uint16_t plen) {
    uint8_t hdr[14];
    hdr[0] = kSync0;
    hdr[1] = kSync1;
    hdr[2] = type;
    hdr[3] = static_cast<uint8_t>(fid & 0xFF);
    hdr[4] = static_cast<uint8_t>(fid >> 8);
    hdr[5] = cidx;
    hdr[6] = ccnt;
    hdr[7] = static_cast<uint8_t>(ts_ms & 0xFF);
    hdr[8] = static_cast<uint8_t>((ts_ms >> 8) & 0xFF);
    hdr[9] = static_cast<uint8_t>((ts_ms >> 16) & 0xFF);
    hdr[10] = static_cast<uint8_t>((ts_ms >> 24) & 0xFF);
    hdr[11] = static_cast<uint8_t>(plen & 0xFF);
    hdr[12] = static_cast<uint8_t>(plen >> 8);
    hdr[13] = (wifi_on ? 0x01 : 0x00) | (cam_ok ? 0x02 : 0x00) | (ota_requested ? 0x04 : 0x00) |
              (backup_active ? 0x08 : 0x00);

    uint16_t crc = crc16_ccitt(hdr + 2, 12);
    if (plen > 0) crc = crc16_ccitt(payload, plen, crc);
    uint8_t tail[2] = {static_cast<uint8_t>(crc & 0xFF), static_cast<uint8_t>(crc >> 8)};

    if (backup_active && backup_udp_open && WiFi.status() == WL_CONNECTED &&
        (type == kTypeJpeg || type == kTypeStatus)) {
        if (backup_tx_udp.beginPacket(backup_host_ip, backup_cam_port)) {
            backup_tx_udp.write(hdr, sizeof hdr);
            if (plen > 0) backup_tx_udp.write(payload, plen);
            backup_tx_udp.write(tail, 2);
            if (backup_tx_udp.endPacket()) ++b_cam_tx;
        }
        return;
    }

    Serial1.write(hdr, sizeof hdr);
    if (plen > 0) Serial1.write(payload, plen);
    Serial1.write(tail, 2);
    uart_bytes_sent += sizeof hdr + plen + 2;
}

void format_status_json(char* buf, size_t sz) {
    const uint32_t now = millis();
    snprintf(buf, sz,
             "{\"name\":\"%s\",\"sensor\":\"%s\",\"cam_ok\":%d,\"frame\":\"%s\",\"quality\":%d,\"fps\":%d,"
             "\"vflip\":%d,\"hmirror\":%d,\"xclk\":%d,\"wifi_mode\":\"%s\",\"wifi_on\":%d,\"ip\":\"%s\","
             "\"rssi\":%d,\"ota_req\":%d,\"host_seen\":%d,\"uart_frames\":%u,\"uart_bytes\":%u,"
             "\"uart_cmds\":%u,\"http_frames\":%u,\"fails\":%u,\"uptime_s\":%u,\"heap\":%u,\"psram\":%u,"
             "\"backup\":%d,\"b_uros_tx\":%u,\"b_uros_rx\":%u,\"b_ld_tx\":%u,\"b_cam_tx\":%u}",
             dev_name.c_str(), sensor_name, cam_ok ? 1 : 0, frame_name(frame_sz), quality, fps, vflip ? 1 : 0,
             hmirror ? 1 : 0, xclk_mhz, wifi_mode.c_str(), wifi_on ? 1 : 0,
             (wifi_on && WiFi.status() == WL_CONNECTED) ? WiFi.localIP().toString().c_str() : "",
             (wifi_on && WiFi.status() == WL_CONNECTED) ? static_cast<int>(WiFi.RSSI()) : 0, ota_requested ? 1 : 0,
             host_seen ? 1 : 0, static_cast<unsigned>(uart_frames_sent), static_cast<unsigned>(uart_bytes_sent),
             static_cast<unsigned>(uart_cmds_rx), static_cast<unsigned>(http_frames_sent),
             static_cast<unsigned>(capture_fails), static_cast<unsigned>(now / 1000),
             static_cast<unsigned>(ESP.getFreeHeap()), static_cast<unsigned>(ESP.getFreePsram()),
             backup_active ? 1 : 0, static_cast<unsigned>(b_uros_tx), static_cast<unsigned>(b_uros_rx),
             static_cast<unsigned>(b_ld_tx), static_cast<unsigned>(b_cam_tx));
}

void send_uart_status() {
    char j[768];
    format_status_json(j, sizeof j);
    uart_send_packet(kTypeStatus, frame_seq, 0, 1, millis(), reinterpret_cast<const uint8_t*>(j), strlen(j));
}

// ---------------------------------------------------------------- HTTP + Wi-Fi
esp_err_t status_handler(httpd_req_t* req) {
    char j[768];
    format_status_json(j, sizeof j);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, j, HTTPD_RESP_USE_STRLEN);
}

esp_err_t capture_handler(httpd_req_t* req) {
    camera_fb_t* fb = cam_ok ? esp_camera_fb_get() : nullptr;
    if (!fb) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no frame");
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t r = httpd_resp_send(req, reinterpret_cast<const char*>(fb->buf), fb->len);
    esp_camera_fb_return(fb);
    if (r == ESP_OK) ++http_frames_sent;
    return r;
}

esp_err_t stream_handler(httpd_req_t* req) {
    if (!cam_ok) return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "no camera");
    static const char kType[] = "multipart/x-mixed-replace;boundary=s3camframe";
    httpd_resp_set_type(req, kType);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    char head[128];
    uint32_t next = millis();
    esp_err_t r = ESP_OK;
    while (r == ESP_OK && !ota_in_progress) {
        const uint32_t period = 1000 / fps;
        const int32_t wait = static_cast<int32_t>(next - millis());
        if (wait > 0) delay(wait);
        next += period;
        if (static_cast<int32_t>(millis() - next) > static_cast<int32_t>(period)) next = millis();
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) {
            ++capture_fails;
            delay(20);
            continue;
        }
        const int n = snprintf(head, sizeof head,
                               "\r\n--s3camframe\r\nContent-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n",
                               static_cast<unsigned>(fb->len));
        r = httpd_resp_send_chunk(req, head, n);
        if (r == ESP_OK) r = httpd_resp_send_chunk(req, reinterpret_cast<const char*>(fb->buf), fb->len);
        esp_camera_fb_return(fb);
        if (r == ESP_OK) ++http_frames_sent;
    }
    return r;
}

esp_err_t control_handler(httpd_req_t* req) {
    char q[192] = {}, val[48] = {};
    bool reboot = false;
    if (httpd_req_get_url_query_str(req, q, sizeof q) == ESP_OK) {
        if (httpd_query_key_value(q, "wifi_mode", val, sizeof val) == ESP_OK) {
            if (!strcmp(val, "always") || !strcmp(val, "on_demand")) {
                wifi_mode = val;
                save_kv("wifi_mode", wifi_mode);
            }
        }
        if (httpd_query_key_value(q, "fps", val, sizeof val) == ESP_OK) {
            int n = atoi(val);
            if (n >= 1 && n <= 30) {
                fps = n;
                save_kv("fps", String(fps));
            }
        }
        if (httpd_query_key_value(q, "quality", val, sizeof val) == ESP_OK) {
            int n = atoi(val);
            if (n >= 10 && n <= 40) {
                quality = n;
                save_kv("quality", String(quality));
                if (cam_ok) esp_camera_sensor_get()->set_quality(esp_camera_sensor_get(), quality);
            }
        }
        if (httpd_query_key_value(q, "vflip", val, sizeof val) == ESP_OK && (!strcmp(val, "0") || !strcmp(val, "1"))) {
            vflip = val[0] == '1';
            save_kv("vflip", val);
            if (cam_ok) esp_camera_sensor_get()->set_vflip(esp_camera_sensor_get(), vflip);
        }
        if (httpd_query_key_value(q, "hmirror", val, sizeof val) == ESP_OK && (!strcmp(val, "0") || !strcmp(val, "1"))) {
            hmirror = val[0] == '1';
            save_kv("hmirror", val);
            if (cam_ok) esp_camera_sensor_get()->set_hmirror(esp_camera_sensor_get(), hmirror);
        }
        if (httpd_query_key_value(q, "frame", val, sizeof val) == ESP_OK) {
            for (const auto& k : kFrames) {
                if (!strcmp(val, k.name)) {
                    save_kv("frame", val);
                    reboot = true;
                }
            }
        }
        if (httpd_query_key_value(q, "reboot", val, sizeof val) == ESP_OK && !strcmp(val, "1")) {
            reboot = true;
        }
    }
    esp_err_t r = status_handler(req);
    if (reboot) restart_at_ms = millis() + 400;
    return r;
}

esp_err_t scan_handler(httpd_req_t* req) {
    const int n = WiFi.scanNetworks(false, true);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    if (n < 0) {
        return httpd_resp_send(req, "{\"error\":\"scan_failed\",\"aps\":[]}", HTTPD_RESP_USE_STRLEN);
    }
    String out;
    out.reserve(2048);
    out += "{\"count\":";
    out += String(n);
    out += ",\"aps\":[";
    for (int i = 0; i < n; ++i) {
        if (i > 0) out += ',';
        String ss = WiFi.SSID(i);
        ss.replace("\\", "\\\\");
        ss.replace("\"", "\\\"");
        char row[160];
        snprintf(row, sizeof row, "{\"ssid\":\"%s\",\"bssid\":\"%s\",\"ch\":%d,\"rssi\":%d}",
                 ss.c_str(), WiFi.BSSIDstr(i).c_str(), static_cast<int>(WiFi.channel(i)),
                 static_cast<int>(WiFi.RSSI(i)));
        out += row;
    }
    out += "]}";
    WiFi.scanDelete();
    return httpd_resp_send(req, out.c_str(), out.length());
}

void http_begin() {
    if (!ctl_httpd) {
        httpd_config_t c = HTTPD_DEFAULT_CONFIG();
        c.server_port = 80;
        c.ctrl_port = 32768;
        c.stack_size = 8192;
        if (httpd_start(&ctl_httpd, &c) == ESP_OK) {
            httpd_uri_t st = {"/status", HTTP_GET, status_handler, nullptr};
            httpd_uri_t cap = {"/capture", HTTP_GET, capture_handler, nullptr};
            httpd_uri_t ctl = {"/control", HTTP_GET, control_handler, nullptr};
            httpd_uri_t sc = {"/scan", HTTP_GET, scan_handler, nullptr};
            httpd_register_uri_handler(ctl_httpd, &st);
            httpd_register_uri_handler(ctl_httpd, &cap);
            httpd_register_uri_handler(ctl_httpd, &ctl);
            httpd_register_uri_handler(ctl_httpd, &sc);
        }
    }
    if (!str_httpd) {
        httpd_config_t sc = HTTPD_DEFAULT_CONFIG();
        sc.server_port = 81;
        sc.ctrl_port = 32769;
        sc.max_open_sockets = 2;
        if (httpd_start(&str_httpd, &sc) == ESP_OK) {
            httpd_uri_t s = {"/stream", HTTP_GET, stream_handler, nullptr};
            httpd_register_uri_handler(str_httpd, &s);
        }
    }
}

void http_stop() {
    if (str_httpd) {
        httpd_stop(str_httpd);
        str_httpd = nullptr;
    }
    if (ctl_httpd) {
        httpd_stop(ctl_httpd);
        ctl_httpd = nullptr;
    }
}

void wifi_start() {
    if (wifi_on || ssid.isEmpty()) return;
    wifi_on = true;
    net_started = false;
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(dev_name.c_str());
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(ssid.c_str(), psk.c_str());
    esp_wifi_set_max_tx_power(static_cast<int8_t>(tx_dbm * 4));
    Serial.printf("[s3cam] wifi ON (ssid=%s)\n", ssid.c_str());
}

void backup_stop_udp() {
    if (backup_udp_open) {
        backup_uros_udp.stop();
        backup_ctrl_udp.stop();
        backup_udp_open = false;
    }
}

void wifi_stop() {
    if (!wifi_on) return;
    backup_stop_udp();
    http_stop();
    if (net_started) {
        ArduinoOTA.end();
        net_started = false;
    }
    WiFi.disconnect(true, false);
    WiFi.mode(WIFI_OFF);
    wifi_on = false;
    ota_requested = false;
    Serial.println("[s3cam] wifi OFF (single-radio UART mode)");
}

void handle_command(const String& line, Stream& reply) {
    String s = line;
    s.trim();
    if (s.isEmpty()) return;
    if (s == "PING" || s.startsWith("PING ")) {
        host_seen = true;
        last_host_rx_ms = millis();
        // If Wi-Fi came on only via failsafe and we are in on_demand mode, turn it back off.
        if (wifi_mode == "on_demand" && wifi_on && !ota_requested && !ota_in_progress && !backup_active) {
            wifi_stop();
        }
        return;
    }
    if (s.startsWith("BACKUP ON")) {
        char ip_s[32] = {};
        unsigned ap = 8888, lp = 8889, cp = 8890, kp = 8891;
        if (sscanf(s.c_str() + 9, "%31s %u %u %u %u", ip_s, &ap, &lp, &cp, &kp) >= 1) {
            IPAddress parsed;
            if (parsed.fromString(ip_s)) backup_host_ip = parsed;
            backup_agent_port = static_cast<uint16_t>(ap);
            backup_lidar_port = static_cast<uint16_t>(lp);
            backup_cam_port = static_cast<uint16_t>(cp);
            backup_ctrl_port = static_cast<uint16_t>(kp);
        }
        backup_active = true;
        backup_down_since_ms = millis();
        if (!wifi_on) wifi_start();
        Serial.printf("[s3cam] BACKUP ON -> %s:%u/%u/%u/%u\n", backup_host_ip.toString().c_str(),
                      (unsigned)backup_agent_port, (unsigned)backup_lidar_port, (unsigned)backup_cam_port,
                      (unsigned)backup_ctrl_port);
        return;
    }
    if (s == "BACKUP OFF") {
        backup_active = false;
        backup_down_since_ms = 0;
        backup_stop_udp();
        if (wifi_mode == "on_demand" && wifi_on && !ota_requested && !ota_in_progress) {
            wifi_stop();
        }
        Serial.println("[s3cam] BACKUP OFF");
        return;
    }
    if (s == "STATUS") {
        char j[768];
        format_status_json(j, sizeof j);
        reply.println(j);
        return;
    }
    if (s == "REBOOT") {
        reply.println("OK rebooting");
        restart_at_ms = millis() + 200;
        return;
    }
    if (s.startsWith("OTA ")) {
        int sec = s.substring(4).toInt();
        if (sec <= 0) {
            ota_requested = false;
            ota_until_ms = 0;
            if (wifi_mode == "on_demand") wifi_stop();
            reply.println("OK ota_off");
        } else {
            ota_requested = true;
            ota_until_ms = millis() + static_cast<uint32_t>(min(sec, 1800)) * 1000UL;
            wifi_start();
            reply.printf("OK ota_on %ds\n", min(sec, 1800));
        }
        send_uart_status();
        return;
    }
    if (s.startsWith("SET ")) {
        String kv = s.substring(4);
        int eq = kv.indexOf('=');
        if (eq > 0) {
            String k = kv.substring(0, eq);
            String v = kv.substring(eq + 1);
            k.trim();
            v.trim();
            if (k == "ssid" || k == "psk" || k == "ota_pw" || k == "name" || k == "wifi_mode" || k == "fps" ||
                k == "quality" || k == "frame" || k == "vflip" || k == "hmirror" || k == "xclk" || k == "tx_dbm") {
                save_kv(k.c_str(), v);
                load_settings();
                reply.printf("OK set %s\n", k.c_str());
                return;
            }
        }
        reply.println("ERR bad SET");
        return;
    }
    if (s.startsWith("CFG ")) {
        // Space-separated key=val pairs from base controller
        int pos = 4;
        while (pos < static_cast<int>(s.length())) {
            int sp = s.indexOf(' ', pos);
            if (sp < 0) sp = s.length();
            String tok = s.substring(pos, sp);
            int eq = tok.indexOf('=');
            if (eq > 0) {
                String k = tok.substring(0, eq);
                String v = tok.substring(eq + 1);
                if (k == "fps") {
                    int n = constrain(v.toInt(), 1, 30);
                    fps = n;
                    save_kv("fps", String(fps));
                } else if (k == "quality") {
                    int n = constrain(v.toInt(), 10, 40);
                    quality = n;
                    save_kv("quality", String(quality));
                    if (cam_ok) esp_camera_sensor_get()->set_quality(esp_camera_sensor_get(), quality);
                } else if (k == "vflip") {
                    vflip = (v == "1");
                    save_kv("vflip", vflip ? "1" : "0");
                    if (cam_ok) esp_camera_sensor_get()->set_vflip(esp_camera_sensor_get(), vflip);
                } else if (k == "hmirror") {
                    hmirror = (v == "1");
                    save_kv("hmirror", hmirror ? "1" : "0");
                    if (cam_ok) esp_camera_sensor_get()->set_hmirror(esp_camera_sensor_get(), hmirror);
                } else if (k == "wifi_mode" && (v == "always" || v == "on_demand")) {
                    wifi_mode = v;
                    save_kv("wifi_mode", wifi_mode);
                }
            }
            pos = sp + 1;
        }
        send_uart_status();
        return;
    }
}

void poll_serial_lines(Stream& st, String& buf, bool is_uart_host) {
    while (st.available()) {
        char c = static_cast<char>(st.read());
        if (c == '\r') continue;
        if (c == '\n') {
            if (!buf.isEmpty()) {
                if (is_uart_host) {
                    ++uart_cmds_rx;
                    host_seen = true;
                    last_host_rx_ms = millis();
                }
                handle_command(buf, st);
                buf = "";
            }
        } else if (buf.length() < 160) {
            buf += c;
        }
    }
}

void send_jpeg_over_uart() {
    if (!cam_ok || ota_in_progress) return;
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
        ++capture_fails;
        return;
    }
    const uint32_t ts = millis();
    const uint16_t fid = ++frame_seq;
    const size_t total = fb->len;
    const uint8_t ccnt = static_cast<uint8_t>((total + kChunkMax - 1) / kChunkMax);
    if (ccnt > 0 && ccnt <= 64) {
        for (uint8_t idx = 0; idx < ccnt; ++idx) {
            const size_t off = static_cast<size_t>(idx) * kChunkMax;
            const uint16_t clen = static_cast<uint16_t>(min(kChunkMax, total - off));
            uart_send_packet(kTypeJpeg, fid, idx, ccnt, ts, fb->buf + off, clen);
        }
        ++uart_frames_sent;
    }
    esp_camera_fb_return(fb);
}

String usb_buf, uart_buf;

// Mixed ASCII + binary UART1 RX parser (from Yahboom)
enum RxMode : uint8_t { RX_ASCII, RX_SYNC1, RX_HDR, RX_BODY };
RxMode rx_mode = RX_ASCII;
uint8_t rx_frame[kMaxFrame];
size_t rx_pos = 0;
size_t rx_need = 0;

void handle_uart1_binary(uint8_t type, const uint8_t* payload, size_t plen) {
    host_seen = true;
    last_host_rx_ms = millis();
    if (!backup_active || !backup_udp_open || WiFi.status() != WL_CONNECTED || plen == 0) return;
    if (type == kTypeUrosTx) {
        if (backup_uros_udp.beginPacket(backup_host_ip, backup_agent_port)) {
            backup_uros_udp.write(payload, plen);
            if (backup_uros_udp.endPacket()) ++b_uros_tx;
        }
    } else if (type == kTypeLidarTx) {
        if (backup_tx_udp.beginPacket(backup_host_ip, backup_lidar_port)) {
            backup_tx_udp.write(payload, plen);
            if (backup_tx_udp.endPacket()) ++b_ld_tx;
        }
    }
}

void poll_uart1_mixed() {
    uint8_t tmp[512];
    for (int iter = 0; iter < 8; ++iter) {
        const int avail = Serial1.available();
        if (avail <= 0) break;
        const int n = Serial1.readBytes(tmp, avail < static_cast<int>(sizeof tmp) ? avail : static_cast<int>(sizeof tmp));
        if (n <= 0) break;
        for (int i = 0; i < n; ++i) {
            const uint8_t b = tmp[i];
            switch (rx_mode) {
                case RX_ASCII:
                    if (b == kSync0) {
                        rx_frame[0] = b;
                        rx_mode = RX_SYNC1;
                    } else if (b == '\r') {
                        // ignore
                    } else if (b == '\n') {
                        if (!uart_buf.isEmpty()) {
                            ++uart_cmds_rx;
                            host_seen = true;
                            last_host_rx_ms = millis();
                            handle_command(uart_buf, Serial1);
                            uart_buf = "";
                        }
                    } else if (b >= 0x20 && b < 0x7F && uart_buf.length() < 160) {
                        uart_buf += static_cast<char>(b);
                    }
                    break;
                case RX_SYNC1:
                    if (b == kSync1) {
                        rx_frame[1] = b;
                        rx_pos = 2;
                        rx_mode = RX_HDR;
                    } else if (b == kSync0) {
                        // stay in RX_SYNC1
                    } else {
                        rx_mode = RX_ASCII;
                    }
                    break;
                case RX_HDR:
                    rx_frame[rx_pos++] = b;
                    if (rx_pos == kHdrLen) {
                        const uint16_t plen = static_cast<uint16_t>(rx_frame[11]) |
                                              (static_cast<uint16_t>(rx_frame[12]) << 8);
                        if (plen > kChunkMax) {
                            rx_mode = RX_ASCII;
                        } else {
                            rx_need = kHdrLen + plen + 2;
                            rx_mode = RX_BODY;
                        }
                    }
                    break;
                case RX_BODY:
                    rx_frame[rx_pos++] = b;
                    if (rx_pos >= rx_need) {
                        const size_t plen = rx_need - kHdrLen - 2;
                        const uint16_t got_crc = static_cast<uint16_t>(rx_frame[kHdrLen + plen]) |
                                                 (static_cast<uint16_t>(rx_frame[kHdrLen + plen + 1]) << 8);
                        const uint16_t calc_crc = crc16_ccitt(rx_frame + 2, (kHdrLen - 2) + plen);
                        if (got_crc == calc_crc) {
                            handle_uart1_binary(rx_frame[2], rx_frame + kHdrLen, plen);
                        }
                        rx_mode = RX_ASCII;
                    }
                    break;
            }
        }
    }
}

void poll_backup_udp(uint32_t now) {
    if (!backup_active) return;
    const bool up = (WiFi.status() == WL_CONNECTED);
    if (!up) {
        if (!backup_down_since_ms) backup_down_since_ms = now;
        if (now - backup_down_since_ms >= 15000) {
            // S3-CAM backup Wi-Fi failed to connect for 15 s -> notify Yahboom to fail back
            static const char kDown[] = "BACKUP_DOWN";
            uart_send_packet(kTypeCtrl, ++frame_seq, 0, 1, now, reinterpret_cast<const uint8_t*>(kDown),
                             sizeof(kDown) - 1);
            backup_active = false;
            backup_down_since_ms = 0;
            backup_stop_udp();
            if (wifi_mode == "on_demand" && !ota_requested && !ota_in_progress) wifi_stop();
        }
        return;
    }
    backup_down_since_ms = 0;
    if (!backup_udp_open) {
        backup_uros_udp.begin(backup_agent_port);
        backup_ctrl_udp.begin(backup_ctrl_port);
        backup_udp_open = true;
    }
    // Pump incoming micro-ROS agent replies (:8888) -> Yahboom over UART1
    uint8_t ubuf[kChunkMax];
    for (int i = 0; i < 8; ++i) {
        const int pkt = backup_uros_udp.parsePacket();
        if (pkt <= 0) break;
        const int r = backup_uros_udp.read(ubuf, min(pkt, static_cast<int>(sizeof ubuf)));
        if (r > 0) {
            uart_send_packet(kTypeUrosRx, ++frame_seq, 0, 1, now, ubuf, static_cast<uint16_t>(r));
            ++b_uros_rx;
        }
    }
    // Pump control UDP (:8891) while S3-CAM is active radio
    const int cpkt = backup_ctrl_udp.parsePacket();
    if (cpkt > 0) {
        char cmd[128];
        int r = backup_ctrl_udp.read(cmd, min(cpkt, static_cast<int>(sizeof cmd) - 1));
        if (r > 0) {
            cmd[r] = '\0';
            while (r > 0 && (cmd[r - 1] == '\r' || cmd[r - 1] == '\n' || cmd[r - 1] == ' ')) cmd[--r] = '\0';
            if (r > 0) {
                if (strncasecmp(cmd, "LIDAR ", 6) == 0 || strcasecmp(cmd, "FAILBACK") == 0) {
                    uart_send_packet(kTypeCtrl, ++frame_seq, 0, 1, now, reinterpret_cast<const uint8_t*>(cmd),
                                     static_cast<uint16_t>(r));
                } else {
                    handle_command(String(cmd), Serial);
                }
                backup_ctrl_udp.beginPacket(backup_ctrl_udp.remoteIP(), backup_ctrl_udp.remotePort());
                backup_ctrl_udp.printf("OK %s (backup=1 uros_tx=%u uros_rx=%u ld_tx=%u)\n", cmd,
                                       (unsigned)b_uros_tx, (unsigned)b_uros_rx, (unsigned)b_ld_tx);
                backup_ctrl_udp.endPacket();
            }
        }
    }
}

}  // namespace

void setup() {
    Serial.begin(115200);
    delay(150);
    load_settings();

    Serial1.setRxBufferSize(16384);
    Serial1.setTxBufferSize(32768);
    Serial1.begin(kUartBaud, SERIAL_8N1, kUartRx, kUartTx);

    cam_ok = camera_begin();
    Serial.printf("[s3cam] boot name=%s sensor=%s cam_ok=%d frame=%s q=%d fps=%d wifi_mode=%s\n",
                  dev_name.c_str(), sensor_name, cam_ok ? 1 : 0, frame_name(frame_sz), quality, fps,
                  wifi_mode.c_str());

    if (wifi_mode == "always" && !ssid.isEmpty()) {
        wifi_start();
    } else {
        WiFi.mode(WIFI_OFF);
    }
}

void loop() {
    const uint32_t now = millis();
    if (restart_at_ms && static_cast<int32_t>(now - restart_at_ms) >= 0) {
        ESP.restart();
    }

    poll_serial_lines(Serial, usb_buf, false);
    poll_uart1_mixed();
    poll_backup_udp(now);

    // Failsafe in on_demand mode: if no host UART activity for 30 s (at boot OR after
    // host_seen if the host later stalls), bring up Wi-Fi + OTA so S3-CAM is never stranded.
    const bool host_silent = (!host_seen && now >= kNoHostFailsafeMs) ||
                             (host_seen && (now - last_host_rx_ms >= kNoHostFailsafeMs));
    if (wifi_mode == "on_demand" && !wifi_on && host_silent && !ssid.isEmpty()) {
        Serial.println("[s3cam] UART host silent 30s -> enabling failsafe Wi-Fi + OTA");
        wifi_start();
    }

    // Turn off on-demand OTA Wi-Fi when its timer expires
    if (wifi_mode == "on_demand" && wifi_on && ota_requested && !ota_in_progress && !backup_active && ota_until_ms &&
        static_cast<int32_t>(now - ota_until_ms) >= 0) {
        wifi_stop();
    }

    if (wifi_on) {
        const bool up = (WiFi.status() == WL_CONNECTED);
        if (!up && !ota_in_progress && now - last_wifi_retry_ms >= 15000) {
            last_wifi_retry_ms = now;
            net_started = false;
            WiFi.begin(ssid.c_str(), psk.c_str());
        }
        if (up && !net_started) {
            net_started = true;
            esp_wifi_set_ps(WIFI_PS_NONE);
            esp_wifi_set_max_tx_power(static_cast<int8_t>(tx_dbm * 4));
            http_begin();
            if (!ota_pw.isEmpty()) {
                ArduinoOTA.setPort(3232);
                ArduinoOTA.setPassword(ota_pw.c_str());
                ArduinoOTA.setMdnsEnabled(false);
                ArduinoOTA.setHostname(dev_name.c_str());
                ArduinoOTA.onStart([]() {
                    ota_in_progress = true;
                    Serial.println("[s3cam] OTA start");
                });
                ArduinoOTA.onEnd([]() { Serial.println("[s3cam] OTA done, rebooting"); });
                ArduinoOTA.onError([](ota_error_t e) {
                    ota_in_progress = false;
                    Serial.printf("[s3cam] OTA error %d\n", static_cast<int>(e));
                });
                ArduinoOTA.begin();
            }
            Serial.printf("[s3cam] wifi UP ip=%s rssi=%d ota=%d\n", WiFi.localIP().toString().c_str(),
                          static_cast<int>(WiFi.RSSI()), ota_pw.isEmpty() ? 0 : 1);
            send_uart_status();
        }
        if (net_started && !ota_pw.isEmpty()) {
            ArduinoOTA.handle();
        }
    }

    // Stream JPEG frames over UART1 at target fps when host is seen (or always in on_demand)
    if (!ota_in_progress && cam_ok) {
        const uint32_t period = 1000 / max(1, fps);
        if (now - last_frame_ms >= period) {
            last_frame_ms = now;
            if (host_seen || wifi_mode == "on_demand") {
                send_jpeg_over_uart();
            }
        }
    }

    if (!ota_in_progress && now - last_status_ms >= 5000) {
        last_status_ms = now;
        send_uart_status();
    }

    delay(2);
}
