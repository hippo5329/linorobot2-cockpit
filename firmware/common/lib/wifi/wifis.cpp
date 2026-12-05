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
#include <Arduino.h>
#include "config.h"
#include "syslog.h"
#include "wifis.h"
#include "mcu_env.h"
#include <string.h>

#ifndef WIFI_DEFAULT_ENABLED
#define WIFI_DEFAULT_ENABLED 0   // the env key `wifi` decides; this is a blank board's answer
#endif

#if defined(HAS_WIFI)
#include <WiFi.h>
#include <WiFiMulti.h>
#if defined(ARDUINO_ARCH_ESP32)
#include <esp_wifi.h>
#include "cam_bridge.h"
#endif
// How long setup() waits for the AP before carrying on without it, and how
// often loop() retries afterwards. The retry interval is not a politeness
// setting: each attempt on a disconnected radio blocks in scanNetworks().
#ifndef WIFI_CONNECT_TIMEOUT_MS
#define WIFI_CONNECT_TIMEOUT_MS 20000
#endif
#ifndef WIFI_RETRY_INTERVAL_MS
#define WIFI_RETRY_INTERVAL_MS 5000
#endif

#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static volatile unsigned long init = millis(); \
  if (millis() - init > MS) { X; init = millis();} \
} while (0)

// A compiled AP list is only the fallback for a board whose env was never
// written; released images carry none (the credentials are in the env).
#ifndef WIFI_AP_LIST
#define WIFI_AP_LIST {{NULL, NULL}}
#endif
const char *wifi_ap_list[][2] = WIFI_AP_LIST;
WiFiMulti wifiMulti;

// Keep the radio awake. Both cores default to a power-save mode in which the
// station sleeps between beacons, so every packet to it waits for the next
// wake-up: on a weak link that was 148 ms average round trip with 25% loss idle,
// and 481 ms (1.4 s worst) under load -- /scan and /imu/data starved and drive
// commands arrived in bursts (GenDrv on Wi-Fi, 2026-10-04). A robot streams
// both ways all the time, so latency wins over the radio's milliwatts. Called on
// every association, because a reconnect is a new link. Env `wifi_sleep 1` puts
// power save back, for a battery robot that would rather.
// The radio's power-save mode as the driver has it, not as we asked: 0 none,
// 1 min-modem, 2 max-modem on an ESP32; -1 where the core cannot say. Logged
// because a link that answers in 15 ms with a 300 ms tail reads exactly like a
// sleeping station, and the only way to know is to ask the driver.
static int wifiPowerSave(void)
{
#if defined(ARDUINO_ARCH_ESP32)
    wifi_ps_type_t ps;
    if (esp_wifi_get_ps(&ps) == ESP_OK)
        return (int)ps;
#endif
    return -1;
}

static void wifiAwake(void)
{
    if (envFlag("wifi_sleep", false))
        return;
#if defined(ARDUINO_ARCH_ESP32)
    WiFi.setSleep(false);
    esp_wifi_set_max_tx_power(60); // 15 dBm (matches s3cam; avoids PA saturation / 3.3V droop)
#elif defined(ARDUINO_ARCH_RP2040)
    WiFi.noLowPowerMode();
#endif
    Serial.printf("[wifi] power save %d (0 = off)\n", wifiPowerSave());
    syslog(LOG_INFO, "%s power save %d (0 = off)", __FUNCTION__, wifiPowerSave());
}

// Is there anything to connect TO -- from the env, or compiled in?

bool wifiWanted(void)
{
    initMcuEnv();
    // udp4 cannot work without the radio, so the transport setting overrides
    // everything else -- a robot configured for Wi-Fi transport and wifi=0
    // would otherwise sit with no link and no explanation. That includes the
    // case below: a udp4 robot with no credentials is broken either way, and
    // the connect timeout is the only thing that will say so.
    const char *mode = envGet("transport", TRANSPORT_DEFAULT);
    if (strcasecmp(mode, "udp4") == 0 || strcasecmp(mode, "udp") == 0
        || strcasecmp(mode, "wifi") == 0)
        return true;

    // Every other transport is serial, and a serial robot never touches the radio: no
    // Wi-Fi, no syslog, no OTA, whatever the env's `wifi` key or AP list says (user,
    // 2026-10-07: "enable them only for wifi transport"). This is the gate the whole
    // firmware asks, so the CYW43 / ESP radio is never touched at all: not by
    // initWifis(), not by runWifis(), not by syslog()'s WiFi.status(), not by initOta()
    // -- which also matters on the RP2 releases, built from the W envs and run unchanged
    // on non-W boards where the chip is physically absent. A radio a serial robot does
    // not need is one more thing that can stall loop(); mcu_env.py writes no
    // credentials for it either.
    return false;
}

void initWifis(void)
{
    if (!wifiWanted()) {
        // A serial robot must not block here. The connect loop below is
        // unbounded on purpose for a Wi-Fi robot, where there is nothing to do
        // until the radio associates -- but on a serial robot it would hang a
        // board that has no business touching the radio at all.
        Serial.println("[wifi] not requested this boot (env wifi=0, transport=serial)");
        return;
    }
    // The env partition wins over anything compiled in. A prebuilt image has an
    // empty WIFI_AP_LIST by design -- the credentials were never in it -- so on
    // those builds this is the only source there is.
    initMcuEnv();
    int aps = 0;
    const char *env_ssid = envGet("wifi_ssid", NULL);
    if (env_ssid && *env_ssid) {
        wifiMulti.addAP(env_ssid, envGet("wifi_psk", ""));
        Serial.printf("[wifi] using SSID '%s' from the env partition\n", env_ssid);
        aps++;
    }
    for (int i = 0; wifi_ap_list[i][0] != NULL; i++) {
        wifiMulti.addAP(wifi_ap_list[i][0], wifi_ap_list[i][1]);
        aps++;
    }

    // Nothing to connect TO is not the same as failing to connect. With no
    // SSID in the env and none compiled in, wifiMulti has an empty list and
    // the loop below can only run out its 20 s and report a failure that was
    // never possible -- on every boot, of every board.
    //
    // This matters because the radio-capable RP2 images (picow, pico2w) are
    // built with WIFI_DEFAULT_ENABLED 1: Wi-Fi is compiled in and wanted by
    // default, and entering the AP list is what turns it on. A user who has
    // not entered one should pay nothing for the capability being present.
    if (aps == 0) {
        // Only reachable for a udp4 robot: wifiWanted() already returns false
        // for a serial one with no credentials, before anything touches the
        // radio. Here the transport needs an AP and there is none, so say so
        // rather than run the timeout out against an empty list.
        Serial.println("[wifi] transport needs Wi-Fi but no AP list is set.");
        Serial.println("[wifi] Add one in the Cockpit's Secrets tab, or:");
        Serial.println("[wifi]   python3 scripts/mcu_env.py build --out env.bin");
        return;
    }
    // Bounded, and it says which way it went. This loop used to be
    // `while (run() != WL_CONNECTED) delay(500);` with no way out: an AP that
    // did not accept the board stopped setup() dead -- no I2C scan, no banner
    // after the SSID line, no micro-ROS, no syslog (which needs this radio),
    // and no reset either, so the board looked bricked while it was in fact
    // waiting forever. Measured on the GenDrv, 2026-09-19: the console ended at
    // "[wifi] using SSID 'x' from the env partition" and stayed there, 0 resets
    // in 25 s, while the same board had been on that AP half an hour before.
    // A robot that cannot reach its AP should still boot, still show its
    // sensors, and keep trying -- runWifis() does that from loop().
    const uint32_t deadline = millis() + WIFI_CONNECT_TIMEOUT_MS;
    while (wifiMulti.run() != WL_CONNECTED) {
        if ((int32_t)(millis() - deadline) >= 0) {
            Serial.printf("[wifi] NOT connected after %lu s — carrying on without it and "
                          "retrying every %lu s. A udp4 robot has no agent until this "
                          "succeeds; check the AP, the credentials in the env partition, "
                          "and the antenna.\n",
                          (unsigned long)(WIFI_CONNECT_TIMEOUT_MS / 1000),
                          (unsigned long)(WIFI_RETRY_INTERVAL_MS / 1000));
            return;
        }
        delay(500);
    }
    Serial.println("WIFI connected");
    wifiAwake();
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
    syslog(LOG_INFO, "%s ssid %s rssi %d ip %s", __FUNCTION__, WiFi.SSID(), WiFi.RSSI(),
	   WiFi.localIP().toString().c_str());
}

void wifiRejoin(const char *why)
{
    if (!wifiWanted() || WiFi.status() != WL_CONNECTED)
        return;
    // Said before the drop: syslog needs this radio, and the way OUT still works.
    syslog(LOG_WARNING, "%s %s: rejoining rssi %d", __FUNCTION__, why, WiFi.RSSI());
    Serial.printf("[wifi] rejoin: %s\n", why);
    WiFi.disconnect();   // runWifis(): not connected -> wifiMulti.run(), then wifiAwake()
}

static volatile bool wifi_force_reconnect = false;

void wifiForceReconnect(void)
{
    wifi_force_reconnect = true;
}

void runWifis(void)
{
    static uint8_t dis_bssid[6]; // check previous disconnected bssid to avoid repeated disconnection
    uint8_t *bssid;
    uint8_t bssidv[6];

    // The same guard as initWifis(), for the same reason: this runs from
    // loop(), and WiFiMulti::run() on a radio that is not connected does not
    // consult its AP list first -- it calls the blocking WiFi.scanNetworks(),
    // which takes seconds. A serial robot with wifi=0 went through that scan
    // on EVERY loop() iteration: measured on the GenDrv over the UART1
    // diagnostic, one loop() per ~7 s, one control-timer callback per loop,
    // /imu/data_raw at 0.14 Hz -- the "board connects, advertises six topics
    // and publishes nothing" stall. Not visible from the agent's side, because
    // the keepalive ping is also once per loop and that is enough to hold
    // the session. Answer cached: it is a boot-time fact and this is 50 Hz.
    static const bool wanted = wifiWanted();
    if (!wanted)
        return;
#if defined(ARDUINO_ARCH_ESP32)
    // While cam_bridge is in S3-CAM backup mode, Yahboom's Wi-Fi is intentionally
    // WIFI_OFF so only one radio transmits. Do not call wifiMulti.run() then.
    if (camBridgeBackupActive())
        return;
#endif

    // The link's health to syslog every `wifi_monitor` minutes (env; 0 = off).
    static const uint16_t monitor_min = envU16("wifi_monitor", 2);
    if (monitor_min)
    EXECUTE_EVERY_N_MS(monitor_min * 60UL * 1000UL, syslog(LOG_INFO, "%s ssid %s rssi %d ps %d", \
							__FUNCTION__, WiFi.SSID(), WiFi.RSSI(), wifiPowerSave()));
#ifdef PICO // WiFi.BSSID api is different
    // when wifi signal is too weak, disconnect current ap and scan for strongest signal
    EXECUTE_EVERY_N_MS(2000, (WiFi.RSSI() < LOW_RSSI && (bssid = WiFi.BSSID(bssidv), memcmp(dis_bssid, bssid, 6))) ? \
		       (memcpy(dis_bssid, bssid, 6), WiFi.disconnect()) : 0);
#else
    // when wifi signal is too weak, disconnect current ap and scan for strongest signal
    EXECUTE_EVERY_N_MS(2000, (WiFi.RSSI() < LOW_RSSI && (bssid = WiFi.BSSID(), memcmp(dis_bssid, bssid, 6))) ? \
		       (memcpy(dis_bssid, bssid, 6), WiFi.disconnect()) : 0);
#endif
    // run() is cheap when the radio is associated and expensive when it is not:
    // on a disconnected radio it calls the blocking WiFi.scanNetworks() first
    // (seconds), which is the stall described above. Once connected that cost
    // is gone, so only the disconnected case is rate-limited -- and now that
    // initWifis() can return without a link, the disconnected case is reachable
    // for the whole life of the robot, not just between AP dropouts.
    static bool was_connected = true;   // initWifis() already woke the first link
    static uint32_t disconnected_since_ms = 0;
    if (WiFi.status() == WL_CONNECTED) {
        if (!was_connected)
            wifiAwake();                // a reconnect is a new link
        was_connected = true;
        disconnected_since_ms = 0;
        wifi_force_reconnect = false;
        wifiMulti.run();
    } else {
        was_connected = false;
        if (!disconnected_since_ms)
            disconnected_since_ms = millis();
        if (wifi_force_reconnect) {
            wifi_force_reconnect = false;
            wifiMulti.run();
        } else {
            EXECUTE_EVERY_N_MS(WIFI_RETRY_INTERVAL_MS, wifiMulti.run());
        }
#if defined(ARDUINO_ARCH_ESP32)
        // Last-resort recovery for OTA-only robots: if primary Wi-Fi stays down
        // for 180 s continuously (not in backup mode), reboot cleanly so the
        // radio cannot stay permanently wedged.
        if (millis() - disconnected_since_ms >= 180000UL) {
            Serial.println("[wifi] disconnected 180 s -> rebooting to recover radio");
            delay(50);
            ESP.restart();
        }
#endif
    }
}
#endif // HAS_WIFI
