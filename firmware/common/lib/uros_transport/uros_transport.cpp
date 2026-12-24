#if !defined(LINO_XRCE_NATIVE)
// Native (Phase 3): lino_xrce_compat.cpp installs the transport instead;
// this file is empty in native builds (LDF still pulls it in by name).
#include <Arduino.h>
#include "config.h"
#include "uros_transport.h"
#include "mcu_env.h"
#include "diag.h"
#include "cam_bridge.h"

// rmw_uros_set_custom_transport lives in micro_ros_platformio's umbrella header
// on a board and in rmw_microros on a plain colcon build; it is the same function
// from the same rmw either way. The host target (firmware/host/) is the colcon
// case, and it must be a COLCON build for the reason the probe exists: the four
// functions below are only under test if the rmw was built
// RMW_UXRCE_TRANSPORT=custom, which is a rebuild, not a flag.
#if defined(LINO_HOST)
#include <rmw_microros/rmw_microros.h>
#else
#include <micro_ros_platformio.h>
#endif
#include <uxr/client/util/time.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>

// Which builds have a UDP socket at all. Guarding on the architecture rather than
// on a config macro keeps the RP2040/RP2350 builds free of a WiFiUDP they could
// never use, while the source stays single.
//
// Two ways to have one, and the distinction matters below: the ESP32 family has
// Wi-Fi, and the HOST has a POSIX socket on an interface that is already up. The
// host therefore needs no radio and no initWifis() -- it is the one udp4 build
// whose link cannot fail to associate.
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
#define UROS_HAVE_UDP 1
#include <WiFi.h>
#include <WiFiUdp.h>
#elif defined(LINO_HOST)
#define UROS_HAVE_UDP 1
#include "WiFiUdp.h"     // the shim's POSIX-socket WiFiUDP, same nine methods
#endif

static bool uros_use_udp = false;

#ifdef UROS_HAVE_UDP
static WiFiUDP uros_udp;
static IPAddress uros_agent_ip;
static uint16_t uros_agent_port = 8888;
#endif

// The four functions micro-ROS calls. They are the whole transport: each one
// picks a branch on uros_use_udp, which was decided once at boot.
extern "C" {

bool platformio_transport_open(struct uxrCustomTransport *transport)
{
#ifdef UROS_HAVE_UDP
    if (uros_use_udp)
        return uros_udp.begin(uros_agent_port) == 1;
#endif
    (void)transport;
    return true;   // the Stream was opened by Serial.begin() in setup()
}

bool platformio_transport_close(struct uxrCustomTransport *transport)
{
#ifdef UROS_HAVE_UDP
    if (uros_use_udp) {
        uros_udp.stop();
        return true;
    }
#endif
    (void)transport;
    return true;
}

size_t platformio_transport_write(struct uxrCustomTransport *transport,
                                  const uint8_t *buf, size_t len, uint8_t *errcode)
{
    (void)errcode;
#ifdef UROS_HAVE_UDP
    if (uros_use_udp) {
        if (camBridgeBackupActive()) return camBridgeSendUros(buf, len);
        size_t sent = 0;
        if (uros_udp.beginPacket(uros_agent_ip, uros_agent_port)) {
            sent = uros_udp.write(buf, len);
            sent = uros_udp.endPacket() ? sent : 0;
        }
        uros_udp.flush();
        return sent;
    }
#endif
    Stream *stream = (Stream *)transport->args;
    const size_t n = stream->write(buf, len);
    diagCount(DIAG_TX_BYTES, (uint32_t)n);
    return n;
}

size_t platformio_transport_read(struct uxrCustomTransport *transport,
                                 uint8_t *buf, size_t len, int timeout, uint8_t *errcode)
{
    (void)errcode;
#ifdef UROS_HAVE_UDP
    if (uros_use_udp) {
        if (camBridgeBackupActive()) {
            const int64_t start = uxr_millis();
            size_t n = 0;
            while (true) {
                pollCamBridge();
                n = camBridgeRecvUros(buf, len);
                if (n > 0 || (uxr_millis() - start) >= (int64_t)timeout) break;
                delay(1);
            }
            diagCount(DIAG_RX_CALLS);
            if (n == 0) diagCount(DIAG_RX_EMPTY); else diagCount(DIAG_RX_BYTES, (uint32_t)n);
            return n;
        }
        // Look for a datagram at least ONCE, then keep looking until the timeout. The
        // loop used to test the clock first, so a zero timeout never called parsePacket()
        // at all: every zero-timeout read came back empty with datagrams waiting, the
        // executor got one message per loop (the one its timed wait read), and the rest
        // aged in the socket -- measured on the Sim MCU at an 8 Hz loop: 8 of 20 /cmd_vel
        // a second taken, each ~0.7 s old, whatever the executor did (2026-10-06).
        const int64_t start = uxr_millis();
        while (uros_udp.available() == 0 && uros_udp.parsePacket() == 0) {
            if ((uxr_millis() - start) >= (int64_t)timeout) break;
            delay(1);
        }
        const size_t n = uros_udp.available() ? uros_udp.read(buf, len) : 0;
        diagCount(DIAG_RX_CALLS);
        if (n == 0) diagCount(DIAG_RX_EMPTY); else diagCount(DIAG_RX_BYTES, (uint32_t)n);
        return n;
    }
#endif
    Stream *stream = (Stream *)transport->args;
    stream->setTimeout(timeout);
    const size_t n = stream->readBytes((char *)buf, len);
    diagCount(DIAG_RX_CALLS);
    if (n == 0) diagCount(DIAG_RX_EMPTY); else diagCount(DIAG_RX_BYTES, (uint32_t)n);
    return n;
}

}   // extern "C"

bool urosTransportIsUdp(void) { return uros_use_udp; }

bool initUrosTransport(void)
{
    initMcuEnv();

#ifdef UROS_HAVE_UDP
    // TRANSPORT_DEFAULT is what the config was generated for; the env overrides
    // it. A board flashed with a prebuilt image and no env block still comes up
    // the way its config says.
    const char *mode = envGet("transport", TRANSPORT_DEFAULT);
    uros_use_udp = (strcasecmp(mode, "udp4") == 0 || strcasecmp(mode, "udp") == 0
                    || strcasecmp(mode, "wifi") == 0);
#else
    // No socket: serial is not a default here, it is the only possibility. Saying
    // so is better than silently ignoring a transport=udp4 that can never work.
    const char *mode = envGet("transport", "serial");
    if (strcasecmp(mode, "serial") != 0)
        Serial.printf("[uros] env asks for transport '%s', but this board has no "
                      "Wi-Fi — using serial\n", mode);
    uros_use_udp = false;
#endif

#ifdef UROS_HAVE_UDP
    if (uros_use_udp) {
        uros_agent_ip = envIP("agent_ip", AGENT_IP_DEFAULT);
        uros_agent_port = envU16("agent_port", AGENT_PORT_DEFAULT);
        Serial.print("[uros] transport udp4 -> ");
        Serial.print(uros_agent_ip);
        Serial.printf(":%u\n", (unsigned)uros_agent_port);
        // framing false: UDP datagrams carry their own boundaries, so the
        // stream framer that serial needs would only add overhead.
        rmw_uros_set_custom_transport(false, NULL,
                                      platformio_transport_open,
                                      platformio_transport_close,
                                      platformio_transport_write,
                                      platformio_transport_read);
        return true;
    }
#endif

#if defined(LINO_HOST)
    // The mirror image of the RP2 message above. A host has no USB device port to
    // be a micro-ROS serial client on, so `transport=serial` here is a
    // misconfiguration and not a fallback: installing a Stream transport over
    // stdout would give a client that looks installed and never connects.
    Serial.printf("[uros] env says transport '%s', but the host target is udp4 only "
                  "— set transport=udp4 in the env image\n", mode);
    return false;
#endif

    Serial.println("[uros] transport serial");
    // framing true: a byte stream has no message boundaries of its own.
    // On an RP2 the console wrapper exists only for the tool's terminal (lino_console.h):
    // micro-ROS gets the bare SerialUSB, the object it always had. An ESP32 keeps the
    // wrapper, which is what picks usb or uart0 there.
#if defined(ARDUINO_ARCH_RP2040)
    rmw_uros_set_custom_transport(true, (void *)&linoConsoleStream(),
#else
    rmw_uros_set_custom_transport(true, (void *)&Serial,
#endif
                                  platformio_transport_open,
                                  platformio_transport_close,
                                  platformio_transport_write,
                                  platformio_transport_read);
    return false;
}
#endif /* !LINO_XRCE_NATIVE */
