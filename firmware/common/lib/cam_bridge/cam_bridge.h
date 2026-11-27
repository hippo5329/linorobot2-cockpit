#ifndef CAM_BRIDGE_H
#define CAM_BRIDGE_H

#include <stddef.h>
#include <stdint.h>

// Companion ESP32-S3-CAM UART2 <-> Wi-Fi UDP bridge + redundant Wi-Fi failover.
// Off unless env `cam_rx` >= 0. Keeps only one Wi-Fi radio active on the robot.
void initCamBridge(void);
void pollCamBridge(void);
void pauseCamBridge(void);

// Redundant Wi-Fi failover hooks (micro-ROS + LD19 tunnel over 2 Mbaud UART2 to S3-CAM)
bool camBridgeBackupActive(void);
void camBridgeSetBackup(bool enable, const char *reason);
void camBridgeNotifyAgentStatus(bool agent_ok);
size_t camBridgeSendUros(const uint8_t *buf, size_t len);
size_t camBridgeRecvUros(uint8_t *buf, size_t max_len);
void camBridgeSendLidar(const uint8_t *buf, size_t len);

#endif
