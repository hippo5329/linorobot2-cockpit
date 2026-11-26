#ifndef CAM_BRIDGE_H
#define CAM_BRIDGE_H

// Companion ESP32-S3-CAM UART2 <-> Wi-Fi UDP bridge (ESP32/ESP32-S3 only).
// Off unless env `cam_rx` >= 0. Keeps only one Wi-Fi radio active on the robot.
void initCamBridge(void);
void pollCamBridge(void);
void pauseCamBridge(void);

#endif
