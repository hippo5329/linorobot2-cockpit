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
#ifndef LIDAR_H
#define LIDAR_H
#include <stdint.h>

void poweronLidar(void);
void poweroffLidar(void);
void initLidar(void);
void pauseLidar(void);   // an OTA update owns the radio until the reboot

// On-board real-LiDAR range guard (LD19 packets parsed in-flight on the MCU):
// returns true when the MCU is actively draining a real LiDAR UART, and the
// nearest valid return (metres) in the front (+/-30 deg) or rear (150..210 deg)
// cones. Fails closed (returns 0.0f) if no valid packets arrived within
// max_age_ms; returns -1.0f when forwarding is inactive or the cone is open.
bool  lidarForwardingActive(void);
float lidarFrontMinM(uint32_t max_age_ms = 500);
float lidarRearMinM(uint32_t max_age_ms = 500);

#endif
