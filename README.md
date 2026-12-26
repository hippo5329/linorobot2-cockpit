# Linorobot2 Cockpit

> **Prebuilt microcontroller firmware for 2WD differential and 4WD skid-steer/mecanum mobile robots, paired with 1-click ROS 2 navigation (SLAM, mapping, Nav2) from a browser.**

[![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy%20%7C%20Lyrical%20%7C%20Rolling-blue.svg)](https://docs.ros.org/)
[![License](https://img.shields.io/badge/License-Apache%202.0-lightgrey.svg)](LICENSE)

Linorobot2 Cockpit turns a wheeled mobile robot into an autonomous **ROS 2** robot in two parts:

1. **Microcontroller firmware (`lino_xrce`)** — prebuilt native Micro-XRCE-DDS firmware for **ESP32, ESP32-S3, Raspberry Pi Pico / Pico 2 (RP2040/RP2350), and Arduino UNO Q** to control **2WD (differential drive)** and **4WD (skid-steer or mecanum)** mobile robots (motors, wheel encoders, IMU, and odometry).
2. **Robot computer ROS 2 stack (Docker + Web UI)** — plug the microcontroller into a Linux **robot computer** (Raspberry Pi, mini-PC, Jetson, or laptop) to run **ROS 2 navigation (SLAM, mapping, and Nav2)**, managed from any browser on your network.

Built on the open-source [linorobot2](https://github.com/linorobot/linorobot2) ROS 2 mobile-robot architecture.

- **One click** detects and flashes the board, writes the robot's settings, starts the `micro_xrce_agent` (MicroXRCEAgent), and runs
  SLAM and Nav2 through to a saved map.
- **Simulation first:** a bare board with nothing wired, or no board at all, runs the real firmware with
  simulated motors, IMU and LiDAR, so the whole stack works before you build anything.
- **No compiling:** releases ship one distro-independent firmware binary per supported microcontroller (six PlatformIO profiles plus one UNO Q Zephyr binary) and multi-arch Docker images for Jazzy, Lyrical and Rolling. Switching ROS 2 distro requires no reflash and no `env` partition change: the firmware subscribes only to `TwistStamped` on `/cmd_vel` on every distro, and a host-side helper (`scripts/twist_to_stamped.py`, launched by `bringup.launch.py`) stamps plain `Twist` from `/cmd_vel_unstamped` for teleop tools.
- **One YAML file per robot**, kept in your own git repository in `~/linorobot2-config/`.

## Quick start

Plug the board in, then on the robot computer:

```bash
git clone https://github.com/hippo5329/linorobot2-cockpit.git
cd linorobot2-cockpit
bash scripts/install_docker.sh     # only if neither Docker nor Podman is installed
docker compose up -d
docker compose logs | grep token   # open the printed http://<robot-computer>:8000/?token=... link
```

Then click **Start 1-Click**. With no board plugged in, the cockpit uses the built-in **Sim MCU**.

## Documentation

Everything else (supported boards, reference designs, wiring, calibration, the pipeline and
troubleshooting) is in the **[wiki](https://github.com/hippo5329/linorobot2-cockpit/wiki)**. Start with:

- [Installation & Docker](https://github.com/hippo5329/linorobot2-cockpit/wiki/Installation-and-Docker)
- [Web UI walkthrough](https://github.com/hippo5329/linorobot2-cockpit/wiki/Web-UI-Guide#quick-start-web-ui-walkthrough-beginners)
- [Troubleshooting](https://github.com/hippo5329/linorobot2-cockpit/wiki/Troubleshooting)

Developer documentation lives in [`docs/`](docs/).

## License & contributing

Apache License 2.0, see [LICENSE](LICENSE). Contribution guidelines and hardware safety invariants are in
[CONTRIBUTING.md](CONTRIBUTING.md).
