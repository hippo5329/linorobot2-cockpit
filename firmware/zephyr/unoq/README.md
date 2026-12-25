# Arduino UNO Q MCU on Zephyr (native `lino_xrce`)

The UNO Q's STM32U585 as a linorobot2 base controller, running Zephyr instead of
the PlatformIO/Arduino firmware in `firmware/src` (PlatformIO cannot build for
this chip). Native `lino_xrce` (Micro-XRCE-DDS-Client + Micro-CDR, pinned in
`firmware/xrce_pins.env`) over the lpuart1 CustomTransport -- no
`micro_ros_zephyr_module`, no rcl/rclc/rmw/rosidl, no per-distro builds.

- `fw/` -- the linorobot2 firmware itself (`firmware/src/main.cpp`, `common/lib`,
  `src/tools`), compiled unmodified against `fw/shim/` (the Arduino surface it
  uses). One distro-independent binary: `FW_ROS_DISTRO="native"`, and
  `/cmd_vel` defaults to `TwistStamped` (plain `Twist` on `/cmd_vel_unstamped`)
  on every distro -- the env block's `stamped_cmd_vel` only overrides it when
  explicitly set, so the same image and env block serve Jazzy, Lyrical and
  Rolling with no per-distro change.
- `fw/src/lino_xrce_zephyr_transport.cpp` -- the Zephyr CustomTransports
  (framing=true) on the interrupt-driven lpuart1 link (`uart_link.cpp`,
  `/dev/ttyHS1` on the QRB2210). Time sync is the session's `TimeSyncWithCb`
  running-average filter (`lino_xrce_session.c`), and `main.cpp`'s Zephyr
  branch keeps the epoch as an offset to the monotonic uptime.
- `fw/src/zephyr_core.cpp` -- the Arduino runtime: time, Serial on the link,
  Wire on the Qwiic bus (i2c4), the env block in the last 8 KB flash page.
- `build.sh [workdir]` -- reproduces the build in `zephyrprojectrtos/ci:v0.29.4`
  (Zephyr 4.4.2, SDK 1.0.1). Needs `LINO_LIBDEPS` from
  `firmware/host/fetch_libdeps.py`. Package with
  `scripts/package_unoq.py <workdir>/build-fw` (single `unoq` profile).
- `compat/` -- `zephyr/posix/time.h` (removed in Zephyr 4.x, still included
  by some headers) and an `isatty` declaration.

Flashing (from the board's own Linux; the SWD pins are not on any header):
stop `arduino-router`, `adb forward tcp:3333 tcp:3333`, `adb shell arduino-debug`,
then `west flash -r openocd` -- or, from a host with the board's OpenOCD,
`scripts/flash_mcu.py --prebuilt unoq` / `scripts/unoq_swd.py`. Restore
Arduino's image with `adb shell arduino-cli burn-bootloader -b arduino:zephyr:unoq -P jlink`.

Diagnostic builds (`LINO_EXTRA_CMAKE=-DLINO_MCU_STATS=1`) publish `/mcu_stats`
at 1 Hz (link counters, LiDAR UART stats).
