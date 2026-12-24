#!/usr/bin/env bash
# Build the UNO Q firmware for the Arduino UNO Q's STM32U585 (Zephyr, native
# lino_xrce).
#
#   firmware/zephyr/unoq/build.sh [workdir]   default workdir: ./zephyr-work
#
# One distro-independent binary: Micro-XRCE-DDS-Client + Micro-CDR (pinned in
# firmware/xrce_pins.env) over the lpuart1 CustomTransport, FW_ROS_DISTRO
# "native". /cmd_vel Twist vs TwistStamped is chosen at run time from the env
# block's `stamped_cmd_vel`, so the same image serves Jazzy, Lyrical and
# Rolling -- flash once, rewrite only the env block per distro. No
# no micro-ROS Zephyr module, no lyrical patcher, no per-distro build.
#
# fw needs LINO_LIBDEPS=<dir> from firmware/host/fetch_libdeps.py (I2Cdevlib,
# SparkFun BNO080): it is fetched with pio, which this build does not carry.
#
# Everything runs in the Zephyr CI image (it carries SDK 1.0.1). The workdir is mounted
# as /work, which is the path the app CMakeLists name.
#
# UNOQ_WORK_VOLUME=<name>: the docker daemon cannot see this filesystem -- a CI job that is
# itself a container, talking to the host's daemon, where `-v <job path>:/work` mounts an
# empty host directory. The workdir is then copied into that named volume, built there, and
# the build directory copied back; the volume is removed afterwards.
set -euo pipefail
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
WORK=$(mkdir -p "${1:-$PWD/zephyr-work}" && cd "${1:-$PWD/zephyr-work}" && pwd)
IMAGE=zephyrprojectrtos/ci:v0.29.4
ZEPHYR_REV=v4.4.2                 # first releases with boards/arduino/uno_q

: "${LINO_LIBDEPS:?fw needs LINO_LIBDEPS=<fetch_libdeps.py directory>}"
SRC="$WORK/unoq_fw"
rm -rf "$SRC" "$WORK/compat"
cp -r "$HERE/fw" "$SRC"
cp -r "$HERE/compat" "$WORK/compat"
rm -rf "$WORK/firmware" "$WORK/libdeps"
mkdir -p "$WORK/firmware"
( cd "$HERE/../.." && tar -c --exclude=zephyr --exclude=prebuilt --exclude=.pio . ) | tar -x -C "$WORK/firmware"
cp -r "$LINO_LIBDEPS" "$WORK/libdeps"
# The header's fallback layer only: the env block (written at flash time)
# carries the robot, and `stamped_cmd_vel: auto` in it is resolved by the
# flasher from the run's distro, not by this build.
python3 "$HERE/../../../scripts/gen_firmware_header.py" --mcu unoq --no-embed-secrets \
    --out "$WORK/unoq_header.h" >/dev/null
REV=${FW_GIT_REV:-$(git -C "$HERE" rev-parse --short=7 HEAD 2>/dev/null || echo unknown)}   # from the caller when the tree is a copy
EXTRA_CMAKE="-DFIRMWARE_ROOT=/work/firmware -DLINO_HEADER=/work/unoq_header.h -DLINO_LIBDEPS=/work/libdeps -DFW_GIT_REV=$REV ${LINO_EXTRA_CMAKE:-}"

# Pinned eProsima sources (firmware/xrce_pins.env is the single source of
# truth; the same pins firmware/common/xrce_native.py uses for PlatformIO).
# Reuse a checkout only when its HEAD is the pinned SHA.
fetch_pinned() {  # <repo> <ref> <dest>
  if [ -d "$3/.git" ] && git -C "$3" rev-parse HEAD 2>/dev/null | grep -q "^$2"; then
    return 0
  fi
  rm -rf "$3"
  git clone -q "$1" "$3"
  git -C "$3" checkout -q "$2"
}
PINS="$HERE/../../../firmware/xrce_pins.env"
UXRCE_REPO=$(sed -n 's/^UXRCE_CLIENT_REPO=//p' "$PINS")
UXRCE_REF=$(sed -n 's/^UXRCE_CLIENT_REF=//p' "$PINS")
CDR_REPO=$(sed -n 's/^MICRO_CDR_REPO=//p' "$PINS")
CDR_REF=$(sed -n 's/^MICRO_CDR_REF=//p' "$PINS")
[ -n "$UXRCE_REPO" ] && [ -n "$UXRCE_REF" ] && [ -n "$CDR_REPO" ] && [ -n "$CDR_REF" ] \
  || { echo "could not read pins from $PINS" >&2; exit 2; }
fetch_pinned "$UXRCE_REPO" "$UXRCE_REF" "$WORK/xrce-client"
fetch_pinned "$CDR_REPO" "$CDR_REF" "$WORK/micro-cdr"
EXTRA_CMAKE="$EXTRA_CMAKE -DXRCE_CLIENT_ROOT=/work/xrce-client -DMICRO_CDR_ROOT=/work/micro-cdr"

MOUNT="$WORK"
if [ -n "${UNOQ_WORK_VOLUME:-}" ]; then
  MOUNT=$UNOQ_WORK_VOLUME
  STAGE="$UNOQ_WORK_VOLUME-stage"
  trap 'docker rm -f "$STAGE" >/dev/null 2>&1; docker volume rm -f "$UNOQ_WORK_VOLUME" >/dev/null 2>&1' EXIT
  docker volume create "$UNOQ_WORK_VOLUME" >/dev/null
  docker create --name "$STAGE" -v "$UNOQ_WORK_VOLUME:/work" "$IMAGE" true >/dev/null
  docker cp "$WORK/." "$STAGE:/work/"
  # docker cp lands as root: hand /work to the build's user.
  docker run --rm -u 0 -v "$UNOQ_WORK_VOLUME:/work" "$IMAGE" chown -R "$(id -u):$(id -g)" /work
fi
docker run --rm -u "$(id -u):$(id -g)" -e HOME=/tmp \
  -e ZEPHYR_SDK_INSTALL_DIR=/opt/toolchains/zephyr-sdk-1.0.1 \
  -v "$MOUNT:/work" -w /work "$IMAGE" bash -c "
set -e
[ -d zephyrproject/.west ] || west init -m https://github.com/zephyrproject-rtos/zephyr --mr $ZEPHYR_REV zephyrproject
cd zephyrproject
west config manifest.project-filter -- '-.*,+cmsis.*,+hal_stm32'
west update --narrow -o=--depth=1 >/dev/null
[ -d /work/pyvenv ] || python3 -m venv --system-site-packages /work/pyvenv
. /work/pyvenv/bin/activate
pip install -q catkin_pkg lark empy==3.3.4 colcon-common-extensions
west build -p always -b arduino_uno_q -d /work/build-fw /work/unoq_fw -- $EXTRA_CMAKE
"
if [ -n "${UNOQ_WORK_VOLUME:-}" ]; then
  rm -rf "$WORK/build-fw"
  docker cp "$STAGE:/work/build-fw" "$WORK/build-fw"
fi
ls -la "$WORK/build-fw/zephyr/zephyr.bin" "$WORK/build-fw/zephyr/zephyr.elf"
