# =============================================================================
# Dockerfile — the Linorobot2 Cockpit runtime for the ROBOT COMPUTER
#
# Runs on the computer the microcontroller is plugged into (RPi 5 / Jetson /
# any Linux box): the web supervisor, MicroXRCEAgent, the ROS 2 stack and the
# flashing tools (esptool, picotool). Firmware is normally a prebuilt release
# image fetched at run time; building needs docker/Dockerfile.pio instead.
#
# LINUX ONLY, and must run with `network_mode: host`:
#   * flashing is over USB, which Docker Desktop cannot pass through
#   * Wi-Fi transport needs the board to reach MicroXRCEAgent's UDP port on
#     the LAN, which a NAT'd Docker Desktop VM cannot offer
# =============================================================================
ARG ROS_DISTRO=jazzy

# ---------------------------------------------------------------------------
# Stage 1 — picotool, built from source.
#
# picotool is in neither noble nor resolute, universe included, so there is no
# package to install: without it the RP2040/RP2350 half of the bench cannot be
# flashed at all. It is built here and only the resulting binary is copied into
# the runtime stage, so cmake and the toolchain never reach the shipped image.
#
# This must be a real build rather than the silent `|| echo "not available"`
# fallback it replaces. That fallback turned a missing flasher into a message
# nobody reads until a board fails to flash halfway through a test run.
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS picotool-build
ARG PICOTOOL_VERSION=2.1.1
ARG APT_PROXY=""
RUN if [ -n "$APT_PROXY" ]; then echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/01proxy; fi; \
    apt-get update && apt-get install -y --no-install-recommends \
        git cmake build-essential pkg-config libusb-1.0-0-dev ca-certificates \
    && rm -rf /var/lib/apt/lists/*
# picotool builds against the SDK for headers only, so a shallow clone with no
# submodules is enough and saves most of the download.
RUN git clone --depth 1 -b "${PICOTOOL_VERSION}" https://github.com/raspberrypi/pico-sdk /opt/pico-sdk \
 && git clone --depth 1 -b "${PICOTOOL_VERSION}" https://github.com/raspberrypi/picotool /tmp/picotool \
 && cmake -S /tmp/picotool -B /tmp/picotool/build \
          -DPICO_SDK_PATH=/opt/pico-sdk -DCMAKE_BUILD_TYPE=Release \
 && cmake --build /tmp/picotool/build -j"$(nproc)" \
 && /tmp/picotool/build/picotool version

# ---------------------------------------------------------------------------
# Stage 1b — MicroXRCEAgent, native CMake build (Phase 3).
#
# eProsima/Micro-XRCE-DDS-Agent at the SHA pinned in firmware/xrce_pins.env
# (UXRCE_AGENT_REF), built with its superbuild (Fast-CDR / Fast-DDS /
# Micro-CDR / Micro-XRCE-DDS-Client / spdlog from source) and installed to
# /usr/local. No ROS 2 setup, no colcon, no micro_ros_msgs: the agent is a
# standalone binary, `MicroXRCEAgent udp4 -p <port>` /
# `MicroXRCEAgent serial --dev <dev> -b <baud>`. The runtime stage copies
# /usr/local/bin/MicroXRCEAgent and its shared libraries from here.
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS xrce-agent
ARG ROS_DISTRO
ARG APT_PROXY=""
RUN if [ -n "$APT_PROXY" ]; then echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/01proxy; fi; \
    apt-get update && apt-get install -y --no-install-recommends \
        git build-essential cmake pkg-config ca-certificates \
        libasio-dev libtinyxml2-dev libssl-dev libfoonathan-memory-dev \
        libzstd-dev zlib1g-dev \
    && rm -rf /var/lib/apt/lists/*
COPY firmware/xrce_pins.env /src/firmware/xrce_pins.env
RUN set -a; . /src/firmware/xrce_pins.env; set +a; \
    git clone -q "$UXRCE_AGENT_REPO" /opt/Micro-XRCE-DDS-Agent \
 && git -C /opt/Micro-XRCE-DDS-Agent checkout -q "$UXRCE_AGENT_REF" \
 && cmake -S /opt/Micro-XRCE-DDS-Agent -B /opt/Micro-XRCE-DDS-Agent/build \
        -DCMAKE_INSTALL_PREFIX=/usr/local -DCMAKE_BUILD_TYPE=Release \
        -DUAGENT_SUPERBUILD=ON -DUAGENT_BUILD_TESTS=OFF \
 && cmake --build /opt/Micro-XRCE-DDS-Agent/build -j"$(nproc)" \
 && cmake --install /opt/Micro-XRCE-DDS-Agent/build \
 && ldconfig \
 && MicroXRCEAgent --help | head -5 \
 && rm -rf /opt/Micro-XRCE-DDS-Agent

# ---------------------------------------------------------------------------
# Stage 1c — the Sim MCU: the firmware compiled for the robot computer.
#
# firmware/host/native builds src/main.cpp and every firmware library,
# unmodified, with -DLINO_XRCE_NATIVE against lino_xrce (Micro-XRCE-DDS-Client
# + Micro-CDR only, pinned in firmware/xrce_pins.env) into ONE
# distro-independent `sim_base_node` binary: a UDP4 client of
# MicroXRCEAgent, exactly as an ESP32 on Wi-Fi is. No colcon, no
# hosturos_ws, no rcl/rclc/rmw. scripts/host_firmware.py and
# bringup.launch.py run it as the Sim MCU. Installed to
# /opt/sim_base_node/bin/sim_base_node.
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS hostfw
ARG ROS_DISTRO
ARG APT_PROXY=""
ARG LINO_GIT_REV=unknown
RUN if [ -n "$APT_PROXY" ]; then echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/01proxy; fi; \
    apt-get update && apt-get install -y --no-install-recommends \
        git build-essential cmake python3-venv python3-yaml ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY firmware /src/firmware
COPY scripts /src/scripts
COPY config /src/config
# Micro-CDR + Micro-XRCE-DDS-Client at the pinned SHAs, built once here.
RUN set -a; . /src/firmware/xrce_pins.env; set +a; \
    for spec in "MICRO_CDR $MICRO_CDR_REPO $MICRO_CDR_REF /opt/micro-cdr" \
                "UXRCE_CLIENT $UXRCE_CLIENT_REPO $UXRCE_CLIENT_REF /opt/xrce-client"; do \
        set -- $spec; repo=$2; ref=$3; dest=$4; \
        git clone -q "$repo" "$dest" && git -C "$dest" checkout -q "$ref"; \
    done \
 && cmake -S /opt/micro-cdr -B /opt/micro-cdr/build -DCMAKE_INSTALL_PREFIX=/opt/microcdr \
        -DCMAKE_BUILD_TYPE=Release -DUCDR_ISOLATED_INSTALL=OFF \
 && cmake --build /opt/micro-cdr/build -j"$(nproc)" && cmake --install /opt/micro-cdr/build \
 && cmake -S /opt/xrce-client -B /opt/xrce-client/build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_PREFIX_PATH=/opt/microcdr \
        -DUCLIENT_SUPERBUILD=OFF -DUCLIENT_BUILD_TESTS=OFF -DUCLIENT_BUILD_EXAMPLES=OFF \
        -DUCLIENT_PROFILE_DISCOVERY=OFF -DUCLIENT_PROFILE_UDP=OFF -DUCLIENT_PROFILE_TCP=OFF \
        -DUCLIENT_PROFILE_SERIAL=OFF -DUCLIENT_PROFILE_CUSTOM_TRANSPORT=ON \
        -DUCLIENT_PROFILE_STREAM_FRAMING=OFF -DUCLIENT_CUSTOM_TRANSPORT_MTU=1024 \
 && cmake --build /opt/xrce-client/build -j"$(nproc)" \
 && test -f /opt/xrce-client/build/libmicroxrcedds_client.a \
 && test -f /opt/microcdr/lib/libmicrocdr.a
# The third-party Arduino libraries, from the boards' own lib_deps list, through
# platformio's registry (build stage only; nothing of pio reaches the runtime).
RUN python3 -m venv /opt/pio && /opt/pio/bin/pip install -q platformio \
 && PATH=/opt/pio/bin:$PATH python3 /src/firmware/host/fetch_libdeps.py /tmp/libdeps > /tmp/libdeps.log 2>&1 \
    || { tail -20 /tmp/libdeps.log; exit 1; }
RUN mkdir -p /opt/sim_base_node/gen \
 && python3 /src/scripts/gen_firmware_header.py --mcu host --no-embed-secrets --distro ${ROS_DISTRO} \
        --out /opt/sim_base_node/gen/lino_host_config.h \
 && cmake -S /src/firmware/host/native -B /tmp/native-build -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/opt/sim_base_node \
        -DFIRMWARE_ROOT=/src/firmware -DLINO_LIBDEPS=/tmp/libdeps \
        -DLINO_HOST_HEADER=/opt/sim_base_node/gen/lino_host_config.h \
        -DMICROCDR_ROOT=/opt/microcdr -DMICROXRCE_CLIENT_ROOT=/opt/xrce-client/build \
        -DFW_GIT_REV=$(echo "$LINO_GIT_REV" | cut -c1-7) > /tmp/native.log 2>&1 \
    || { grep -E "error|Error" /tmp/native.log | head -40; exit 1; } \
 && cmake --build /tmp/native-build -j"$(nproc)" >> /tmp/native.log 2>&1 \
 && cmake --install /tmp/native-build \
 && test -x /opt/sim_base_node/bin/sim_base_node \
 && rm -rf /tmp/native-build /tmp/libdeps /tmp/native.log /opt/pio

# ---------------------------------------------------------------------------
# Stage 1c — Orbbec's ros2_astra_camera, the driver for the original Astra Pro
# (depth 2bc5:0403 over Orbbec's OpenNI2, colour 2bc5:0501 as UVC). Orbbec's current
# ROS 2 driver, OrbbecSDK_ROS2, finds the camera but exits for want of a colour profile,
# and with colour off its depth is a tenth of the true range and its camera_info all
# NaN (measured on a real Astra Pro, 2026-10-22); ros2_astra_camera streams colour,
# depth and real intrinsics at 30 Hz. It has no Jazzy/Lyrical release, so it is built
# from a pinned upstream commit with docker/astra_camera_fixes.sh (the header and API
# renames of its open PR #20, and Lyrical's: tf2 headers, ament_target_dependencies,
# message_filters' QoS). It carries Orbbec's own OpenNI2 (libOpenNI2.so and the
# Astra driver), installed beside it in /opt/astra_ws/install/lib --
# launchers/astra_camera_depth.launch.py puts that first on the node's library path,
# ahead of Debian's OpenNI2, which Orbbec's driver crashes in.
#
# Upgraded before building, like the runtime stage, so both agree on the rosidl ABI.
# libusb-1.0-0-dev is named because Ubuntu 24.04's libuvc.pc requires libusb-1.0.pc and
# libuvc-dev does not pull it in (CMake: "None of the required 'libuvc' found", jazzy).
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base AS astra
ARG ROS_DISTRO
ARG APT_PROXY=""
ARG ASTRA_CAMERA_COMMIT=f7e71d9ce806e788cb48d8580aac2c778fba4214
RUN if [ -n "$APT_PROXY" ]; then echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/01proxy; fi; \
    apt-get update && apt-get upgrade -y --no-install-recommends \
 && apt-get install -y --no-install-recommends \
        git build-essential cmake pkg-config python3-colcon-common-extensions \
        libuvc-dev libusb-1.0-0-dev libgoogle-glog-dev libeigen3-dev libopencv-dev nlohmann-json3-dev \
        ros-${ROS_DISTRO}-camera-info-manager ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-image-geometry ros-${ROS_DISTRO}-image-publisher \
        ros-${ROS_DISTRO}-image-transport ros-${ROS_DISTRO}-message-filters \
        ros-${ROS_DISTRO}-tf2-eigen ros-${ROS_DISTRO}-tf2-sensor-msgs ros-${ROS_DISTRO}-tf2-ros \
    && rm -rf /var/lib/apt/lists/*
COPY docker/astra_camera_fixes.sh /tmp/astra_camera_fixes.sh
RUN mkdir -p /opt/astra_ws/src \
 && git clone https://github.com/orbbec/ros2_astra_camera.git /opt/astra_ws/src/ros2_astra_camera \
 && git -C /opt/astra_ws/src/ros2_astra_camera checkout -q ${ASTRA_CAMERA_COMMIT} \
 && bash /tmp/astra_camera_fixes.sh /opt/astra_ws/src/ros2_astra_camera \
 && . /opt/ros/${ROS_DISTRO}/setup.sh \
 && cd /opt/astra_ws \
 && { colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release > /tmp/astra.log 2>&1 \
      || { grep -E "error|Error" /tmp/astra.log | head -40; exit 1; }; } \
 && test -x /opt/astra_ws/install/lib/astra_camera/astra_camera_node \
 && test -f /opt/astra_ws/install/lib/libOpenNI2.so \
 && rm -rf /opt/astra_ws/build /opt/astra_ws/log /opt/astra_ws/src /tmp/astra.log

# ---------------------------------------------------------------------------
# Stage 2 — the robot runtime.
# ---------------------------------------------------------------------------
FROM ros:${ROS_DISTRO}-ros-base

ENV PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    FASTDDS_DEFAULT_PROFILES_FILE=/ws/config/fastdds_service_qos.xml

# Optional apt cache for sites that run one: --build-arg APT_PROXY=http://cache:3142
ARG APT_PROXY=""
RUN if [ -n "$APT_PROXY" ]; then echo "Acquire::http::Proxy \"$APT_PROXY\";" > /etc/apt/apt.conf.d/01proxy; fi

# Bring the base image's ROS packages up to the CURRENT snapshot before adding
# any. This is not hygiene, it is a correctness fix. On a rolling-snapshot
# distro the `ros:<distro>-ros-base` image lags the archive by weeks, and every
# package installed below comes from today's snapshot -- so the two disagree
# about the rosidl ABI. rc-20260919's lyrical image shipped std_msgs from
# 2026-08-11, whose typesupport library defines no `has_buffer_fields_*`
# symbols at all, under geographic_msgs / rosbridge_msgs / robot_localization
# from 2026-09-15, which need them. The result was three nodes dying at
# startup with `undefined symbol: has_buffer_fields_std_msgs__msg__Header`:
# ekf_node (so no /odom), and rosbridge_websocket + rosapi (so the browser
# canvas on :9090 had nothing to talk to) -- on an image that otherwise looked
# perfect, because nothing fails until a node is actually launched.
RUN apt-get update \
 && apt-get upgrade -y --no-install-recommends \
 && rm -rf /var/lib/apt/lists/*

# Everything the launch trees name. The set is not guesswork: it is what
# `FindPackageShare` / `package=` resolve to across launchers/ (the robot
# description is generated as plain URDF by scripts/gen_robot_description.py,
# so robot_state_publisher and joint_state_publisher are needed, xacro and the
# linorobot2_description package are not). A launch file
# that names a missing package throws while the description is being BUILT, so
# one absent package takes the whole bringup down rather than degrading it --
# which is how "package 'joint_state_publisher' not found" left every topic
# empty while the board itself was running perfectly.
#
# rosbridge + rosapi expose the topic graph to the browser canvas on :9090.
# joy_linux + teleop_twist_joy are the Teleop tab's physical-gamepad card; without
# them Start teleop printed "Package 'joy_linux' not found" and exited 0.
# lsof is not optional: the serial-release check reads it to confirm the tty
# was freed before esptool opens it.
# python3-scipy for the on-robot analysis tools (map clusters, fits): +62 MB on
# jazzy, +69 MB on lyrical (measured 2026-10-19; numpy is already in), ~1.5 % of
# the image.
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip python3-yaml python3-serial python3-scipy \
        ros-${ROS_DISTRO}-rosbridge-server \
        ros-${ROS_DISTRO}-rosapi \
        ros-${ROS_DISTRO}-robot-localization \
        ros-${ROS_DISTRO}-imu-tools \
        ros-${ROS_DISTRO}-robot-state-publisher \
        ros-${ROS_DISTRO}-joint-state-publisher \
        ros-${ROS_DISTRO}-teleop-twist-joy \
        lsof usbutils udev curl ca-certificates util-linux \
    && if apt-cache show ros-${ROS_DISTRO}-joy-linux >/dev/null 2>&1; then \
           apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-joy-linux; \
       elif apt-cache show ros-${ROS_DISTRO}-joy >/dev/null 2>&1; then \
           echo "[build] ros-${ROS_DISTRO}-joy-linux not published for ${ROS_DISTRO}; installing ros-${ROS_DISTRO}-joy"; \
           apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-joy; \
       else \
           echo "[build] optional joy package not published for ${ROS_DISTRO}; skipping"; \
       fi \
    && (apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-slam-toolbox \
        || echo "[build] no slam_toolbox binary for ${ROS_DISTRO}; building from source next") \
    && rm -rf /var/lib/apt/lists/*

# Depth cameras + scan filters. realsense2-camera, depthai-ros-driver and
# openni2-camera are optional third-party drivers that may lag behind a rolling
# snapshot, so install them only when apt carries them for this distro.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-depthimage-to-laserscan \
        ros-${ROS_DISTRO}-laser-filters \
        ros-${ROS_DISTRO}-camera-info-manager ros-${ROS_DISTRO}-cv-bridge \
        ros-${ROS_DISTRO}-image-geometry ros-${ROS_DISTRO}-image-publisher \
        ros-${ROS_DISTRO}-image-transport ros-${ROS_DISTRO}-message-filters \
        ros-${ROS_DISTRO}-tf2-eigen ros-${ROS_DISTRO}-tf2-sensor-msgs \
        libuvc-dev libgoogle-glog-dev \
    && for p in ros-${ROS_DISTRO}-realsense2-camera ros-${ROS_DISTRO}-depthai-ros-driver ros-${ROS_DISTRO}-openni2-camera; do \
           if apt-cache show "$p" >/dev/null 2>&1; then \
               apt-get install -y --no-install-recommends "$p"; \
           else \
               echo "[build] optional driver $p not published for ${ROS_DISTRO}; skipping"; \
           fi; \
       done \
    && rm -rf /var/lib/apt/lists/*

# Source fallback for slam_toolbox when apt does not publish ros-<distro>-slam-toolbox
# (e.g. Rolling until the buildfarm publishes a binary after SteveMacenski/slam_toolbox#915).
# Drop slam_toolbox_rviz_plugin before rosdep/colcon so the headless robot image
# does not pull in RViz/Qt. Built into /opt/slam_ws and chained under /opt/lino_ws.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && if [ -d "/opt/ros/${ROS_DISTRO}/share/slam_toolbox" ]; then \
        echo "[build] slam_toolbox came from apt; no source build needed"; \
    else \
        apt-get update \
     && apt-get install -y --no-install-recommends \
            git build-essential cmake python3-colcon-common-extensions python3-rosdep \
            libceres-dev libsuitesparse-dev libtbb-dev libboost-serialization-dev \
     && mkdir -p /opt/slam_ws/src \
     && git clone --depth 1 -b ros2 \
            https://github.com/SteveMacenski/slam_toolbox.git /opt/slam_ws/src/slam_toolbox \
     && rm -rf /opt/slam_ws/src/slam_toolbox/slam_toolbox_rviz_plugin \
     && cd /opt/slam_ws \
     && (rosdep update --rosdistro ${ROS_DISTRO} 2>/dev/null || true) \
     && rosdep install --from-paths /opt/slam_ws/src --ignore-src -y --rosdistro ${ROS_DISTRO} \
            --dependency-types=build --dependency-types=buildtool --dependency-types=exec \
            --skip-keys nav2_map_server \
     && if ! colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                > /tmp/slam.log 2>&1; then \
            echo "[build] slam_toolbox source build FAILED:"; tail -40 /tmp/slam.log; exit 1; \
        fi \
     && tail -5 /tmp/slam.log \
     && test -f /opt/slam_ws/install/share/slam_toolbox/local_setup.bash \
     && rm -rf /opt/slam_ws/build /opt/slam_ws/log /opt/slam_ws/src /tmp/slam.log /var/lib/apt/lists/*; \
    fi

# Nav2. The line this replaces installed `navigation2` and `nav2_bringup` and
# shrugged if either was missing, which on lyrical meant an image with no
# navigation at all -- announced once in the build log and then forgotten.
#
# Measured on 2026-09-19: lyrical publishes 41 matching packages, `nav2_bringup`
# and `opennav_docking` among them, but no `navigation2` metapackage. So the
# metapackage is the only thing actually absent, and installing by pattern gets
# the whole stack. Do not trust that on the next distro -- rolling has neither
# nav2 nor slam_toolbox -- hence the source fallback below. Recipe from the
# console project, which solved this first:
#
#   1. apt-install every published ros-<distro>-(nav2|opennav)-* package. A
#      pattern, not a hand-kept list that drifts with each nav2 release.
#      opennav_* is not optional: nav2_bringup launches opennav_docking, and a
#      ^ros-<distro>-nav2- pattern alone leaves the launch failing on
#      "package 'opennav_docking' not found".
#   2. If nav2_bringup is still absent, build it and the `navigation2`
#      metapackage from source into /opt/nav2_ws. nav2_bringup's CMakeLists
#      find_package()s navigation2, so building it alone stops at "Could not
#      find a package configuration file provided by navigation2".
#      COLCON_IGNORE hides the ~40 sibling packages in the monorepo, which
#      colcon would otherwise insist on rebuilding from source instead of
#      taking from /opt/ros. rosdep must skip `navigation2` (no binary -- that
#      is the whole reason we are here) and `nav2_smac_planner` (not published
#      for lyrical; the cockpit configures nav2_navfn_planner::NavfnPlanner, so
#      nothing we launch needs smac).
#
# This step is fatal on failure, unlike the line it replaces. rc-20260919 is
# the argument: an image that is quietly missing a package ships, gets
# released, and fails on the user's bench instead of in CI.
RUN apt-get update \
 && NAV2_PKGS=$(apt-cache --names-only search "^ros-${ROS_DISTRO}-(nav2|opennav)-" \
        | awk '{print $1}' | grep -v -- '-dbgsym$' | tr '\n' ' ') \
 && if [ -n "$NAV2_PKGS" ]; then \
        echo "[build] nav2 components from apt: $NAV2_PKGS"; \
        apt-get install -y --no-install-recommends $NAV2_PKGS; \
    else \
        echo "[build] no ros-${ROS_DISTRO}-nav2-* packages in apt"; \
    fi \
 && (apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-navigation2 ros-${ROS_DISTRO}-nav2-bringup \
     || echo "[build] no navigation2/nav2_bringup binary for ${ROS_DISTRO}; building from source next") \
 && rm -rf /var/lib/apt/lists/*

RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && if [ -f /opt/slam_ws/install/setup.sh ]; then . /opt/slam_ws/install/setup.sh; fi \
 && if [ -d "/opt/ros/${ROS_DISTRO}/share/nav2_bringup" ]; then \
        echo "[build] nav2_bringup came from apt; no source build needed"; \
    elif [ -d "/opt/ros/${ROS_DISTRO}/share/nav2_common" ]; then \
        apt-get update \
     && mkdir -p /opt/nav2_ws/src \
     && cd /opt/nav2_ws/src \
     && (git clone --depth 1 -b ${ROS_DISTRO} https://github.com/ros-navigation/navigation2.git navigation2 \
         || git clone --depth 1 -b main https://github.com/ros-navigation/navigation2.git navigation2) \
     && KEEP='/(nav2_bringup|navigation2)$' \
     && find /opt/nav2_ws/src/navigation2 -name package.xml -printf '%h\n' \
            | grep -vE "$KEEP" | xargs -r -I@ touch @/COLCON_IGNORE \
     && cd /opt/nav2_ws \
     && (rosdep update --rosdistro ${ROS_DISTRO} 2>/dev/null || true) \
     && (rosdep install --from-paths $(find /opt/nav2_ws/src/navigation2 -name package.xml \
                -printf '%h\n' | grep -E "$KEEP" | tr '\n' ' ') \
             --ignore-src -y --rosdistro ${ROS_DISTRO} \
             --skip-keys 'navigation2 nav2_smac_planner microxrcedds_agent' || true) \
     && if ! colcon build --merge-install --packages-select nav2_bringup navigation2 \
                --cmake-args -DCMAKE_BUILD_TYPE=Release \
                > /tmp/nav2.log 2>&1; then \
            echo "[build] Nav2 source build FAILED:"; tail -40 /tmp/nav2.log; exit 1; \
        fi \
     && tail -5 /tmp/nav2.log \
     && test -f /opt/nav2_ws/install/share/nav2_bringup/local_setup.bash \
     && rm -rf /opt/nav2_ws/build /opt/nav2_ws/log /opt/nav2_ws/src /tmp/nav2.log /var/lib/apt/lists/*; \
    else \
        apt-get update \
     && apt-get install -y --no-install-recommends \
            git build-essential cmake python3-colcon-common-extensions python3-rosdep \
            libceres-dev libsuitesparse-dev libboost-all-dev libompl-dev \
            libgraphicsmagick++-dev libxtensor-dev nlohmann-json3-dev \
            ros-${ROS_DISTRO}-behaviortree-cpp ros-${ROS_DISTRO}-bondcpp ros-${ROS_DISTRO}-bond \
            ros-${ROS_DISTRO}-angles ros-${ROS_DISTRO}-diagnostics ros-${ROS_DISTRO}-diagnostic-updater \
            ros-${ROS_DISTRO}-test-msgs ros-${ROS_DISTRO}-twist-mux ros-${ROS_DISTRO}-xacro \
            ros-${ROS_DISTRO}-rviz-common ros-${ROS_DISTRO}-rviz-default-plugins \
            ros-${ROS_DISTRO}-rviz-rendering ros-${ROS_DISTRO}-interactive-markers \
            ros-${ROS_DISTRO}-pcl-conversions \
     && (apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-pcl-ros || true) \
     && mkdir -p /opt/nav2_ws/src \
     && cd /opt/nav2_ws/src \
     && (git clone --depth 1 -b ${ROS_DISTRO} https://github.com/ros-navigation/navigation2.git navigation2 \
         || git clone --depth 1 -b main https://github.com/ros-navigation/navigation2.git navigation2) \
     && find /opt/nav2_ws/src/navigation2 -maxdepth 3 -type d -name nav2_system_tests -exec touch {}/COLCON_IGNORE \; \
     && cd /opt/nav2_ws \
     && (rosdep update --rosdistro ${ROS_DISTRO} 2>/dev/null || true) \
     && (rosdep install --from-paths /opt/nav2_ws/src --ignore-src -y --rosdistro ${ROS_DISTRO} \
             --dependency-types=build --dependency-types=buildtool --dependency-types=exec \
             --skip-keys 'navigation2 nav2_system_tests microxrcedds_agent' || true) \
     && if ! colcon build --merge-install --parallel-workers 8 \
                --packages-up-to nav2_bringup nav2_map_server nav2_amcl \
                nav2_navfn_planner nav2_regulated_pure_pursuit_controller nav2_dwb_controller \
                nav2_bt_navigator nav2_behaviors nav2_waypoint_follower nav2_velocity_smoother \
                nav2_collision_monitor nav2_lifecycle_manager nav2_costmap_2d nav2_msgs nav2_smoother \
                --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
                > /tmp/nav2.log 2>&1; then \
            echo "[build] Nav2 full source build FAILED:"; tail -60 /tmp/nav2.log; exit 1; \
        fi \
     && tail -10 /tmp/nav2.log \
     && test -f /opt/nav2_ws/install/share/nav2_bringup/local_setup.bash \
     && rm -rf /opt/nav2_ws/build /opt/nav2_ws/log /opt/nav2_ws/src /tmp/nav2.log /var/lib/apt/lists/*; \
    fi

# esptool from pip rather than the archive: the packaged version lags behind
# current ESP32-S3 silicon revisions.
#
# --ignore-installed is load-bearing, and it applies to the whole set rather
# than to one named package. These wheels want newer versions of things the ros
# base image already carries from dpkg, and a dpkg-installed distribution has no
# RECORD file, so pip cannot uninstall it: the install aborts with
# "uninstall-no-record-file / Cannot uninstall <pkg>". Which package trips it
# varies by distro -- cryptography on jazzy, typing_extensions on lyrical -- so
# naming them one at a time only moves the failure. Installing over the dpkg
# copies instead of replacing them keeps the layer buildable on every distro.
# websockets is uvicorn[standard]'s too; named here because scripts/battery_sag.py reads /battery
# through rosbridge with it (a 20 MB process instead of a 165 MB rclpy node on the UNO Q).
# opentelemetry-api 1.46.0 made _logs.get_logger() args keyword-only, breaking fastapi 0.165.1.
RUN pip install --no-cache-dir --ignore-installed \
        "fastapi>=0.110" "opentelemetry-api<1.46" "uvicorn[standard]>=0.27" "esptool>=4.7" "websockets>=12"
# libusb is the runtime half of picotool: RP2040/RP2350 flashing speaks raw USB
# to the bootloader, not a serial protocol, so there is no tty involved at all.
RUN apt-get update && apt-get install -y --no-install-recommends libusb-1.0-0 \
    && rm -f /etc/apt/apt.conf.d/01proxy && rm -rf /var/lib/apt/lists/*
# rviz2 -- the EXECUTABLE, 20 KB. Everything it needs is already in this image:
# rviz_common, rviz_default_plugins, rviz_rendering, rviz_ogre_vendor and
# nav2_rviz_plugins arrive as dependencies of the stack, and so do Qt,
# libgl1-mesa-dri, libxkbcommon-x11-0 and libxcb-cursor0. Measured on the
# published lyrical image: `apt-get install ros-$ROS_DISTRO-rviz2` reports one
# new package, 20164 bytes to download, 122 KB installed, and the image goes
# from 5.43 to 5.44 GB.
#
# So the viewer does not get an image of its own. A separate one measured
# 1.63 GB and two more tags per distro -- four more manifests once arm64 lands
# -- to save 20 KB here, and it left the headless noVNC path still needing
# rviz2 on the robot. docker-compose.yml's `rviz` profile runs THIS image with
# the host's display mounted; docker/rviz-entrypoint.sh is its entrypoint and
# arrives with the rest of the repo at /ws.
#
# And the web viewer for a robot with no screen (Tab 9, the rviz_novnc action):
# RViz on a virtual display (Xvfb), served by x11vnc and turned into a browser
# page by noVNC + websockify. The action used to `sudo apt-get install` them on
# first use, which in this image -- the cockpit runs as the user, with no
# passwordless sudo -- could only fail; the browser check of 2026-09-26 found
# every one of them missing. Packaged here, the way upstream linorobot2's
# docker-compose ships a VNC service for the same purpose.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-${ROS_DISTRO}-rviz2 xvfb x11vnc novnc websockify \
 && rm -f /etc/apt/apt.conf.d/01proxy && rm -rf /var/lib/apt/lists/*

COPY --from=picotool-build /tmp/picotool/build/picotool /usr/local/bin/picotool

# MicroXRCEAgent (stage xrce-agent) installed to /usr/local: binary + shared
# libraries, no ROS setup script to source. The Sim MCU (stage hostfw):
# the native sim_base_node binary.
COPY --from=xrce-agent /usr/local/bin/MicroXRCEAgent /usr/local/bin/MicroXRCEAgent
COPY --from=xrce-agent /usr/local/lib /usr/local/lib
# Fast-DDS links the system libfoonathan-memory (apt in the agent stage),
# which lives outside /usr/local -- carry the runtime .so along.
COPY --from=xrce-agent /usr/lib/*-linux-gnu/libfoonathan_memory.so* /usr/local/lib/
COPY --from=hostfw /opt/sim_base_node /opt/sim_base_node
RUN ldconfig && MicroXRCEAgent --help | head -3 && test -x /opt/sim_base_node/bin/sim_base_node
# Orbbec's Astra Pro driver (stage astra), at the path it was built at.
COPY --from=astra /opt/astra_ws/install /opt/astra_ws/install

WORKDIR /ws
COPY . /ws

# The RViz layouts the host viewer opens (docker-compose.yml `rviz`, and
# docker/rviz-entrypoint.sh). The entrypoint seeded its volume from
# /opt/cockpit-rviz, which nothing ever created, so `--config slam` on a laptop
# ended "rviz config not found: /rviz/slam.rviz; available:" (checked
# 2026-09-26 from a second machine on the robot's subnet). /rviz is in the
# image too, world-writable: Docker fills a NEW named volume from the image's
# directory at its mount point, so the viewer -- which runs as the user, not
# root -- can save a layout into it.
RUN mkdir -p /opt/cockpit-rviz /rviz \
 && cp /ws/rviz/*.rviz /opt/cockpit-rviz/ \
 && cp /ws/rviz/*.rviz /rviz/ \
 && chmod 1777 /rviz && chmod 0666 /rviz/*.rviz

# The ROS workspace. bringup needs two packages beyond this repo:
# ldlidar_stl_ros2 for a real LD19, and MicroXRCEAgent above. The driver is
# staged into docker/vendor by scripts/prepare_docker_vendor.sh (which clones it
# when it is not beside this repo), because COPY cannot reach outside the build
# context.
# --base-paths rather than a src/ tree of symlinks: colcon discovers packages by
# recursing the given paths, and /ws already contains both this package and the
# staged vendor ones. --merge-install gives a single setup.bash to source.
# Two base paths, not one. /ws is itself a package -- package.xml sits at its
# root -- and colcon stops descending as soon as it identifies one, so the
# vendor package nested inside it is never seen. Naming the directory
# explicitly is what makes them build.
# The build must NOT be piped into tail: a pipeline exits with the status of its
# last command, so `colcon ... | tail` reported success for a failed build, and
# the old `test -f /opt/lino_ws/setup.bash` guard passed anyway because colcon
# writes that file even when every package fails. rc-20260919 shipped that way
# on both distros -- no local_setup.bash for this package and no
# ldlidar_stl_ros2 at all -- so bringup could not start on any released image.
# Redirect instead, show the tail only on failure, and assert the artefacts
# that actually prove the overlay is usable.
# The other LiDAR drivers (sllidar_ros2 for RPLIDAR, ydlidar_ros2_driver,
# xv_11_driver) are staged beside ldlidar_stl_ros2. ydlidar_ros2_driver links
# YDLIDAR's SDK, which is plain CMake (COLCON_IGNORE'd in the staging) and is
# installed into /usr/local first. CMake 4 (lyrical) removed what the SDK's
# install script still uses (a target's LOCATION property, CMP0026 OLD, and
# cmake_minimum_required 2.8), so there it is configured with a pip-installed
# CMake 3 used for this one build and deleted after.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && if [ -f /opt/slam_ws/install/setup.sh ]; then . /opt/slam_ws/install/setup.sh; fi \
 && if [ -f /opt/nav2_ws/install/setup.sh ]; then . /opt/nav2_ws/install/setup.sh; fi \
 && if [ -d /ws/docker/vendor/YDLidar-SDK ]; then \
        CM=cmake; \
        if [ "$(cmake --version | head -1 | grep -o '[0-9]*' | head -1)" -ge 4 ]; then \
            python3 -m pip install -q --break-system-packages --root-user-action=ignore \
                --target /tmp/cm "cmake<4" && CM=/tmp/cm/cmake/data/bin/cmake; \
        fi; \
        mkdir -p /tmp/ydsdk && cd /tmp/ydsdk \
        && if ! { $CM /ws/docker/vendor/YDLidar-SDK -DCMAKE_BUILD_TYPE=Release \
                  && make -j"$(nproc)" && make install; } > /tmp/ydsdk.log 2>&1; then \
            echo "[build] YDLidar-SDK build FAILED:"; tail -40 /tmp/ydsdk.log; exit 1; \
        fi; \
        cd / && rm -rf /tmp/ydsdk /tmp/ydsdk.log /tmp/cm && ldconfig; \
    fi \
 && bases="/ws"; [ -d /ws/docker/vendor ] && bases="$bases /ws/docker/vendor"; \
    # Release: without a build type colcon compiles at -O0. Every node built here --
    # explore_lite, the LD / RPLIDAR / YDLIDAR / XV-11 drivers -- ran unoptimised in
    # rc-20261004.1 (explore 12.4 MB, no .cold sections; the hand-built Release one is
    # 2.4 MB), and on a busy bench lyrical exploration starved Nav2 into "Failed to
    # make progress" on the way home.
    if ! colcon build --base-paths $bases --merge-install \
            --install-base /opt/lino_ws --build-base /tmp/colcon_build \
            --cmake-args -DCMAKE_BUILD_TYPE=Release \
            > /tmp/colcon.log 2>&1; then \
        echo "[build] colcon build FAILED:"; tail -40 /tmp/colcon.log; exit 1; \
    fi; \
    tail -8 /tmp/colcon.log \
 && rm -rf /tmp/colcon_build /ws/log /tmp/colcon.log \
 && test -f /opt/lino_ws/setup.bash \
 && test -f /opt/lino_ws/share/linorobot2_cockpit/local_setup.bash \
 && test -x /opt/lino_ws/lib/ldlidar_stl_ros2/ldlidar_stl_ros2_node \
 && test -x /opt/lino_ws/lib/sllidar_ros2/sllidar_node \
 && test -x /opt/lino_ws/lib/ydlidar_ros2_driver/ydlidar_ros2_driver_node \
 && test -x /opt/lino_ws/lib/xv_11_driver/xv_11_driver \
 && test -x /opt/lino_ws/lib/explore_lite/explore

# ...and prove the overlay is usable, not merely present: ros2 must RESOLVE
# both packages and the bringup launch file must be where a launch resolves it.
# Sourcing is the part that actually broke -- share/<pkg>/local_setup.bash is
# named by package.dsv, so a missing one makes `source setup.bash` fail with
# `not found: ".../local_setup.bash"` and every launch after it.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && . /opt/lino_ws/setup.sh \
 && ros2 pkg prefix linorobot2_cockpit \
 && ros2 pkg prefix ldlidar_stl_ros2 \
 && ros2 pkg prefix slam_toolbox \
 && test -f "$(ros2 pkg prefix linorobot2_cockpit)/share/linorobot2_cockpit/launchers/bringup.launch.py" \
 && echo "[build] ROS overlay OK"

# The overlay check above proves the packages are THERE. It does not prove they
# can be loaded together, and on a rolling-snapshot distro that is a different
# question: every rosidl typesupport library is dlopened lazily, the first time
# something publishes that type, so an ABI mismatch is invisible until a node
# runs. rc-20260919's lyrical image passed every structural check and then lost
# ekf_node, rosbridge_websocket and rosapi at startup to
# `undefined symbol: has_buffer_fields_std_msgs__msg__Header`.
#
# Creating one publisher per message package is what forces the dlopen. These
# are the packages whose absence or breakage takes the stack down: the three
# that actually broke, plus the types bringup itself publishes.
RUN . /opt/ros/${ROS_DISTRO}/setup.sh \
 && . /opt/lino_ws/setup.sh \
 && python3 /ws/scripts/check_ros_abi.py \
 && echo "[build] ROS ABI OK"

# Prove the agent starts on BOTH transports, not just one. The prebuilt binary
# this replaced passed a udp4 probe and then died with "*** stack smashing
# detected ***" the moment it opened a tty, so probing one transport proves
# nothing about the other. socat gives the serial probe a pty to open; without a
# device the serial agent exits immediately for the wrong reason.
# timeout -k because the agent ignores SIGTERM.
RUN apt-get update && apt-get install -y --no-install-recommends socat \
    && rm -rf /var/lib/apt/lists/*
RUN socat -d -d pty,raw,echo=0,link=/tmp/probe_tty pty,raw,echo=0 & \
    sleep 2; \
    for probe in "udp4 -p 18888" "serial --dev /tmp/probe_tty -b 921600"; do \
        out=$(timeout -k 2 6 MicroXRCEAgent $probe 2>&1 || true); \
        echo "[probe] $probe"; echo "$out" | tail -2; \
        if echo "$out" | grep -qi "stack smashing\|error while loading\|Aborted"; then \
            echo "[probe] FAILED: the agent does not survive '$probe'"; exit 1; \
        fi; \
    done

ENV ROS_WS_SETUP=/opt/lino_ws/setup.bash

# The user's robot configs are a bind mount at /config, seeded from
# config/reference by scripts/cockpit_paths.py on first start.
RUN mkdir -p /config /ws/firmware/prebuilt /ws/logs /ws/maps

COPY docker/entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

# The commit this image was built from, where a tool can read it: the OCI label for the
# registry, /ws/BUILD_COMMIT inside. `COPY . /ws` carries no .git, so without this an
# image could not say which tree it holds, and a test could run an older image's backend
# or Sim MCU beside newer scripts without anything noticing.
ARG LINO_GIT_REV=unknown
LABEL org.opencontainers.image.revision=$LINO_GIT_REV
RUN printf '%s\n' "$LINO_GIT_REV" > /ws/BUILD_COMMIT
# A release image names its own release: VERSION is what fetch_prebuilt.py asks for, and
# the tree's `<date>-dev` made a release image fetch the NEWEST release's firmware -- the
# wrong firmware for it as soon as a newer release exists. Only a tag build sets this.
ARG LINO_VERSION=
RUN if [ -n "$LINO_VERSION" ]; then printf '%s\n' "$LINO_VERSION" > /ws/VERSION; fi

ENV COCKPIT_CONFIG_DIR=/config
EXPOSE 8000 9090
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["python3", "web/backend/main.py"]
