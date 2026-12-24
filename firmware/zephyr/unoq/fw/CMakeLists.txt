cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(unoq_fw)
# The linorobot2 firmware itself -- src/main.cpp, common/lib, src/tools -- compiled
# unmodified for the UNO Q's STM32U585, against shim/ (the Arduino surface it uses),
# as firmware/host/app does for the robot computer. build.sh passes:
#   FIRMWARE_ROOT  the firmware tree
#   LINO_HEADER    gen_firmware_header.py --mcu unoq
#   LINO_LIBDEPS   fetch_libdeps.py's directory (I2Cdevlib, SparkFun BNO080)
#   XRCE_CLIENT_ROOT  Micro-XRCE-DDS-Client source tree (pinned, firmware/xrce_pins.env)
#   MICRO_CDR_ROOT    Micro-CDR source tree (pinned, firmware/xrce_pins.env)
# Native lino_xrce (Micro-XRCE-DDS-Client + Micro-CDR only): no
# no micro-ROS Zephyr module, no rcl/rclc/rmw/rosidl, and ONE distro-independent
# binary -- FW_ROS_DISTRO="native", /cmd_vel Twist vs TwistStamped chosen at
# run time from the env block's `stamped_cmd_vel` (main.cpp), as on the boards.
foreach(v FIRMWARE_ROOT LINO_HEADER LINO_LIBDEPS XRCE_CLIENT_ROOT MICRO_CDR_ROOT)
  if(NOT DEFINED ${v})
    message(FATAL_ERROR "${v} is not set (see build.sh)")
  endif()
endforeach()
file(GLOB LIB_SOURCES ${FIRMWARE_ROOT}/common/lib/*/*.cpp)
# lino_xrce_transport.cpp is the Arduino Stream/WiFiUDP transport; the Zephyr
# build uses src/lino_xrce_zephyr_transport.cpp (lpuart1) instead.
list(FILTER LIB_SOURCES EXCLUDE REGEX "lino_xrce_transport\\.cpp$")
file(GLOB TOOL_SOURCES ${FIRMWARE_ROOT}/src/tools/*.cpp)
file(GLOB LIB_DIRS LIST_DIRECTORIES true ${FIRMWARE_ROOT}/common/lib/*)
file(GLOB DEP_DIRS LIST_DIRECTORIES true ${LINO_LIBDEPS}/I2Cdevlib-* "${LINO_LIBDEPS}/SparkFun BNO080*")
set(DEP_SOURCES "")
set(DEP_INCLUDES "")
foreach(d ${DEP_DIRS})
  if(IS_DIRECTORY ${d})
    file(GLOB s ${d}/*.cpp ${d}/src/*.cpp)
    list(APPEND DEP_SOURCES ${s})
    list(APPEND DEP_INCLUDES ${d})
    if(IS_DIRECTORY ${d}/src)
      list(APPEND DEP_INCLUDES ${d}/src)
    endif()
  endif()
endforeach()
# Every source in src/, as PlatformIO compiles it -- not main.cpp by name (base_ident.cpp).
file(GLOB APP_SOURCES ${FIRMWARE_ROOT}/src/*.cpp)

# --- Micro-XRCE-DDS-Client + Micro-CDR, compiled from the pinned sources ---
# config.h from the .in templates, exactly as firmware/common/xrce_native.py
# does for PlatformIO: custom transport only, stream framing, MTU 1024, one
# stream of each kind. src/c/util/time.c is excluded: it needs
# clock_gettime, which picolibc lacks; lino_xrce_compat.cpp provides
# uxr_millis()/uxr_nanos() from the Zephyr uptime instead.
function(_xrce_version dir out_var)
  file(READ ${dir}/CMakeLists.txt _txt)
  string(REGEX MATCH "project\\(microxrcedds_client VERSION \"([0-9.]+)\"" _m "${_txt}")
  if(_m)
    set(${out_var} "${CMAKE_MATCH_1}" PARENT_SCOPE)
  else()
    set(${out_var} "3.0.2" PARENT_SCOPE)
  endif()
endfunction()
function(_cdr_version dir out_var)
  file(READ ${dir}/CMakeLists.txt _txt)
  string(REGEX MATCH "project\\(microcdr VERSION \"([0-9.]+)\"" _m "${_txt}")
  if(_m)
    set(${out_var} "${CMAKE_MATCH_1}" PARENT_SCOPE)
  else()
    set(${out_var} "2.0.2" PARENT_SCOPE)
  endif()
endfunction()
_xrce_version(${XRCE_CLIENT_ROOT} XRCE_VERSION)
_cdr_version(${MICRO_CDR_ROOT} CDR_VERSION)
string(REPLACE "." ";" _v "${XRCE_VERSION}")
list(GET _v 0 XRCE_MAJOR)
list(GET _v 1 XRCE_MINOR)
list(GET _v 2 XRCE_PATCH)
string(REPLACE "." ";" _v "${CDR_VERSION}")
list(GET _v 0 CDR_MAJOR)
list(GET _v 1 CDR_MINOR)
list(GET _v 2 CDR_PATCH)
set(GEN_DIR ${CMAKE_BINARY_DIR}/generated)
file(READ ${XRCE_CLIENT_ROOT}/include/uxr/client/config.h.in _cfg)
foreach(_keep UCLIENT_PROFILE_CUSTOM_TRANSPORT UCLIENT_PROFILE_STREAM_FRAMING UCLIENT_TWEAK_XRCE_WRITE_LIMIT)
  string(REPLACE "#cmakedefine ${_keep}" "#define ${_keep}" _cfg "${_cfg}")
endforeach()
string(REGEX REPLACE "#cmakedefine ([A-Za-z_][A-Za-z0-9_]*)" "/* #undef \\1 */" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION_MAJOR@" "${XRCE_MAJOR}" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION_MINOR@" "${XRCE_MINOR}" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION_PATCH@" "${XRCE_PATCH}" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION@" "${XRCE_VERSION}" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MAX_OUTPUT_BEST_EFFORT_STREAMS@" "1" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MAX_OUTPUT_RELIABLE_STREAMS@" "1" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MAX_INPUT_BEST_EFFORT_STREAMS@" "1" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MAX_INPUT_RELIABLE_STREAMS@" "1" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MAX_SESSION_CONNECTION_ATTEMPTS@" "10" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MIN_SESSION_CONNECTION_INTERVAL@" "1000" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_MIN_HEARTBEAT_TIME_INTERVAL@" "100" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_CUSTOM_TRANSPORT_MTU@" "1024" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_UDP_TRANSPORT_MTU@" "512" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_TCP_TRANSPORT_MTU@" "512" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_SERIAL_TRANSPORT_MTU@" "512" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_SHARED_MEMORY_MAX_ENTITIES@" "4" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_SHARED_MEMORY_STATIC_MEM_SIZE@" "10" _cfg "${_cfg}")
string(REPLACE "@UCLIENT_HARD_LIVELINESS_CHECK_TIMEOUT@" "10000" _cfg "${_cfg}")
file(WRITE ${GEN_DIR}/uxr/client/config.h "${_cfg}")
file(READ ${MICRO_CDR_ROOT}/include/ucdr/config.h.in _cfg)
string(REPLACE "@PROJECT_VERSION_MAJOR@" "${CDR_MAJOR}" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION_MINOR@" "${CDR_MINOR}" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION_PATCH@" "${CDR_PATCH}" _cfg "${_cfg}")
string(REPLACE "@PROJECT_VERSION@" "${CDR_VERSION}" _cfg "${_cfg}")
string(REPLACE "@CONFIG_MACHINE_ENDIANNESS@" "UCDR_LITTLE_ENDIANNESS" _cfg "${_cfg}")
file(WRITE ${GEN_DIR}/ucdr/config.h "${_cfg}")

set(XRCE_CLIENT_SOURCES
  src/c/core/session/stream/input_best_effort_stream.c
  src/c/core/session/stream/input_reliable_stream.c
  src/c/core/session/stream/output_best_effort_stream.c
  src/c/core/session/stream/output_reliable_stream.c
  src/c/core/session/stream/stream_storage.c
  src/c/core/session/stream/stream_id.c
  src/c/core/session/stream/seq_num.c
  src/c/core/session/session.c
  src/c/core/session/session_info.c
  src/c/core/session/submessage.c
  src/c/core/session/object_id.c
  src/c/core/serialization/xrce_types.c
  src/c/core/serialization/xrce_header.c
  src/c/core/serialization/xrce_subheader.c
  src/c/util/ping.c
  src/c/core/session/common_create_entities.c
  src/c/core/session/create_entities_ref.c
  src/c/core/session/create_entities_xml.c
  src/c/core/session/create_entities_bin.c
  src/c/core/session/read_access.c
  src/c/core/session/write_access.c
  src/c/profile/transport/custom/custom_transport.c
  src/c/profile/transport/stream_framing/stream_framing_protocol.c)
set(CDR_SOURCES
  src/c/common.c
  src/c/types/array.c
  src/c/types/basic.c
  src/c/types/sequence.c
  src/c/types/string.c)
set(XRCE_CLIENT_ABS "")
foreach(s ${XRCE_CLIENT_SOURCES})
  list(APPEND XRCE_CLIENT_ABS ${XRCE_CLIENT_ROOT}/${s})
endforeach()
set(CDR_ABS "")
foreach(s ${CDR_SOURCES})
  list(APPEND CDR_ABS ${MICRO_CDR_ROOT}/${s})
endforeach()

target_sources(app PRIVATE
  src/zephyr_core.cpp src/uart_link.cpp src/pins.cpp src/lidar_uart.cpp
  src/lino_xrce_zephyr_transport.cpp
  ${APP_SOURCES} ${LIB_SOURCES} ${TOOL_SOURCES} ${DEP_SOURCES}
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/lino_xrce_msgs.c
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/lino_xrce_session.c
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/lino_xrce_compat.cpp
  ${XRCE_CLIENT_ABS} ${CDR_ABS})
if(NOT DEFINED FW_GIT_REV)
  set(FW_GIT_REV "unknown")
endif()
string(TIMESTAMP FW_BUILD_DATE "%Y-%m-%d" UTC)
target_compile_definitions(app PRIVATE
  LINO_ZEPHYR=1
  LINO_XRCE_NATIVE
  ARDUINO=10819
  CONFIG_PATH="${LINO_HEADER}"
  FW_GIT_REV="${FW_GIT_REV}"
  FW_BUILD_DATE="${FW_BUILD_DATE}"
  FW_ROS_DISTRO="native"
  # rcutils headers ask for C11 Annex K; picolibc + Zephyr 4.4 cannot provide it.
  __STDC_WANT_LIB_EXT1__=0)
# A diagnostic image (LINO_EXTRA_CMAKE=-DLINO_MCU_STATS=1 for build.sh): /mcu_stats at 1 Hz.
if(LINO_MCU_STATS)
  target_compile_definitions(app PRIVATE LINO_MCU_STATS=1)
endif()
# firmware/include first, so its config.h (which includes CONFIG_PATH) is the one found.
# The generated config.h dir comes first so uxr/client/config.h and
# ucdr/config.h resolve to the generated ones, not a stale copy in a source tree.
target_include_directories(app PRIVATE
  ${GEN_DIR}
  ${FIRMWARE_ROOT}/include ${FIRMWARE_ROOT}/src shim src ${LIB_DIRS} ${DEP_INCLUDES}
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/compat
  ${FIRMWARE_ROOT}/common/lib/lino_xrce
  ${XRCE_CLIENT_ROOT}/include ${MICRO_CDR_ROOT}/include)
# Third-party Arduino libraries and the shared firmware are not written for
# -Wdouble-promotion and friends; their warnings are not this target's to fix.
target_compile_options(app PRIVATE -Wno-double-promotion -Wno-unused-parameter)
