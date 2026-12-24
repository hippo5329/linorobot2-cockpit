cmake_minimum_required(VERSION 3.16)
project(lino_xrce_native C CXX)

# Distro-independent Sim MCU: firmware/src/main.cpp + common/lib compiled
# with -DLINO_XRCE_NATIVE against lino_xrce (Micro-XRCE-DDS-Client +
# Micro-CDR only). No ament, rcl, rclc, rmw, rosidl or colcon.
#   cmake -S firmware/host/native -B build-native \
#     -DFIRMWARE_ROOT=$PWD/firmware -DLINO_HOST_HEADER=<gen header> \
#     -DLINO_LIBDEPS=<.pio/libdeps/<env>> \
#     -DMICROCDR_ROOT=<installed Micro-CDR prefix> \
#     -DMICROXRCE_CLIENT_ROOT=<Micro-XRCE-DDS-Client build dir>
if(NOT DEFINED FIRMWARE_ROOT OR NOT EXISTS ${FIRMWARE_ROOT}/src/main.cpp)
  message(FATAL_ERROR "FIRMWARE_ROOT must name the firmware tree")
endif()
if(NOT DEFINED LINO_HOST_HEADER OR NOT EXISTS ${LINO_HOST_HEADER})
  message(FATAL_ERROR "LINO_HOST_HEADER must name the header from gen_firmware_header.py --mcu host")
endif()
if(NOT DEFINED LINO_LIBDEPS OR NOT EXISTS ${LINO_LIBDEPS}/I2Cdevlib-Core/I2Cdev.cpp)
  message(FATAL_ERROR "LINO_LIBDEPS must be a platformio .pio/libdeps/<env> directory")
endif()
if(NOT DEFINED MICROCDR_ROOT OR NOT EXISTS ${MICROCDR_ROOT}/include/ucdr/microcdr.h)
  message(FATAL_ERROR "MICROCDR_ROOT must be an installed Micro-CDR prefix")
endif()
if(NOT DEFINED MICROXRCE_CLIENT_ROOT OR NOT EXISTS ${MICROXRCE_CLIENT_ROOT}/libmicroxrcedds_client.a)
  message(FATAL_ERROR "MICROXRCE_CLIENT_ROOT must be a Micro-XRCE-DDS-Client build dir")
endif()

file(GLOB LIB_SOURCES ${FIRMWARE_ROOT}/common/lib/*/*.cpp)
list(FILTER LIB_SOURCES EXCLUDE REGEX "uros_transport\\.cpp$")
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

file(GLOB APP_SOURCES ${FIRMWARE_ROOT}/src/*.cpp)
add_executable(sim_base_node
  ${FIRMWARE_ROOT}/host/app/host_main.cpp
  ${APP_SOURCES}
  ${LIB_SOURCES}
  ${TOOL_SOURCES}
  ${DEP_SOURCES}
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/lino_xrce_msgs.c
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/lino_xrce_session.c
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/lino_xrce_compat.cpp
)
set(FW_GIT_REV "unknown" CACHE STRING "7-character git revision")
string(TIMESTAMP FW_BUILD_DATE_NOW "%Y-%m-%d" UTC)
set(FW_BUILD_DATE "${FW_BUILD_DATE_NOW}" CACHE STRING "build date")
target_compile_definitions(sim_base_node PRIVATE
  ARDUINO=10819
  LINO_HOST
  LINO_XRCE_NATIVE
  CONFIG_PATH="${LINO_HOST_HEADER}"
  FW_GIT_REV="${FW_GIT_REV}"
  FW_BUILD_DATE="${FW_BUILD_DATE}"
  FW_ROS_DISTRO="native")
# The client headers live in the source tree, which may sit beside the
# build dir (build-xrce/ next to xrce-client/) or contain it
# (/opt/xrce-client/build inside /opt/xrce-client). Pick whichever exists.
if(EXISTS ${MICROXRCE_CLIENT_ROOT}/../include/uxr)
  set(XRCE_CLIENT_INCLUDE ${MICROXRCE_CLIENT_ROOT}/../include)
elseif(EXISTS ${MICROXRCE_CLIENT_ROOT}/../xrce-client/include/uxr)
  set(XRCE_CLIENT_INCLUDE ${MICROXRCE_CLIENT_ROOT}/../xrce-client/include)
else()
  set(XRCE_CLIENT_INCLUDE ${MICROXRCE_CLIENT_ROOT}/include)
endif()
target_include_directories(sim_base_node PRIVATE
  ${FIRMWARE_ROOT}/common/lib/lino_xrce/compat
  ${FIRMWARE_ROOT}/common/lib/lino_xrce
  ${FIRMWARE_ROOT}/include
  ${FIRMWARE_ROOT}/src
  ${FIRMWARE_ROOT}/host/shim
  ${LIB_DIRS}
  ${DEP_INCLUDES}
  ${MICROCDR_ROOT}/include
  ${XRCE_CLIENT_INCLUDE}
  ${MICROXRCE_CLIENT_ROOT}/include)
target_link_libraries(sim_base_node
  ${MICROXRCE_CLIENT_ROOT}/libmicroxrcedds_client.a
  ${MICROCDR_ROOT}/lib/libmicrocdr.a
  pthread)

install(TARGETS sim_base_node RUNTIME DESTINATION bin)
