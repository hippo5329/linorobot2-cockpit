#!/usr/bin/env python3
"""Prepare the micro-ROS Zephyr module's sources for a Lyrical build.

    microros_lyrical.py <module>/modules/libmicroros [<this script's path in the build>]

micro_ros_zephyr_module has branches up to kilted and none for lyrical, while the
board's agent must be the one in the lyrical image: micro-ROS is fixed at link time
and a jazzy client never holds a session with a lyrical agent. The PlatformIO
builds get lyrical from micro_ros_platformio (repositories.py / library_builder.py);
this applies the same choices to the Zephyr module's libmicroros.mk:

  * every repository on its `lyrical` branch, except rclc (`rolling`: ros2/rclc has
    no lyrical branch) and micro-CDR / Micro-XRCE-DDS-Client (`ros2`, as for jazzy);
  * the packages micro_ros_platformio ignores for lyrical get a COLCON_IGNORE;
  * colcon.meta adds RCUTILS_NO_PROCESS_SUPPORT (Zephyr has no fork);
  * the source patches micro_ros_platformio's patch_mcu_sources() applies, run after
    the clone and before colcon (this script, called again by the makefile with
    --patch-sources <src>).

Idempotent: a second run changes nothing.
"""
import os
import re
import sys

IGNORE = ["test_tracetools", "rcl_logging_spdlog", "rcl_logging_implementation",
          "rcl_yaml_param_parser", "rclc_examples", "lttngpy", "rmw_security_common",
          "rosidl_buffer_py", "test_rmw_implementation", "rosidl_buffer_backend_registry",
          "tracetools_launch_examples"]
BRANCH = {"rclc": "rolling"}           # repo dir -> branch where it is not `<distro>`
MARK = "# lino: lyrical sources"


def _rw(path, fn):
    if not os.path.exists(path):
        return False
    with open(path) as f:
        old = f.read()
    new = fn(old)
    if new != old:
        with open(path, "w") as f:
            f.write(new)
        return True
    return False


def patch_makefile(libmicroros, me=None, distro="lyrical"):
    """`me`: this script's path as the makefile will see it (the build container's)."""
    mk = os.path.join(libmicroros, "libmicroros.mk")
    me = me or os.path.abspath(__file__)

    def edit(s):
        if MARK in s:
            return s

        def branch(m):
            d = m.group(2)
            return f"git clone -b {BRANCH.get(d, distro)} {m.group(1)} src/{d};"
        s = re.sub(r"git clone -b jazzy (\S+) src/(\S+);", branch, s)
        # After the source clone's last `touch`, before colcon: ignore list and patches.
        dev = "touch src/ament_cmake_ros/rmw_test_fixture/COLCON_IGNORE;"
        i = s.index(dev) + len(dev)
        s = s[:i] + f" \\\n\tpython3 {me} --patch-dev $(COMPONENT_PATH)/micro_ros_dev/src;" + s[i:]
        last = s.rindex("touch src/rcl_interfaces/test_msgs/COLCON_IGNORE;")
        end = last + len("touch src/rcl_interfaces/test_msgs/COLCON_IGNORE;")
        hook = f" \\\n\tpython3 {me} --patch-sources $(UROS_DIR)/src; {MARK}"
        return s[:end] + hook + s[end:]
    meta = _rw(os.path.join(libmicroros, "colcon.meta"), _meta)
    return _rw(mk, edit) or meta


def _meta(c):
    """Lyrical's rcutils compiles process.c (fork/execvp) unless told not to. newlib
    declares fork as a stub, which is why the PlatformIO builds never needed this;
    Zephyr's POSIX layer has no fork at all."""
    if "RCUTILS_NO_PROCESS_SUPPORT" in c:
        return c
    return c.replace('"-DRCUTILS_NO_THREAD_SUPPORT=ON",',
                     '"-DRCUTILS_NO_THREAD_SUPPORT=ON",\n                "-DRCUTILS_NO_PROCESS_SUPPORT=ON",', 1)


AMENT_TARGET_DEPENDENCIES = """
# Compatibility ament_target_dependencies macro for micro-ROS
macro(ament_target_dependencies target)
  cmake_parse_arguments(_ARG "SYSTEM;INTERFACE;PUBLIC;PRIVATE" "" "" ${ARGN})
  set(_dependencies ${_ARG_UNPARSED_ARGUMENTS})
  foreach(_dep ${_dependencies})
    find_package(${_dep} QUIET)
    if(TARGET ${_dep})
      if(_ARG_INTERFACE)
        target_link_libraries(${target} INTERFACE ${_dep})
      elseif(_ARG_PUBLIC)
        target_link_libraries(${target} PUBLIC ${_dep})
      else()
        target_link_libraries(${target} PRIVATE ${_dep})
      endif()
    elseif(TARGET ${_dep}::${_dep})
      if(_ARG_INTERFACE)
        target_link_libraries(${target} INTERFACE ${_dep}::${_dep})
      elseif(_ARG_PUBLIC)
        target_link_libraries(${target} PUBLIC ${_dep}::${_dep})
      else()
        target_link_libraries(${target} PRIVATE ${_dep}::${_dep})
      endif()
    endif()
    if(${_dep}_INCLUDE_DIRS)
      if(_ARG_INTERFACE)
        target_include_directories(${target} INTERFACE ${${_dep}_INCLUDE_DIRS})
      elseif(_ARG_PUBLIC)
        target_include_directories(${target} PUBLIC ${${_dep}_INCLUDE_DIRS})
      else()
        target_include_directories(${target} PRIVATE ${${_dep}_INCLUDE_DIRS})
      endif()
    endif()
    if(${_dep}_LIBRARIES)
      if(_ARG_INTERFACE)
        target_link_libraries(${target} INTERFACE ${${_dep}_LIBRARIES})
      elseif(_ARG_PUBLIC)
        target_link_libraries(${target} PUBLIC ${${_dep}_LIBRARIES})
      else()
        target_link_libraries(${target} PRIVATE ${${_dep}_LIBRARIES})
      endif()
    endif()
  endforeach()
endmacro()
"""


def patch_dev(src):
    """micro_ros_platformio's patch_dev_sources(), for the host-side ament tools."""
    changed = []
    for p in ("rmw_test_fixture", "rmw_test_fixture_implementation", "domain_coordinator"):
        d = os.path.join(src, "ament_cmake_ros", p)
        if os.path.isdir(d) and not os.path.exists(os.path.join(d, "COLCON_IGNORE")):
            open(os.path.join(d, "COLCON_IGNORE"), "w").close()
            changed.append(f"ignore {p}")
    if _rw(os.path.join(src, "ament_cmake_ros", "ament_cmake_ros_core", "cmake", "ament_ros_defaults.cmake"),
           lambda c: c.replace("cxx_std_20", "cxx_std_17").replace("c_std_17", "c_std_11")):
        changed.append("ament_ros_defaults C++17/C11")
    if _rw(os.path.join(src, "ament_cmake", "ament_cmake_core", "cmake", "core", "all.cmake"),
           lambda c: c if "macro(ament_target_dependencies" in c else c + "\n" + AMENT_TARGET_DEPENDENCIES):
        changed.append("ament_target_dependencies macro")
    return changed


def patch_sources(src):
    changed = []
    for root, dirs, files in os.walk(src):
        if "package.xml" in files:
            name = re.search(r"<name>\s*([^<\s]+)", open(os.path.join(root, "package.xml")).read())
            if name and name.group(1) in IGNORE:
                open(os.path.join(root, "COLCON_IGNORE"), "a").close()
                changed.append(f"ignore {name.group(1)}")
            dirs[:] = []

    # 1. rcutils base64.c: no pthread_once without thread support.
    def base64(bc):
        if "RCUTILS_NO_THREAD_SUPPORT" in bc:
            return bc
        return bc.replace(
            "#ifdef _WIN32\nstatic INIT_ONCE base64_map_initialization_once = INIT_ONCE_STATIC_INIT;",
            "#if defined(RCUTILS_NO_THREAD_SUPPORT)\nstatic bool base64_map_initialized = false;\n"
            "#elif defined(_WIN32)\nstatic INIT_ONCE base64_map_initialization_once = INIT_ONCE_STATIC_INIT;"
        ).replace(
            "#else\n  pthread_once(&base64_map_initialization_once, initialize_base64_map);\n#endif",
            "#elif defined(RCUTILS_NO_THREAD_SUPPORT)\n  if (!base64_map_initialized) { initialize_base64_map(); "
            "base64_map_initialized = true; }\n#else\n  pthread_once(&base64_map_initialization_once, "
            "initialize_base64_map);\n#endif")
    if _rw(os.path.join(src, "rcutils", "src", "base64.c"), base64):
        changed.append("rcutils base64.c")

    # 2. rosidl_buffer: C++17 without ament_ros_cxx_standard, and no exceptions.
    for b in ("rosidl", "rosidl_core"):
        def cmake(s):
            out = []
            for line in s.splitlines(True):
                if "target_link_libraries" in line and ("ament_ros_cxx_standard" in line
                                                       or "PRIVATE )" in line or "PRIVATE  )" in line):
                    out.append("target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)\n")
                else:
                    out.append(line)
            return "".join(out)
        if _rw(os.path.join(src, b, "rosidl_buffer", "CMakeLists.txt"), cmake):
            changed.append(f"{b} rosidl_buffer CMakeLists")

        def hpp(h):
            h = h.replace("if constexpr (std::is_same_v<Allocator, std::allocator<T>>)",
                          "if (std::is_same<Allocator, std::allocator<T>>::value)")
            h = h.replace("std::is_same_v<Allocator, std::allocator<T>>",
                          "std::is_same<Allocator, std::allocator<T>>::value")
            if "__EXCEPTIONS" not in h:
                h = re.sub(
                    r"(?m)^([ \t]*throw\b[^;]+;)",
                    r"#if __EXCEPTIONS || defined(__cpp_exceptions)\n\1\n#endif",
                    h,
                )
                # to_vector(): with exceptions off, the guarded throw above is
                # compiled out and control would fall off the function's end;
                # an empty vector makes the C helpers report RET_ERROR instead.
                h = h.replace(
                    "compatible with this Buffer's allocator.\");\n#endif",
                    "compatible with this Buffer's allocator.\");\n"
                    "#else\n  return std::vector<T, Allocator>();\n#endif", 1)
            if "__cpp_rtti" not in h:
                h = h.replace(
                    "#include <typeinfo>",
                    "#if defined(__cpp_rtti) || defined(__GXX_RTTI) || defined(_CPPRTTI)\n"
                    "#include <typeinfo>\n#endif", 1)
                # as_cpu_impl() (upstream 0c473e1): dynamic_cast and typeid both
                # need RTTI, which the Zephyr build does not have. Without RTTI,
                # trust the impl's own backend-type string -- one static build,
                # one CPU implementation. Returning nullptr instead would leave
                # cpu_impl_ null and to_vector() falling off its end.
                h = h.replace(
                    "    if (auto * cpu = dynamic_cast<CpuBufferImpl<T, A> *>(impl)) {\n"
                    "      return cpu;\n"
                    "    }\n"
                    "    if (std::strcmp(typeid(*impl).name(), typeid(CpuBufferImpl<T, A>).name()) == 0) {\n"
                    "      return static_cast<CpuBufferImpl<T, A> *>(impl);\n"
                    "    }",
                    "#if defined(__cpp_rtti) || defined(__GXX_RTTI) || defined(_CPPRTTI)\n"
                    "    if (auto * cpu = dynamic_cast<CpuBufferImpl<T, A> *>(impl)) {\n"
                    "      return cpu;\n"
                    "    }\n"
                    "    if (std::strcmp(typeid(*impl).name(), typeid(CpuBufferImpl<T, A>).name()) == 0) {\n"
                    "      return static_cast<CpuBufferImpl<T, A> *>(impl);\n"
                    "    }\n"
                    "#else\n"
                    "    if (std::strcmp(impl->get_backend_type().c_str(), \"cpu\") == 0) {\n"
                    "      return static_cast<CpuBufferImpl<T, A> *>(impl);\n"
                    "    }\n"
                    "#endif", 1)
            return h
        if _rw(os.path.join(src, b, "rosidl_buffer", "include", "rosidl_buffer", "buffer.hpp"), hpp):
            changed.append(f"{b} rosidl_buffer buffer.hpp")

        # c_helpers.cpp (upstream 27c1d10) turns exceptions into return codes;
        # the Zephyr build runs -fno-exceptions, so its try/catch is compiled
        # out and the call made directly (anything that throws terminates here,
        # as it would anywhere else in this build).
        def chelpers(c):
            if "__cpp_exceptions" in c:
                return c
            t = ("  try {\n"
                 "    return function();\n"
                 "  } catch (const std::bad_alloc &) {\n"
                 "    return ROSIDL_BUFFER_RET_BAD_ALLOC;\n"
                 "  } catch (...) {\n"
                 "    return ROSIDL_BUFFER_RET_ERROR;\n"
                 "  }")
            if t not in c:
                return c
            return c.replace(t, "#if defined(__cpp_exceptions) || defined(__EXCEPTIONS)\n" + t +
                             "\n#else\n  return function();\n#endif")
        if _rw(os.path.join(src, b, "rosidl_buffer", "src", "c_helpers.cpp"), chelpers):
            changed.append(f"{b} rosidl_buffer c_helpers.cpp")

    # 3. rclc_lifecycle: lyrical's rcl_lifecycle_state_machine_init takes a clock.
    def lifecycle(c):
        if "lifecycle_clock" in c:
            return c
        t = ("  rcl_ret_t rcl_ret = rcl_lifecycle_state_machine_init(\n    state_machine,\n    node,\n"
             "    ROSIDL_GET_MSG_TYPE_SUPPORT(lifecycle_msgs, msg, TransitionEvent),")
        if t not in c:
            return c
        r = ("  static rcl_clock_t lifecycle_clock;\n  static bool lifecycle_clock_initialized = false;\n"
             "  if (!lifecycle_clock_initialized) {\n    rcl_ros_clock_init(&lifecycle_clock, allocator);\n"
             "    lifecycle_clock_initialized = true;\n  }\n\n"
             "  rcl_ret_t rcl_ret = rcl_lifecycle_state_machine_init(\n    state_machine,\n    node,\n"
             "    &lifecycle_clock,\n    ROSIDL_GET_MSG_TYPE_SUPPORT(lifecycle_msgs, msg, TransitionEvent),")
        return "#include <rcl/time.h>\n" + c.replace(t, r)
    if _rw(os.path.join(src, "rclc", "rclc_lifecycle", "src", "rclc_lifecycle", "rclc_lifecycle.c"), lifecycle):
        changed.append("rclc_lifecycle clock")

    # 4. rcutils fault_injection.c: a braced atomic initializer is valid everywhere.
    def fault(c):
        t = "#if defined(_WIN32) && !defined(__MINGW64__)"
        if t not in c:
            return c
        start = c.index(t)
        stale = "// The initializer must match the definition of _Atomic in"
        if stale in c[:start]:
            start = c.index(stale)
        end = c.index("#endif", c.index("= -1;", start)) + len("#endif")
        return c[:start] + "static atomic_int_least64_t g_rcutils_fault_injection_count = {-1};" + c[end:]
    if _rw(os.path.join(src, "rcutils", "src", "testing", "fault_injection.c"), fault):
        changed.append("rcutils fault_injection.c")

    # 5. rcutils logging.c: lyrical colours console output when the stream is a tty,
    # and Zephyr has no isatty (the only undefined symbol at the link). A build with
    # no filesystem has no tty either: report "not a tty", i.e. plain output.
    def tty(c):
        t = "# define IS_STREAM_A_TTY(stream) (isatty(fileno(stream)) != 0)"
        if t not in c or "RCUTILS_NO_FILESYSTEM)\n#  define IS_STREAM_A_TTY" in c:
            return c
        return c.replace(t, "# if defined(RCUTILS_NO_FILESYSTEM)\n#  define IS_STREAM_A_TTY(stream) (0)\n"
                            "# else\n#  define IS_STREAM_A_TTY(stream) (isatty(fileno(stream)) != 0)\n# endif")
    if _rw(os.path.join(src, "rcutils", "src", "logging.c"), tty):
        changed.append("rcutils logging.c isatty")
    return changed


def say(msg):
    # stderr: the module's CMake takes the clone step's STDOUT as its package list
    # (get_package_names), and anything printed there became an include path.
    print(msg, file=sys.stderr)


if __name__ == "__main__":
    args = sys.argv[1:]
    distro = "lyrical"
    if len(args) >= 2 and args[0] == "--distro":
        distro = args[1]
        args = args[2:]
    if len(args) == 2 and args[0] == "--patch-dev":
        for c in patch_dev(args[1]):
            say(f"{distro} dev: {c}")
    elif len(args) == 2 and args[0] == "--patch-sources":
        for c in patch_sources(args[1]):
            say(f"{distro}: {c}")
    elif len(args) in (1, 2):
        done = patch_makefile(*args[:2], distro=distro)
        say(f"{distro}: libmicroros.mk " + ("patched" if done else "already patched"))
    else:
        sys.exit(__doc__)
