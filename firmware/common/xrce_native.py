"""PlatformIO pre-script: build Micro-XRCE-DDS-Client + Micro-CDR natively.

Replaces micro_ros_platformio. Reads the pinned SHAs from
firmware/xrce_pins.env, fetches the two repos into
firmware/.pio/xrce-native-src/ (once per SHA), generates
uxr/client/config.h for a custom-transport-only client
(UCLIENT_PROFILE_CUSTOM_TRANSPORT=1, UCLIENT_PROFILE_DISCOVERY=0,
UCLIENT_PROFILE_STREAM_FRAMING=1, MTU 1024), compiles the client + CDR
sources with the platform's own C compiler into static archives, and
links them. No rcl / rclc / rmw / rosidl anywhere.

    pio run -d firmware -e pico2   # one binary per board, distro-independent
"""
import os
import re
import shlex
import subprocess
import sys

Import("env")  # noqa: F821

PROJECT_DIR = env["PROJECT_DIR"]  # firmware/
REPO_ROOT = os.path.dirname(PROJECT_DIR)
PINS = os.path.join(REPO_ROOT, "firmware", "xrce_pins.env")
SRC_ROOT = os.path.join(PROJECT_DIR, ".pio", "xrce-native-src")
BUILD_ROOT = os.path.join(PROJECT_DIR, ".pio", "xrce-native-build", env["PIOENV"])


def _pins():
    pins = {}
    with open(PINS) as fh:
        for line in fh:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                pins[k.strip()] = v.strip()
    return pins


def _run(cmd, cwd=None):
    print(f"[xrce-native] $ {' '.join(cmd)}")
    subprocess.run(cmd, cwd=cwd, check=True)


def _fetch(repo, ref, dest):
    if os.path.isdir(os.path.join(dest, ".git")):
        try:
            head = subprocess.run(["git", "-C", dest, "rev-parse", "HEAD"],
                                  capture_output=True, text=True).stdout.strip()
            if head.startswith(ref):
                return
        except Exception:
            pass
    if os.path.isdir(dest):
        subprocess.run(["rm", "-rf", dest])
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    # Full clone: a short SHA is not a fetchable ref, and the pinned SHA
    # is no longer upstream HEAD.
    _run(["git", "clone", "-q", repo, dest])
    _run(["git", "-C", dest, "checkout", "-q", ref])


def _version(client_dir):
    with open(os.path.join(client_dir, "CMakeLists.txt")) as fh:
        m = re.search(r'project\(microxrcedds_client VERSION "([0-9.]+)"', fh.read())
    return m.group(1) if m else "3.0.2"


def _generate_config(client_dir):
    version = _version(client_dir)
    major, minor, patch = (version.split(".") + ["0", "0", "0"])[:3]
    text = open(os.path.join(client_dir, "include", "uxr", "client", "config.h.in")).read()
    text = text.replace("@PROJECT_VERSION_MAJOR@", major)
    text = text.replace("@PROJECT_VERSION_MINOR@", minor)
    text = text.replace("@PROJECT_VERSION_PATCH@", patch)
    text = text.replace("@PROJECT_VERSION@", version)
    text = text.replace("@UCLIENT_MAX_OUTPUT_BEST_EFFORT_STREAMS@", "1")
    text = text.replace("@UCLIENT_MAX_OUTPUT_RELIABLE_STREAMS@", "1")
    text = text.replace("@UCLIENT_MAX_INPUT_BEST_EFFORT_STREAMS@", "1")
    text = text.replace("@UCLIENT_MAX_INPUT_RELIABLE_STREAMS@", "1")
    text = text.replace("@UCLIENT_MAX_SESSION_CONNECTION_ATTEMPTS@", "10")
    text = text.replace("@UCLIENT_MIN_SESSION_CONNECTION_INTERVAL@", "1000")
    text = text.replace("@UCLIENT_MIN_HEARTBEAT_TIME_INTERVAL@", "100")
    text = text.replace("@UCLIENT_CUSTOM_TRANSPORT_MTU@", "1024")
    text = text.replace("@UCLIENT_UDP_TRANSPORT_MTU@", "512")
    text = text.replace("@UCLIENT_TCP_TRANSPORT_MTU@", "512")
    text = text.replace("@UCLIENT_SERIAL_TRANSPORT_MTU@", "512")
    text = text.replace("@UCLIENT_SHARED_MEMORY_MAX_ENTITIES@", "4")
    text = text.replace("@UCLIENT_SHARED_MEMORY_STATIC_MEM_SIZE@", "10")
    text = text.replace("@UCLIENT_HARD_LIVELINESS_CHECK_TIMEOUT@", "10000")
    # #cmakedefine X -> #define X only for the profiles we build.
    def _cmakedefine(m):
        return f"#define {m.group(1)}" if m.group(1) in (
            "UCLIENT_PROFILE_CUSTOM_TRANSPORT", "UCLIENT_PROFILE_STREAM_FRAMING",
            "UCLIENT_TWEAK_XRCE_WRITE_LIMIT") else f"/* #undef {m.group(1)} */"
    text = re.sub(r"#cmakedefine (\w+)", _cmakedefine, text)
    out = os.path.join(client_dir, "include", "uxr", "client", "config.h")
    if not os.path.isfile(out) or open(out).read() != text:
        with open(out, "w") as fh:
            fh.write(text)
    print(f"[xrce-native] config.h generated (custom transport, MTU 1024)")


def _generate_cdr_config(cdr_dir):
    with open(os.path.join(cdr_dir, "CMakeLists.txt")) as fh:
        m = re.search(r'project\(microcdr VERSION "([0-9.]+)"', fh.read())
    version = m.group(1) if m else "2.0.2"
    major, minor, patch = (version.split(".") + ["0", "0", "0"])[:3]
    text = open(os.path.join(cdr_dir, "include", "ucdr", "config.h.in")).read()
    text = text.replace("@PROJECT_VERSION_MAJOR@", major)
    text = text.replace("@PROJECT_VERSION_MINOR@", minor)
    text = text.replace("@PROJECT_VERSION_PATCH@", patch)
    text = text.replace("@PROJECT_VERSION@", version)
    text = text.replace("@CONFIG_MACHINE_ENDIANNESS@", "UCDR_LITTLE_ENDIANNESS")
    out = os.path.join(cdr_dir, "include", "ucdr", "config.h")
    if not os.path.isfile(out) or open(out).read() != text:
        with open(out, "w") as fh:
            fh.write(text)


CLIENT_SOURCES = [
    "src/c/core/session/stream/input_best_effort_stream.c",
    "src/c/core/session/stream/input_reliable_stream.c",
    "src/c/core/session/stream/output_best_effort_stream.c",
    "src/c/core/session/stream/output_reliable_stream.c",
    "src/c/core/session/stream/stream_storage.c",
    "src/c/core/session/stream/stream_id.c",
    "src/c/core/session/stream/seq_num.c",
    "src/c/core/session/session.c",
    "src/c/core/session/session_info.c",
    "src/c/core/session/submessage.c",
    "src/c/core/session/object_id.c",
    "src/c/core/serialization/xrce_types.c",
    "src/c/core/serialization/xrce_header.c",
    "src/c/core/serialization/xrce_subheader.c",
    # src/c/util/time.c excluded on boards: it uses clock_gettime, which
    # newlib-nano lacks. lino_xrce_compat.cpp provides Arduino
    # uxr_millis()/uxr_nanos() instead.
    "src/c/util/ping.c",
    "src/c/core/session/common_create_entities.c",
    "src/c/core/session/create_entities_ref.c",
    "src/c/core/session/create_entities_xml.c",
    "src/c/core/session/create_entities_bin.c",
    "src/c/core/session/read_access.c",
    "src/c/core/session/write_access.c",
    "src/c/profile/transport/custom/custom_transport.c",
    "src/c/profile/transport/stream_framing/stream_framing_protocol.c",
]
CDR_SOURCES = [
    "src/c/common.c",
    "src/c/types/array.c",
    "src/c/types/basic.c",
    "src/c/types/sequence.c",
    "src/c/types/string.c",
]


def _toolchain():
    """Resolve the platform C compiler. Pre-scripts run before the platform
    builder sets CC, so map PIOENV -> toolchain triple and find it in the
    PlatformIO packages dir."""
    pioenv = env["PIOENV"]
    if pioenv.startswith("esp32s3"):
        # -mlongcalls: Xtensa call8 range is limited; the platform compiles
        # firmware objects with it, and without it the linker reports
        # "dangerous relocation: call8: call target out of range".
        triple, extra = "xtensa-esp32s3-elf", ["-mlongcalls"]
    elif pioenv.startswith("esp32"):
        triple, extra = "xtensa-esp32-elf", ["-mlongcalls"]
    elif pioenv.startswith(("pico2", "pico2w")):
        triple, extra = "arm-none-eabi", ["-mcpu=cortex-m33", "-mthumb"]
    else:  # pico, picow
        triple, extra = "arm-none-eabi", ["-mcpu=cortex-m0plus", "-mthumb"]
    pkgs = env.get("PLATFORMIO_PACKAGES_DIR") or os.path.expanduser("~/.platformio/packages")
    for pkg in sorted(os.listdir(pkgs)) if os.path.isdir(pkgs) else []:
        for name in (f"{triple}-gcc", f"{triple}-ar"):
            pass
        cand = os.path.join(pkgs, pkg, "bin", f"{triple}-gcc")
        if os.path.isfile(cand):
            return cand, os.path.join(pkgs, pkg, "bin", f"{triple}-ar"), extra
    return f"{triple}-gcc", f"{triple}-ar", extra


def _compile_archive(cc, ar, extra_flags, sources, root, includes, out_archive):
    os.makedirs(BUILD_ROOT, exist_ok=True)
    objs = []
    for src in sources:
        obj = os.path.join(BUILD_ROOT, src.replace("/", "_") + ".o")
        objs.append(obj)
        if not os.path.isfile(obj) or os.path.getmtime(obj) < os.path.getmtime(os.path.join(root, src)):
            cmd = [cc, "-std=c99", "-O2"] + extra_flags + ["-c", os.path.join(root, src), "-o", obj]
            for inc in includes:
                cmd += ["-I", inc]
            _run(cmd)
    # `ar r` never deletes stale members (e.g. a source dropped from the
    # list), so rebuild the archive from scratch.
    if os.path.isfile(out_archive):
        os.remove(out_archive)
    _run([ar, "rcs", out_archive] + objs)
    return out_archive


def main():
    pins = _pins()
    client_dir = os.path.join(SRC_ROOT, "xrce-client")
    cdr_dir = os.path.join(SRC_ROOT, "micro-cdr")
    _fetch(pins["UXRCE_CLIENT_REPO"], pins["UXRCE_CLIENT_REF"], client_dir)
    _fetch(pins["MICRO_CDR_REPO"], pins["MICRO_CDR_REF"], cdr_dir)
    _generate_config(client_dir)
    _generate_cdr_config(cdr_dir)
    cc, ar, extra_flags = _toolchain()
    includes = [os.path.join(client_dir, "include"), os.path.join(cdr_dir, "include")]
    _compile_archive(cc, ar, extra_flags, CLIENT_SOURCES, client_dir, includes,
                     os.path.join(BUILD_ROOT, "libmicroxrcedds_client.a"))
    _compile_archive(cc, ar, extra_flags, CDR_SOURCES, cdr_dir, includes,
                     os.path.join(BUILD_ROOT, "libmicrocdr.a"))
    env.Append(
        CPPPATH=[os.path.join(client_dir, "include"), os.path.join(cdr_dir, "include"),
                 os.path.join(PROJECT_DIR, "common", "lib", "lino_xrce"),
                 os.path.join(PROJECT_DIR, "common", "lib", "lino_xrce", "compat")],
        CPPDEFINES=[("LINO_XRCE_NATIVE", None)],
        LIBPATH=[BUILD_ROOT],
        LIBS=["microxrcedds_client", "microcdr"],
    )
    print(f"[xrce-native] client {pins['UXRCE_CLIENT_REF']} + cdr {pins['MICRO_CDR_REF']} linked")


try:
    main()
except Exception as exc:  # never leave a half-built env looking usable
    print(f"[xrce-native] FAILED: {exc}", file=sys.stderr)
    raise
