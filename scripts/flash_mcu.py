#!/usr/bin/env python3
# ==============================================================================
# flash_mcu.py — Linorobot2 Intelligent Microcontroller Firmware Flasher
#
# Directives Compliance (AGENTS.md):
# - Strict process safety: targeted PID signaling, no broad pkill/killall (Directive 6).
# - Safe serial port release: stops micro_ros_agent, terminates conflicting port holders.
# - Port immunity: never touch ports 8000, 5173, 9090.
# - Multi-target support: Raspberry Pi Pico / Pico 2 (RP2040/RP2350), ESP32 / ESP32-S3.
# - Robust automatic recovery on flash failure:
#   1. Aggressive port re-release and permission validation.
#   2. RP2040/RP2350: 1200-baud CDC reset pulse to trigger ROM BOOTSEL mode.
#   3. RP2040/RP2350: Mounted UF2 bootloader drive auto-discovery and copy.
#   4. RP2040/RP2350: Unmounted block device detection & temporary auto-mount.
#   5. RP2040/RP2350: Direct picotool discovery (system & PlatformIO toolchains).
#   6. ESP32: Fallback baudrate and manual bootloader mode guidance.
# - Build and flash are ALWAYS separate steps. `pio run -t upload` is never used:
#   PlatformIO only ever compiles here, and every write to the board goes through
#   esptool (ESP32) or picotool (RP2040/RP2350). The two halves normally run on
#   different steps -- `pio run` builds, this script writes the board.
# - Inviolable stopping invariant: If flashing fails, HALT immediately with exit 1.
#   Never proceed to bringup or ROS 2 execution with un-flashed or corrupted firmware.
# ==============================================================================

import hashlib
import json
import tempfile
import argparse
import glob
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
from typing import Optional, List

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
import mcu_identity  # noqa: E402


def log(msg: str):
    print(f"[flash_mcu] {msg}", flush=True)


# Absolute time by which the whole flash attempt (all recovery stages) must end.
# Without it the recovery chain can outlive the caller's own timeout, which kills
# the flasher mid-stage and loses the diagnosis.
_deadline: Optional[float] = None


def set_deadline(total_timeout: int):
    global _deadline
    _deadline = time.monotonic() + total_timeout if total_timeout > 0 else None


def time_left() -> Optional[float]:
    if _deadline is None:
        return None
    return _deadline - time.monotonic()


def out_of_time(stage: str) -> bool:
    left = time_left()
    if left is not None and left <= 0:
        log(f"⏱ Out of time before {stage}; stopping recovery here.")
        return True
    return False


def terminate_group(proc: subprocess.Popen):
    """SIGTERM then SIGKILL the process group started for one flashing tool.

    Targeted at a process group this script created itself (Directive 6) — it is
    never a name-matched kill. Killing only the direct child leaves picotool or
    esptool holding the serial port and the stdout pipe, which is exactly what
    makes a stalled upload look like a hang to the caller.
    """
    try:
        pgid = os.getpgid(proc.pid)
    except Exception:
        pgid = None
    for sig in (signal.SIGTERM, signal.SIGKILL):
        try:
            if pgid is not None:
                os.killpg(pgid, sig)
            else:
                proc.send_signal(sig)
        except ProcessLookupError:
            return
        except Exception:
            pass
        try:
            proc.wait(timeout=3)
            return
        except subprocess.TimeoutExpired:
            continue


# How long the 1200-baud touch waits for a serial port that a reset took away.
PORT_RETURN_WAIT_S = 15.0


def run_tool(cmd: List[str], timeout: int, echo: bool = True, prefix: str = "    | ",
             watch=None) -> subprocess.CompletedProcess:
    """Run a flashing tool, streaming its output live and never hanging.

    Output is echoed as it arrives instead of being captured, so a slow upload
    shows progress rather than silence, and a timeout returns 124 with whatever
    the tool managed to say. stderr is folded into stdout; callers that inspect
    .stderr still work because it is set to an empty string.
    """
    if timeout is not None and timeout > 0:
        left = time_left()
        if left is not None:
            timeout = max(5, int(min(timeout, left)))
    try:
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, bufsize=1, start_new_session=True)
    except FileNotFoundError as exc:
        log(f"❌ Command not found: {cmd[0]} ({exc})")
        return subprocess.CompletedProcess(cmd, 127, "", str(exc))

    lines: List[str] = []
    stopped = []          # why `watch` stopped the tool, if it did

    def pump():
        try:
            for line in proc.stdout:
                lines.append(line)
                if echo:
                    sys.stdout.write(prefix + line)
                    sys.stdout.flush()
                # `watch` sees each line as it arrives and may stop the tool
                # before it gets further -- before esptool writes, say.
                if watch and not stopped:
                    why = watch(line)
                    if why:
                        stopped.append(why)
                        terminate_group(proc)
        except Exception:
            pass

    reader = threading.Thread(target=pump, daemon=True)
    reader.start()

    timed_out = False
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        timed_out = True
        log(f"⏱ '{os.path.basename(cmd[0])}' exceeded {timeout}s — terminating its process group.")
        terminate_group(proc)
    reader.join(timeout=3)
    try:
        proc.stdout.close()
    except Exception:
        pass

    rc = 124 if timed_out else (proc.returncode if proc.returncode is not None else 1)
    if stopped:
        log(stopped[0])
        rc = 3
    return subprocess.CompletedProcess(cmd, rc, "".join(lines), "")


def is_pico_family(env: str) -> bool:
    env_lower = (env or "").lower()
    # xrp: the SparkFun XRP Controller, an RP2350B -- picotool, not esptool.
    return any(k in env_lower for k in ("pico", "rp2040", "rp2350", "rpipico", "xrp"))


def has_radio(env: str) -> bool:
    """A board that can be a Wi-Fi robot: the ESP32 family, and the RP2 W builds
    (picow, pico2w and the XRP's RM2). The plain pico/pico2 envs are built from
    board rpipico/rpipico2, which do NOT define -D PICO_CYW43_SUPPORTED, so they
    carry no radio and no Wi-Fi / syslog / OTA code at all. A Wi-Fi robot needs
    its network keys and an OTA password before it leaves the cable -- the
    password also guards the tool's network terminal and lino-tool (2026-10-12)."""
    e = (env or "").lower()
    return is_esp_family(e) or e.startswith(("picow", "pico2w", "xrp"))


def is_esp_family(env: str) -> bool:
    env_lower = (env or "").lower()
    return any(k in env_lower for k in ("esp32", "esp32s3", "espressif", "gendrv"))


def is_unoq_family(env: str) -> bool:
    """The Arduino UNO Q's STM32U585: written over SWD by scripts/unoq_swd.py."""
    return mcu_identity.env_family(env) == "unoq"


def detect_wifi_address(uid: str, params_path: str, timeout: float = 30.0) -> str:
    """The address a Wi-Fi robot takes at its first boot after a USB flash: asked for
    by uid (a broadcast ping every 2 s) until the board has joined its network and
    answers. This is the robot's default OTA address, the one Config Studio shows.
    "" if it has not answered within `timeout` (it is then learned from its first
    answer later)."""
    try:
        import cockpit_paths
        import mcu_env
        import wifi_boards
        env = mcu_env.env_from_config(os.path.abspath(params_path), cockpit_paths.secrets_path())
        ping_port = int(env.get("ping_port") or wifi_boards.PING_PORT)
    except Exception:
        return ""
    log(f"waiting for board uid={uid} to join Wi-Fi (up to {int(timeout)} s)...")
    deadline = time.time() + timeout
    while time.time() < deadline:
        found = wifi_boards.ping(None, ping_port, timeout=2.0)
        if uid.upper() in found:
            return found[uid.upper()].get("ip") or ""
    return ""


def params_wifi_transport(params_path: Optional[str]) -> bool:
    """Does this robot config put micro-ROS on Wi-Fi (udp4)? Only an ESP32/ESP32-S3
    can: the RP2 boards are serial-only, with the radio off."""
    if not params_path or not os.path.isfile(params_path):
        return False
    try:
        sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
        import mcu_env
        tgt = mcu_env.load_yaml(params_path).get("base_controller") or {}
        return mcu_env.transport_is_wifi(tgt.get("transport"))
    except Exception:
        return False


def image_takes_env_over_air(prebuilt_dir: Optional[str]) -> bool:
    """Can the image about to be installed receive an env over the air? A release
    profile says so in its manifest; a local build is this tree, and this tree's
    ota.cpp points the filesystem command at the env partition. An image that
    cannot must never be sent over the air: on the retagged partition table it does
    not even find the env, and only a USB flash brings that board back."""
    if prebuilt_dir:
        try:
            with open(os.path.join(prebuilt_dir, "manifest.json")) as fh:
                return bool(json.load(fh).get("envota"))
        except Exception:
            return False
    try:
        with open(os.path.join(REPO_ROOT, "firmware", "common", "lib", "wifi", "ota.cpp")) as fh:
            return 'setPartitionLabel("env")' in fh.read()
    except OSError:
        return False


PORT_RETURN_S = float(os.environ.get("LINO_PORT_RETURN_S", "15"))


def wait_for_stamped_port(args, timeout: float = None, poll: float = 0.25) -> bool:
    """When args.port is absent but this port's stamp records a board flashed through it,
    wait up to `timeout` s for the port to come back. True when the port is there."""
    if os.path.exists(args.port):
        return True
    if not stamp_for(args.env, args.port):
        return False
    timeout = PORT_RETURN_S if timeout is None else timeout
    log(f"⏳ {args.port} is absent, but a board was flashed through it: waiting up to "
        f"{timeout:.0f} s for it to come back before going over the air")
    end = time.time() + timeout
    while time.time() < end:
        if os.path.exists(args.port):
            log(f"   {args.port} is back")
            return True
        time.sleep(poll)
    return False


def flash_over_air(args, prebuilt_dir: Optional[str], build_dir: str) -> int:
    """Write a Wi-Fi robot that is not on USB, over ArduinoOTA.

    A full flash (--env-only / --app-only excepted) writes the env block FIRST and the
    application second, each confirmed by the board's own banner on syslog. The order
    is the fix for the 2026-12-21 TS100 stranding (P0): a prebuilt image carries no
    Wi-Fi credentials, so an app written before the env rebooted a board with a blank
    env straight off the network -- reachable only with a USB cable. Env-first means
    the board is back on Wi-Fi, under its new keys, before the application it has to
    survive is touched; and a board whose running image cannot take an env over the
    air is refused BEFORE anything is written, with the one recovery that always
    works -- a single USB flash.

    The board is found by the robot, not by an address: the robot's name gives the
    board's uid (recorded at its USB flash, wifi_boards.remember_robot) and the uid
    gives the address it last sent a banner from. Nothing is written to a board
    that has not identified itself as that uid -- the over-the-air twin of the
    [WRONG BOARD] guard on USB.
    """
    sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
    import mcu_env
    import mcu_probe
    import ota_upload
    import wifi_boards
    import cockpit_paths

    if not args.params:
        log("❌ [OTA] a flash over the air needs the robot config (--params): the robot's "
            "name is what finds its board, and its secrets are its OTA password.")
        return 1
    params_path = os.path.abspath(args.params)
    params = mcu_env.load_yaml(params_path)
    robot = mcu_env.robot_name_of(params, params_path)
    try:
        env_vals = mcu_env.env_from_config(params_path, cockpit_paths.secrets_path())
    except SystemExit as exc:
        log(f"❌ [OTA] could not read the robot's env: {exc}")
        return 1
    syslog_port = int(env_vals.get("syslog_port") or wifi_boards.syslog_port())
    ota_port = int(env_vals.get("ota_port") or 3232)
    ping_port = int(env_vals.get("ping_port") or wifi_boards.PING_PORT)
    password = str(env_vals.get("ota_password") or "")

    log("==================================================================")
    log(f"📡 Over the air: '{robot}' ({args.env}) is not on USB ({args.port} absent)"
        if not getattr(args, "ota", False) else f"📡 Over the air: '{robot}' ({args.env}), --ota")
    log("==================================================================")
    uid, entry = wifi_boards.find_robot_board(
        robot, port=syslog_port, ping_port=ping_port,
        mdns_name=mcu_env.robot_mdns_name(params, params_path),
        pinned_ip=mcu_env.robot_ip_for(params))
    if not uid:
        log(f"❌ [NO BOARD] this computer has never flashed '{robot}' over USB, so it does not "
            f"know which board is that robot. Plug the board in and flash it once; after "
            f"that it can leave the cable.")
        return 1
    if not entry:
        heard = wifi_boards.heard_boards()
        log(f"❌ [NO BOARD] '{robot}' (board uid={uid}) is not on USB and has not been heard "
            f"on Wi-Fi: no answer to a ping (UDP {ping_port}) and no banner on syslog "
            f"(UDP {syslog_port}) in the last {wifi_boards.FRESH_S} s. Is it powered, and on the network its env names?")
        for u, e in sorted(heard.items()):
            log(f"   heard: uid={u} at {e.get('ip')} running {e.get('git')} ({e.get('app')})")
        return 1
    ip = entry["ip"]
    # Built only once the board is found: building it gives a robot its OTA password
    # when it has none, which belongs to its USB flash -- a robot never flashed here
    # was being given one by a failed attempt over the air.
    env_bin = resolve_env_bin(args, prebuilt_dir)
    log(f"board uid={uid} at {ip}: running {entry.get('git')} {entry.get('distro') or ''} "
        f"app={entry.get('app')}, heard {int(time.time() - float(entry.get('seen') or 0))} s ago")

    if args.env_only and getattr(args, "app_only", False):
        log("❌ [OTA] --env-only and --app-only contradict each other; nothing was written.")
        return 1
    write_app = not args.env_only
    write_env = bool(env_bin) and not getattr(args, "app_only", False)
    if not write_app and not write_env:
        log("❌ [OTA] --env-only was asked, but no env block could be built or "
            "resolved; nothing was written.")
        return 1
    if not write_env and not getattr(args, "app_only", False):
        # The env could not be resolved or built, and this is no explicit --app-only:
        # writing the app alone is the app-first flash that stranded the TS100 --
        # a prebuilt image carries no Wi-Fi credentials, so a board whose env is
        # blank would reboot straight off the network. Refuse, write nothing.
        log("❌ [OTA] no env block could be built or resolved, and the application is "
            "not written without it: a prebuilt image carries no Wi-Fi credentials, so "
            "an app alone would reboot a board whose env is blank straight off the "
            "network (the 2026-12-21 TS100 stranding). Fix the env build, pass "
            "--env-bin, or flash the board once over USB.")
        return 1

    def _progress(what):
        last = [-1]

        def show(done, total):
            pct = done * 100 // total
            if pct >= last[0] + 10 or done == total:
                last[0] = pct
                log(f"   {what}: {pct}% ({done}/{total} bytes)")
        return show

    # Everything the application write needs, checked BEFORE the env goes: a refusal
    # after the env is already in place would leave the flash half-done for nothing.
    image = None
    want_git = None
    if write_app:
        image = os.path.join(build_dir, "firmware.bin")
        if not os.path.isfile(image):
            log(f"❌ [OTA] no application image at {image}.")
            return 1
        if not image_takes_env_over_air(prebuilt_dir):
            log("❌ [OTA] this image cannot take an env over the air (it predates that "
                "change), so installing it over the air would strand the board's env. "
                "Flash it over USB, or use a newer image.")
            return 1
        # The image's own manifest names its commit: a prebuilt profile, or a --build-dir that
        # holds one (a staged release). Without either the tree's revision is the answer --
        # never "unknown", which no board reports (an OTA waited 120 s on it).
        manifest_dir = prebuilt_dir or (build_dir if os.path.isfile(os.path.join(build_dir, "manifest.json")) else None)
        want_git = mcu_probe.local_build(args.env, manifest_dir).get("git")

    # The env goes first, so the board's own running image has to be able to take it:
    # an older/upstream image answers the env OTA command with an error, and a board
    # whose env is blank must never be left with only a new app -- no compiled-in
    # Wi-Fi keys, no network, no way home but a cable. Refuse here, write nothing.
    if write_env and not entry.get("envota"):
        log("❌ [OTA] the board's running image cannot take an env over the air (its "
            "banner carries no envota=1), so the env cannot be written. Nothing was "
            "written -- the board is still online on its current image and env.")
        log("   NEXT ACTION: plug the board in and flash it once over USB; after that it "
            "can leave the cable. A full OTA flash refuses to write the app first on "
            "purpose: a prebuilt image carries no Wi-Fi credentials, so an app-first "
            "flash would reboot a board with a blank env straight off the network "
            "(the 2026-12-21 TS100 stranding).")
        return 1
    if write_app and not write_env:
        log("⚠️  --app-only: the env block is NOT written. A board whose env is blank "
            "joins no network once this image (no compiled-in Wi-Fi keys) is running.")

    # The password the RUNNING firmware answers to: this config's, unless it was
    # changed since the board's last flash -- then LINO_OTA_PASSWORD_OLD carries the
    # one the board still accepts, and it is used for the env write only. The app
    # write after the env reboot authenticates with the NEW env's password, which is
    # what this config names.
    env_password = os.environ.get("LINO_OTA_PASSWORD_OLD", "").strip() or password

    want_crc = None

    def _write_env(first: bool) -> bool:
        """The env block over ArduinoOTA, confirmed by the board's own banner.
        `first`: whether an application write follows (the log says why the env goes
        first). True when the board is back online running the new env."""
        nonlocal ip, entry, want_crc
        block = open(env_bin, "rb").read()
        want_crc = int.from_bytes(block[:4], "little")
        t1 = time.time()
        log(f"Writing the env block ({len(block)} bytes) to {ip}:{ota_port}"
            + (" FIRST, so the board is back on its Wi-Fi before any application lands..."
               if first else " (--env-only)..."))
        try:
            ota_upload.upload(ip, block, "env", ota_port, env_password, filename="env.bin")
        except ota_upload.OtaError as exc:
            log(f"❌ [OTA] the env write failed and the application was NOT touched: {exc}")
            if "password" in str(exc).lower():
                log("   The password the RUNNING firmware answers to is not the one this "
                    "config names -- it was likely changed since the board's last flash.")
                log("   NEXT ACTION: nothing was written and the board is still online. Put "
                    "the password the board accepts in LINO_OTA_PASSWORD_OLD (it is used "
                    "for this env write only; the app write after the reboot authenticates "
                    "with the new env's password), restore it in the config, or flash the "
                    "board once over USB.")
            else:
                log("   NEXT ACTION: the board keeps its current image and env. If it will "
                    "not take an env over the air, flash it once over USB so it is never "
                    "stranded offline.")
            return False
        log("   written; waiting for the board to come back online with the new env...")
        back = wifi_boards.wait_for(
            uid, lambda e: int(e.get("envcrc") or "0", 16) == want_crc, 90, since=t1,
            port=syslog_port, ping_port=ping_port)
        if not back:
            log(f"❌ [OTA] the env block was written but the board has not come back with it "
                f"(want envcrc={want_crc:08X}, last banner envcrc={wifi_boards.board(uid).get('envcrc')}).")
            log("   The application was NOT touched. If the new env's Wi-Fi keys are wrong "
                "the board cannot rejoin the network -- it needs a USB flash to recover.")
            return False
        # The board rebooted into the new env: its address can be new (DHCP, or the
        # env named another network), so everything after this goes where it landed.
        entry, ip = back, back["ip"]
        log(f"✅ env block running on uid={uid} (envcrc={want_crc:08X}, now at {ip}).")
        return True

    if write_env and not _write_env(write_app):
        return 1

    if write_app:
        t0 = time.time()
        log(f"Writing the application ({os.path.getsize(image)} bytes) to {ip}:{ota_port}...")
        try:
            ota_upload.upload(ip, open(image, "rb").read(), "app", ota_port, password,
                              progress=_progress("application"))
        except ota_upload.OtaError as exc:
            log(f"❌ [OTA] {exc}")
            if write_env:
                log("   The env block is already in place, so the board keeps its network; "
                    "re-run this flash to finish the application write.")
            return 1
        log(f"   written; waiting for the board to come back running {want_git}...")

        def _came_home(e):
            # The board must come back on BOTH: the new application AND the env under
            # it -- the env went first and has to have survived the app's reboot.
            if e.get("git") != want_git:
                return False
            return want_crc is None or int(e.get("envcrc") or "0", 16) == want_crc

        back = wifi_boards.wait_for(uid, _came_home, 120, since=t0,
                                    port=syslog_port, ping_port=ping_port)
        if not back:
            log(f"❌ [OTA] the board took the image but has not reported {want_git} within "
                f"120 s (its last banner: {wifi_boards.board(uid).get('git')}).")
            return 1
        entry, ip = back, back["ip"]
        log(f"✅ application {want_git} running on uid={uid} ({ip}).")

    # The stamp a USB flash would leave, filed under the board rather than a port it
    # no longer has, so the probe and the UI can say what this host put there.
    stamp = dict(mcu_probe.read_stamp(args.env, f"wifi-{uid}"))
    stamp.update(env=args.env, port=f"wifi-{uid}", app=entry.get("app") or args.app or "base",
                 git=entry.get("git"), distro=entry.get("distro"), id_kind="uid",
                 board_id=uid, ip=entry.get("ip"), transport="wifi", banner_confirmed=True)
    if env_bin:
        stamp["env_sha256"] = hashlib.sha256(open(env_bin, "rb").read()).hexdigest()
    mcu_probe.write_stamp(args.env, f"wifi-{uid}", stamp)
    return 0


def flash_unoq(args, prebuilt_dir: Optional[str]) -> int:
    """The UNO Q over SWD: the env block and, unless --env-only, the image.

    The env is built and checked exactly as for the other boards (resolve_env_bin: the
    mixed-simulation refusal), so an env write is the same 4 KB it is everywhere -- here
    over SWD, which resets the MCU into base. The tool is opened at boot with the escape
    on the micro-ROS link (/dev/ttyHS1), like any board's serial (lino_tool.py).
    """
    sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
    import unoq_swd
    elf = None
    if not args.env_only:
        if not prebuilt_dir:
            log("❌ The UNO Q's firmware is built with Zephyr (firmware/zephyr/unoq/build.sh), not "
                "PlatformIO: flash a prebuilt profile (--prebuilt unoq-<distro>) or --env-only.")
            return 1
        elf = os.path.join(prebuilt_dir, "firmware.elf")
    env_bin = resolve_env_bin(args, prebuilt_dir)
    if not env_bin:
        log("❌ The UNO Q needs an env block: pass --params <robot config> or --env-bin.")
        return 1
    try:
        dev, uid = unoq_swd.identify()
        log(f"Board on SWD: STM32U5 DEV_ID 0x{dev:03x} uid={uid} (Arduino UNO Q)")
        log(f"Writing over SWD: {'firmware.elf and ' if elf else ''}the env block "
            f"at 0x{unoq_swd.ENV_ADDR:08X}...")
        unoq_swd.flash(env_bin, elf)
    except unoq_swd.SwdError as exc:
        log(f"❌ {exc}")
        return 1
    log("✅ written over SWD, the env block read back and matched, the MCU reset into it.")
    return 0



def _ancestry() -> set:
    """This process and every ancestor of it, by pid."""
    pids = set()
    pid = os.getpid()
    while pid > 0 and pid not in pids:
        pids.add(pid)
        try:
            with open(f"/proc/{pid}/stat") as fh:
                # "pid (comm) state ppid ..." -- comm may contain spaces, so split after ')'
                pid = int(fh.read().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            break
    return pids


def _holders_of(path: str) -> list:
    """Pids with an open fd on `path` (by real path), excluding our own ancestry."""
    try:
        real = os.path.realpath(path)
    except OSError:
        return []
    skip = _ancestry()
    holders = []
    try:
        entries = os.listdir("/proc")
    except OSError:
        return []
    for d in entries:
        if not d.isdigit() or int(d) in skip:
            continue
        fd_dir = f"/proc/{d}/fd"
        try:
            for fd in os.listdir(fd_dir):
                try:
                    if os.readlink(f"{fd_dir}/{fd}") == real:
                        holders.append(int(d))
                        break
                except OSError:
                    continue
        except OSError:
            continue
    return holders


# What in the ROM's 115200 chatter is worth an operator's eye. The reset lines
# and load addresses repeat every boot; the errors, asserts, panics and the
# "Rebooting..." that follows them are the diagnosis.
ROM_KEEP = ("E (", "assert failed", "Guru Meditation", "Rebooting", "Probe failed",
            "invalid header", "rst:", "boot:", "abort()", "Backtrace", "panic")


def rom_boot_lines(text: str, limit: int = 8) -> list:
    seen, out = set(), []
    for raw in text.splitlines():
        line = raw.strip()
        if not line or not any(k in line for k in ROM_KEEP):
            continue
        if line in seen:
            continue
        seen.add(line)
        out.append(line[:160])
        if len(out) >= limit:
            break
    return out


def release_serial_port(serial_port: str):
    """Safely release the serial port from MicroXRCEAgent or other holders (Directive 6)."""
    if not serial_port or not os.path.exists(serial_port):
        return

    # 1. Safely signal any running MicroXRCEAgent / legacy micro_ros_agent PID
    try:
        ps_res = subprocess.run(["ps", "-eo", "pid,args"], capture_output=True, text=True, timeout=5)
        if ps_res.returncode == 0:
            for line in ps_res.stdout.splitlines():
                if ("MicroXRCEAgent" in line or "micro_ros_agent" in line) and "grep" not in line and "launch" not in line:
                    parts = line.strip().split()
                    if parts:
                        try:
                            pid = int(parts[0])
                            os.kill(pid, signal.SIGINT)
                            time.sleep(0.2)
                        except Exception:
                            pass
    except Exception:
        pass

    # 2. Signal the processes that actually hold the character device.
    #
    # Not lsof: in a rootless Docker container a passed-through device node
    # resolves to the numbers of /dev/null, so `lsof -t /dev/ttyUSB0` lists
    # EVERY process with /dev/null open -- this one included -- and the SIGINT
    # meant for a stale agent landed on the flasher itself (a
    # KeyboardInterrupt in release_serial_port, seen on a bench host running rootless Docker).
    # /proc says which fds really point at the path, and our own ancestry is
    # never a holder worth signalling.
    try:
        for _ in range(5):
            holders = _holders_of(serial_port)
            if not holders:
                break
            for pid in holders:
                try:
                    os.kill(pid, signal.SIGINT)
                    time.sleep(0.2)
                    os.kill(pid, signal.SIGTERM)
                except (ProcessLookupError, PermissionError):
                    pass
            time.sleep(0.5)
    except Exception:
        pass


def ensure_port_permissions(serial_port: str):
    """Attempt to ensure read/write permissions on the serial port device."""
    if not serial_port or not os.path.exists(serial_port):
        return
    try:
        os.chmod(serial_port, 0o666)
    except Exception:
        try:
            subprocess.run(["sudo", "-n", "chmod", "666", serial_port], capture_output=True, timeout=2)
        except Exception:
            pass


# The USB port the board we are flashing is plugged into, as sysfs names it
# ("3-2", "7-1.1"). Remembered rather than re-derived, because the tty vanishes
# the moment the board enters BOOTSEL and there is nothing left to derive it
# from afterwards.
_TARGET_USB_PATH: Optional[str] = None


def usb_path_for_tty(port: str) -> Optional[str]:
    """sysfs port path of the USB device behind a tty, or None.

    Resolved through the device NUMBERS, not the name. Inside a container the
    tty is usually a bind mount -- the bench passes the host's /dev/ttyACM1 in
    as /dev/ttyACM0 -- so /sys/class/tty/<basename> is a different board. The
    major:minor pair survives the bind, and identifies exactly one.
    """
    try:
        st = os.stat(port)
    except OSError:
        return None
    want = "%d:%d" % (os.major(st.st_rdev), os.minor(st.st_rdev))
    for dev_file in glob.glob("/sys/class/tty/*/dev"):
        try:
            with open(dev_file) as fh:
                if fh.read().strip() != want:
                    continue
        except OSError:
            continue
        node = os.path.realpath(os.path.join(os.path.dirname(dev_file), "device"))
        # Climb from the CDC interface to the USB device that owns it: the one
        # directory on the way up that has a busnum.
        for _ in range(8):
            if os.path.isfile(os.path.join(node, "busnum")):
                return os.path.basename(node)
            parent = os.path.dirname(node)
            if parent == node or not parent.startswith("/sys"):
                break
            node = parent
    return None


def remember_usb_path(port: str, stamp_path: Optional[str] = None,
                      stamp: Optional[dict] = None) -> Optional[str]:
    """Pin the flash to ONE board, before anything can make the tty disappear.

    Two RP-series boards on one host is not an exotic setup -- this bench has a
    Pico and a Pico 2 on every test machine -- and picotool refuses to guess:

        ERROR: Command requires a single RP-series device to be targeted.

    It only refuses once BOTH are in BOOTSEL, so serial runs never saw it and
    the first parallel run failed all four RP2 cells at once: each cell touched
    its own board, and then every picotool call in either cell saw two.

    The port path is the right key. Bus and device numbers change when the board
    re-enumerates into BOOTSEL; the physical port it is plugged into does not.
    The USB serial is no good either -- an RP2040 bootrom reports a different
    one from the running application (E0C9125B0D9B vs D665C007DA2A1336 on this
    bench), so --ser would work on RP2350 and silently target nothing on RP2040.
    """
    global _TARGET_USB_PATH
    path = usb_path_for_tty(port) if port else None
    if path is None and stamp_path:
        # The board was already in BOOTSEL when we arrived, so there is no tty
        # to ask. The last flash through this port wrote down where it was.
        path = stamp_path
        log(f"board on {port} is not enumerated as a tty; targeting USB port "
            f"{path} from the last flash's stamp")
    _TARGET_USB_PATH = path
    if path:
        log(f"target board: USB port {path}")
    remember_board_identity(path, from_tty=usb_path_for_tty(port) is not None if port else False,
                            stamp=stamp or {})
    return path


# Which BOARD we mean, not only which port: the identity the board had while it
# was running, checked again once it is in BOOTSEL and before anything is written.
# A port is a place; on 2026-10-04 (the bench, gate g4) the port's device was missing for
# a moment mid-re-enumeration, the target fell back to "any board in BOOTSEL", and
# the env block meant for one cell's Pico was written into the other cell's Pico,
# which was in BOOTSEL at that instant. Its own board then booted the new app on
# its old env. Upper-case hex strings.
class BoardSwapped(RuntimeError):
    """The port leads to another board than the one recorded for it."""


_EXPECTED_IDS: set = set()
_APP_USB_SERIAL: Optional[str] = None
_IDENTITY_CONFIRMED: Optional[tuple] = None   # the (bus, address) already checked


def _sysfs_serial(path: Optional[str], root: str = "/sys/bus/usb/devices") -> Optional[str]:
    if not path:
        return None
    try:
        with open(os.path.join(root, path, "serial")) as fh:
            v = fh.read().strip()
        return v.upper() or None
    except OSError:
        return None


def remember_board_identity(path: Optional[str], from_tty: bool, stamp: dict,
                            root: str = "/sys/bus/usb/devices") -> set:
    """What the board on `path` is. An RP-series board running our firmware
    (arduino-pico) reports its flash unique id as its USB serial; in BOOTSEL an
    RP2350 keeps that serial and an RP2040's bootrom reports another one, whose
    flash id picotool still reads. So: the running board's USB serial, read now
    if it is running, else the one the last flash wrote down, plus the banner's
    `flashid` (the same number) when the board printed one."""
    global _EXPECTED_IDS, _APP_USB_SERIAL, _IDENTITY_CONFIRMED
    ids = set()
    _APP_USB_SERIAL = _sysfs_serial(path, root) if from_tty else None
    recorded = str(stamp.get("usb_serial") or "").upper()
    if _APP_USB_SERIAL and recorded and _APP_USB_SERIAL != recorded:
        # The tty leads to a DIFFERENT board from the one this port's last flash
        # recorded. Seen on a bench with two Picos on one host (2026-10-05): one board
        # stopped enumerating as a tty after a flash, its container kept its old
        # /dev/ttyACM0, the host gave that number to the OTHER Pico -- and this flasher
        # reflashed it six times while the other test was driving Nav2 on it. Every one
        # of those runs "ran away". A board replaced on purpose says so with
        # --new-board (which passes no stamp).
        raise BoardSwapped(
            f"the board on this port is {_APP_USB_SERIAL}, but this port's last flash "
            f"was board {recorded} -- the port leads to a different board (another "
            f"cell's, or a re-enumeration renumbered the ttys). Nothing was written. "
            f"If the board was replaced on purpose, flash with --new-board.")
    if _APP_USB_SERIAL:
        ids.add(_APP_USB_SERIAL)
    elif stamp.get("usb_serial"):
        ids.add(str(stamp["usb_serial"]).upper())
    if stamp.get("id_kind") == "flashid" and stamp.get("board_id") and not from_tty:
        ids.add(str(stamp["board_id"]).upper())
    _EXPECTED_IDS = ids
    _IDENTITY_CONFIRMED = None
    if ids:
        log(f"board identity on record: {', '.join(sorted(ids))}")
    return ids


def bootsel_identity(target: List[str], pts: Optional[List[str]] = None,
                     root: str = "/sys/bus/usb/devices") -> set:
    """The ids the board at `target` answers to in BOOTSEL: its USB serial and the
    flash id `picotool info -d` reads."""
    ids = set()
    s = _sysfs_serial(_TARGET_USB_PATH, root)
    if s:
        ids.add(s)
    for pt in (pts if pts is not None else find_picotool_binaries()):
        for cmd in ([pt, "info", "-d"] + target, ["sudo", "-n", pt, "info", "-d"] + target):
            try:
                res = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
            except Exception:
                continue
            m = re.search(r"flash id:\s*0x([0-9A-Fa-f]+)", res.stdout or "")
            if m:
                ids.add(m.group(1).upper())
                return ids
    return ids


def verify_board_identity(target: List[str], pts: Optional[List[str]] = None) -> bool:
    """Write nothing to a board that is not the one this run was asked to flash."""
    global _IDENTITY_CONFIRMED
    if not _EXPECTED_IDS:
        return True                    # nothing on record: the port is all we have
    key = tuple(target)
    if _IDENTITY_CONFIRMED == key:
        return True
    got = bootsel_identity(target, pts)
    if got & _EXPECTED_IDS:
        log(f"✅ board identity confirmed at USB port {_TARGET_USB_PATH}: "
            f"{', '.join(sorted(got & _EXPECTED_IDS))}")
        _IDENTITY_CONFIRMED = key
        return True
    log(f"❌ [BOARD MISMATCH] the board in BOOTSEL at USB port {_TARGET_USB_PATH} "
        f"({' '.join(target)}) answers {', '.join(sorted(got)) or 'nothing readable'}, "
        f"but this run is flashing {', '.join(sorted(_EXPECTED_IDS))}. Nothing was written.")
    return False


def stamp_for(env: str, port: str) -> dict:
    """The last flash's stamp for this port, or {}."""
    try:
        sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
        import mcu_probe
        return mcu_probe.read_stamp(env, port) or {}
    except Exception:
        return {}


def stamped_usb_path(env: str, port: str) -> Optional[str]:
    """Where the last flash through this port found the board, if it said."""
    try:
        sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
        import mcu_probe
        return (mcu_probe.read_stamp(env, port) or {}).get("usb_path")
    except Exception:
        return None


def picotool_target(root: str = "/sys/bus/usb/devices", wait_s: float = 0.0):
    """`--bus`/`--address` for the remembered port; [] when no port is remembered;
    None when one IS remembered but its device is not there right now.

    Read fresh on every call: BOOTSEL is a re-enumeration, so the address
    changes underneath us between the touch and the load -- and for a moment the
    port has no device at all. That moment used to return [] too, which every
    caller reads as "no target": an untargeted picotool call, which with another
    board in BOOTSEL writes THAT board (the bench, gate g4). None is not [].
    """
    if not _TARGET_USB_PATH:
        return []
    dev = os.path.join(root, _TARGET_USB_PATH)
    deadline = time.time() + wait_s
    while True:
        try:
            with open(os.path.join(dev, "busnum")) as fh:
                bus = fh.read().strip()
            with open(os.path.join(dev, "devnum")) as fh:
                addr = fh.read().strip()
            return ["--bus", bus, "--address", addr]
        except OSError:
            if time.time() >= deadline:
                return None
            time.sleep(0.25)


# How long a write waits for its board's port to come back before refusing.
TARGET_WAIT_S = 10.0


def write_target(what: str):
    """The target for a write, after waiting for the port; None means refuse."""
    target = picotool_target(wait_s=TARGET_WAIT_S)
    if target is None:
        log(f"❌ no device at USB port {_TARGET_USB_PATH} after {TARGET_WAIT_S:.0f}s; "
            f"not writing the {what} to whatever else is in BOOTSEL")
    return target


# How long to keep looking for the bootloader after the touch. The board itself
# re-enumerates in well under a second; what takes longer is anything between
# this process and the USB device -- on the bench that is Incus hot-plugging the
# re-enumerated device into the container, measured at ~2 s.
BOOTSEL_WAIT_S = 15.0


def wait_for_bootsel(timeout_s: float = BOOTSEL_WAIT_S) -> bool:
    """Poll until picotool can actually see a board in BOOTSEL, or give up.

    This replaced a flat `time.sleep(2.5)`. A fixed sleep answers the wrong
    question: it guesses how long re-enumeration takes and then tries once. On
    this bench the board reached BOOTSEL correctly every time -- the host logged
    `Product: RP2350 Boot` within a second -- but picotool ran before Incus had
    attached the new device to the container, found nothing, and the flash
    reported "No accessible RP-series devices in BOOTSEL mode were found" about
    a board that was sitting in BOOTSEL. Wait for the condition, not the clock.

    sysfs is not enough to decide this: it can show the bootloader interface
    while /dev/bus/usb still has no entry this process may open. So ask the tool
    that is about to do the work whether it can see the device.
    """
    deadline = time.time() + timeout_s
    binaries = find_picotool_binaries()
    started = time.time()
    while time.time() < deadline:
        target = picotool_target()
        if target is None:             # our port is mid-re-enumeration: not visible yet
            time.sleep(0.5)
            continue
        for pt in binaries:
            try:
                res = subprocess.run([pt, "info"] + target,
                                     capture_output=True, timeout=10)
            except Exception:
                continue
            if res.returncode == 0:
                log(f"bootloader visible to {os.path.basename(pt)} after "
                    f"{time.time() - started:.1f}s")
                return True
        # No picotool at all: fall back to the interface classes, which at least
        # prove the board is there even if this process cannot open it.
        if not binaries and rp2_usb_mode() == "bootsel":
            return True
        time.sleep(0.5)
    log(f"no board in BOOTSEL after {timeout_s:.0f}s")
    return False


# USBDEVFS_RESET, the ioctl behind the `usbreset` one-liner: _IO('U', 20).
_USBDEVFS_RESET = ord("U") << 8 | 20


def usb_reset_target(port: str, settle_s: float = 10.0) -> bool:
    """Reset the target board's USB device, then wait for its tty to return.

    A board whose port was only just released does not reliably answer the
    1200-baud touch: it stays in the application, and the flash then reports a
    BOOTSEL failure about a board that never heard the request. A USB-level
    reset makes it answer every time.

    The bench wrapper had been doing this by hand since 2026-09-19 -- which is
    why the six-cell hardware pass succeeded and the six-cell Nav2 pass, which
    calls the flasher through the pipeline instead, failed every RP2 board with
    `no board in BOOTSEL after 15s`. Knowledge that only lives in a test wrapper
    is knowledge the product does not have.
    """
    sel = picotool_target()
    if not sel or len(sel) != 4:
        return False
    bus, addr = int(sel[1]), int(sel[3])
    node = "/dev/bus/usb/%03d/%03d" % (bus, addr)
    try:
        import fcntl
        fd = os.open(node, os.O_WRONLY)
        try:
            fcntl.ioctl(fd, _USBDEVFS_RESET, 0)
        finally:
            os.close(fd)
    except Exception as exc:
        log(f"(usb reset of {node} not possible: {exc})")
        return False
    log(f"usb reset {node}")
    # Measured from inside a container on 2026-09-22, 0.2 s samples after the
    # reset: the tty is still PRESENT at +0.1 s but opens with ENXIO (the old
    # node, not yet torn down), is absent at +0.3 s, and is back and openable at
    # +1.3 s. Polling os.path.exists() saw the stale node, returned True, and
    # the 1200-baud touch then ran against a path that had just vanished. So:
    # wait for the old node to go, then for a node that actually OPENS.
    if not port:
        time.sleep(1.0)
        return True
    deadline = time.time() + settle_s
    gone = False
    while time.time() < deadline:
        try:
            fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
            os.close(fd)
            if gone:
                time.sleep(0.3)      # let the CDC driver finish its line setup
                return True
        except OSError:
            gone = True              # absent, or present-but-dead: either way, the old one
        time.sleep(0.1)
    if not gone:
        # It never went away: the reset did not re-enumerate the board (or the
        # node we can see is not the board's). Nothing to wait for.
        return True
    # It went and did not come back. Inside a container that is the normal
    # case: a container runtime attaches a device node once and does not restore it.
    # Returning True here used to let the touch run against nothing, and the
    # failure was then reported as the BOARD refusing BOOTSEL.
    log(f"usb reset done but {port} did not come back openable within {settle_s:.0f}s")
    return False


def tty_leads_to_expected_board(port: str, root: str = "/sys/bus/usb/devices") -> bool:
    """The board behind `port` RIGHT NOW is the one this run flashes.

    The [WRONG BOARD] guard reads the tty once, when the flash starts. A retry comes
    later, and by then the node may lead elsewhere: on the bench (gate, 2026-10-13) two
    cells on one USB controller flashed at once, the host handed /dev/ttyACM0 between
    their boards four times in 18 s, and a Pico 2 whose load had died at 79 % sat in
    BOOTSEL while its cell's /dev/ttyACM0 was the other cell's Pico W. A 1200-baud touch
    there reboots someone else's board. So every touch asks the board's USB serial
    first (on an RP2040 running our firmware that is its flash id), and touches nothing
    that does not answer to this run's identity."""
    if not _EXPECTED_IDS:
        return True                    # nothing on record: the port is all we have
    path = usb_path_for_tty(port)
    serial = _sysfs_serial(path, root) if path else None
    if serial and serial in _EXPECTED_IDS:
        return True
    log(f"❌ [WRONG BOARD] {port} now leads to {serial or 'no readable board'} "
        f"(USB {path or 'unknown'}), but this run is flashing "
        f"{', '.join(sorted(_EXPECTED_IDS))}. No reset, no 1200-baud touch.")
    return False


def pulse_1200_baud(port: str) -> bool:
    """Pulse serial port at 1200 baud to signal Pico CDC bootloader reboot.

    Returns once the board is in BOOTSEL and reachable, not after a fixed nap.
    """
    if port and not os.path.exists(port):
        # Wait for it rather than give up at once. Inside a container the node comes
        # back only when something re-attaches it after the board re-enumerated --
        # a few seconds after a reset -- and an immediate check skipped the one step
        # that works, three legs running (Pico, 2026-10-04: the port was back in the
        # container a few seconds after each failure).
        deadline = time.time() + PORT_RETURN_WAIT_S
        log(f"{port} is not present; waiting up to {PORT_RETURN_WAIT_S:.0f}s for it to come back...")
        while time.time() < deadline and not os.path.exists(port):
            time.sleep(0.5)
        if os.path.exists(port):
            log(f"{port} is back; sending the 1200-baud touch")
            time.sleep(0.5)              # let the CDC driver finish its line setup
    if not port or not os.path.exists(port):
        # Said out loud: this used to return without a word, and a recovery that
        # skipped its one working step read as a board that refused BOOTSEL.
        log(f"{port or 'no serial port'} is not present; cannot send the 1200-baud touch")
        return False
    if not tty_leads_to_expected_board(port):
        return False
    usb_reset_target(port)
    if not os.path.exists(port):
        # No tty, no touch. Measured on the bench 2026-09-22: after the reset the
        # node was gone from the container, pyserial logged "No such file", the
        # stty fallback failed on the same missing node without raising, and this
        # function still returned True -- so the caller printed "the board
        # answered the 1200-baud touch and did NOT reach BOOTSEL" about a touch
        # that never left the host. From the host, the same board reached
        # BOOTSEL 0.3 s after a real touch.
        log(f"{port} is gone after the usb reset; cannot send the 1200-baud touch")
        return False
    if not tty_leads_to_expected_board(port):   # the reset re-enumerates: ask again
        return False
    log(f"Attempting 1200-baud CDC pulse on {port} to trigger BOOTSEL mode...")
    touched = False
    try:
        import serial
        # The core reboots on baud == 1200 with DTR deasserted. pyserial raises
        # DTR on open, so drop it explicitly before closing rather than relying
        # on HUPCL to do it -- both readings of the touch are then satisfied.
        s = serial.Serial(port, baudrate=1200, timeout=1)
        time.sleep(0.2)
        s.dtr = False
        time.sleep(0.2)
        s.close()
        touched = True
    except Exception as e:
        log(f"pyserial 1200 baud notice: {e}")
        try:
            r = subprocess.run(["stty", "-F", port, "1200", "hupcl"],
                               capture_output=True, timeout=3)
            touched = (r.returncode == 0)
            if not touched:
                log(f"stty could not touch {port}: {r.stderr.decode(errors='replace').strip()}")
        except Exception:
            return False
    if not touched:
        return False
    # True even when the wait times out: the touch was sent, and the callers
    # have their own recoveries plus report_failed_bootsel_request() to tell a
    # board that refused BOOTSEL from one that was merely slow to appear.
    wait_for_bootsel()
    return True


# USB interface classes, as sysfs spells them (hex, zero padded).
_IFCLASS_MASS_STORAGE = "08"
_IFCLASS_CDC = ("02", "0a")


def _rp2_mode_from_sysfs(root: str = "/sys/bus/usb/devices") -> Optional[str]:
    """The same answer as lsusb, read straight out of sysfs.

    sysfs is the source lsusb itself reads, minus the binary, the dynamic
    loader and the permissions. It cannot fail to start, which lsusb can and
    does -- see rp2_usb_mode below. Returns None when there is no sysfs to
    read, which is the one case that genuinely needs the fallback.
    """
    if not os.path.isdir(root):
        return None
    classes, found = [], False
    try:
        names = os.listdir(root)
    except OSError:
        return None
    # With the board identified, answer about THAT board. Otherwise a Pico in
    # BOOTSEL next to a Pico 2 running the application reports "bootsel" for
    # both, and report_failed_bootsel_request() -- which only fires on "app" --
    # stays silent about the one that actually refused.
    if _TARGET_USB_PATH and _TARGET_USB_PATH in names:
        names = [_TARGET_USB_PATH]
    for name in names:
        dev = os.path.join(root, name)
        try:
            with open(os.path.join(dev, "idVendor")) as fh:
                if fh.read().strip().lower() != "2e8a":
                    continue
        except OSError:
            continue
        found = True
        try:
            ifaces = os.listdir(dev)
        except OSError:
            continue
        for iface in ifaces:
            path = os.path.join(dev, iface, "bInterfaceClass")
            try:
                with open(path) as fh:
                    classes.append(fh.read().strip().lower())
            except OSError:
                continue
    if not found:
        return "absent"
    if _IFCLASS_MASS_STORAGE in classes:
        return "bootsel"
    if any(c in classes for c in _IFCLASS_CDC):
        return "app"
    return "unknown"


def rp2_usb_mode() -> str:
    """Which mode an RP-series board is in, read from its interface classes.

    The PID is 2e8a:000f in both application mode and BOOTSEL, so it proves
    nothing; the interface classes do. Returns "bootsel", "app", "absent", or
    "unknown" when neither source can answer.

    sysfs first, and lsusb only as a fallback, because lsusb is a binary that
    can fail to start. On an Ubuntu 26.04 bench it did, every time:

        lsusb: error while loading shared libraries: libc.so.6: cannot apply
        additional memory protection after relocation: Permission denied

    -- exit 127, no output. The old code read any non-zero exit as "absent",
    so every probe on that host returned a confident "nothing is on that port"
    about a board that was sitting there running micro-ROS. That verdict
    writes neither firmware nor env block while printing "Nothing to write",
    and it suppressed report_failed_bootsel_request(), which only fires on
    "app" -- so the one message explaining a failed flash never printed. "I
    could not look" is not "there is nothing there", and it must never again
    be reported as though it were.
    """
    mode = _rp2_mode_from_sysfs()
    if mode is not None:
        return mode
    try:
        res = subprocess.run(["lsusb", "-d", "2e8a:", "-v"],
                             capture_output=True, text=True, timeout=10)
    except Exception:
        return "unknown"
    if res.returncode != 0:
        # Could not ask. Say so.
        return "unknown"
    if not res.stdout.strip():
        return "absent"
    classes = [ln.split("bInterfaceClass")[1].strip()
               for ln in res.stdout.splitlines() if "bInterfaceClass" in ln]
    blob = " ".join(classes)
    if "Mass Storage" in blob:
        return "bootsel"
    if "Communications" in blob or "CDC" in blob:
        return "app"
    return "unknown"


def report_failed_bootsel_request(port: str):
    """Say what a board that swallowed the touch and stayed in CDC actually is.

    The touch is handled in the core, in SerialUSB::checkSerialReset(): it tears
    down the USB block and calls reset_usb_boot(), which on RP2350 is a
    rom_reboot() whose failure is not checked -- the core then sits in
    `while (1); // WDT will fire here`. A board there is still enumerated, mute
    at every baud, and answers no control transfer. That is a hang, not a
    missing BOOTSEL, and it does not resolve by retrying from this side.
    """
    log("⚠️ The board answered the 1200-baud touch and did NOT reach BOOTSEL.")
    log("   It is still enumerated as CDC, which means the core's BOOTSEL request")
    log("   failed and it is now parked in SerialUSB::checkSerialReset()'s while(1)")
    log("   with USB torn down. Nothing on this side can reach it.")
    log("   • Firmware built after the RP2 watchdog was armed reboots itself within")
    log("     ~8 s -- wait, then retry.")
    log("   • Otherwise press the RESET button on the board (BOOTSEL is not needed),")
    log("     then run the flash again.")


def find_mounted_uf2_volume(env: str = "pico2") -> Optional[str]:
    """Search for already mounted Raspberry Pi Pico / RP2040 / RP2350 USB mass storage volumes."""
    is_pico2 = "2350" in env.lower() or "pico2" in env.lower()
    preferred_names = ["RP2350", "rp2350"] if is_pico2 else ["RPI-RP2", "rpi-rp2"]
    fallback_names = ["RPI-RP2", "rpi-rp2"] if is_pico2 else ["RP2350", "rp2350"]

    search_dirs = ["/run/media", "/media", "/mnt"]
    for base in search_dirs:
        if not os.path.exists(base):
            continue
        try:
            for root, dirs, files in os.walk(base, followlinks=True):
                depth = root[len(base):].count(os.sep)
                if depth > 3:
                    continue
                if "INFO_UF2.TXT" in files:
                    # Check if folder name matches preferred target family
                    r_base = os.path.basename(root)
                    if any(pn in r_base for pn in preferred_names):
                        log(f"Found mounted UF2 volume ({r_base}) at: {root}")
                        return root
        except Exception:
            pass

    # Glob search with preferred order
    for group in [preferred_names, fallback_names]:
        for pat_name in group:
            patterns = [
                f"/run/media/*/*{pat_name}*",
                f"/media/*/*{pat_name}*",
                f"/media/*/*/*{pat_name}*",
                f"/mnt/*{pat_name}*",
            ]
            for pat in patterns:
                for m in glob.glob(pat):
                    if os.path.isdir(m) and os.path.exists(os.path.join(m, "INFO_UF2.TXT")):
                        log(f"Found mounted UF2 volume via glob: {m}")
                        return m
    return None


def find_and_mount_pico_device(env: str = "pico2") -> Optional[str]:
    """
    Search for unmounted Pico block devices (common in headless Linux and Distrobox)
    and mount temporarily to /tmp/pico_bootloader. Prioritizes the target family.
    """
    is_pico2 = "2350" in env.lower() or "pico2" in env.lower()
    labels = ["RP2350", "rp2350"] if is_pico2 else ["RPI-RP2", "rpi-rp2"]
    # Fallback to general RP labels only if target family not found
    labels += ["RPI-RP2", "rpi-rp2"] if is_pico2 else ["RP2350", "rp2350"]

    by_label_dir = "/dev/disk/by-label"
    target_dev = None

    if os.path.exists(by_label_dir):
        for lbl in labels:
            p = os.path.join(by_label_dir, lbl)
            if os.path.exists(p):
                target_dev = os.path.realpath(p)
                break

    if not target_dev:
        try:
            res = subprocess.run(["lsblk", "-o", "PATH,LABEL,MOUNTPOINT", "-P"], capture_output=True, text=True, timeout=4)
            if res.returncode == 0:
                for line in res.stdout.splitlines():
                    for lbl in labels:
                        if f'LABEL="{lbl}"' in line:
                            m_path = re.search(r'PATH="([^"]+)"', line)
                            m_mount = re.search(r'MOUNTPOINT="([^"]*)"', line)
                            if m_path:
                                dev = m_path.group(1)
                                if m_mount and m_mount.group(1):
                                    return m_mount.group(1)
                                target_dev = dev
                                break
                    if target_dev:
                        break
        except Exception:
            pass

    if target_dev and os.path.exists(target_dev):
        temp_mount = "/tmp/pico_bootloader"
        os.makedirs(temp_mount, exist_ok=True)
        log(f"Found unmounted Pico block device {target_dev}. Attempting temporary mount to {temp_mount}...")
        # Mount with open permissions and current uid/gid
        uid = os.getuid()
        gid = os.getgid()
        res = subprocess.run(["sudo", "-n", "mount", "-o", f"umask=000,uid={uid},gid={gid}", target_dev, temp_mount], capture_output=True, text=True, timeout=5)
        if res.returncode == 0:
            return temp_mount
        # Try simple mount without options
        res2 = subprocess.run(["sudo", "-n", "mount", target_dev, temp_mount], capture_output=True, text=True, timeout=5)
        if res2.returncode == 0:
            return temp_mount
        # Try udisksctl as non-root fallback
        u_res = subprocess.run(["udisksctl", "mount", "-b", target_dev], capture_output=True, text=True, timeout=5)
        if u_res.returncode == 0:
            words = u_res.stdout.strip().split()
            if words and os.path.isdir(words[-1]):
                return words[-1]
    return None


def flash_via_uf2_copy(uf2_path: str, mount_point: str) -> bool:
    """Copy UF2 binary to mounted volume, sync filesystem, and await reboot."""
    if not os.path.exists(uf2_path) or not os.path.isdir(mount_point):
        return False
    try:
        log(f"Copying {os.path.basename(uf2_path)} to {mount_point}...")
        dest = os.path.join(mount_point, os.path.basename(uf2_path))
        try:
            shutil.copy2(uf2_path, dest)
        except (PermissionError, OSError) as e:
            log(f"Standard copy hit permission notice ({e}); retrying with sudo cp...")
            cp_res = subprocess.run(["sudo", "-n", "cp", uf2_path, dest], capture_output=True, text=True, timeout=5)
            if cp_res.returncode != 0:
                raise Exception(f"sudo cp failed: {cp_res.stderr or cp_res.stdout}")
        subprocess.run(["sync"], check=False)
        time.sleep(1.0)
        if mount_point == "/tmp/pico_bootloader":
            subprocess.run(["sudo", "-n", "umount", mount_point], capture_output=True, check=False)
        log("✅ Firmware flashed successfully via UF2 mass storage drive! Waiting for reboot...")
        time.sleep(3.0)
        return True
    except Exception as e:
        log(f"UF2 copy error: {e}")
        return False



# The RP2 bootloader is raw USB (picotool), not a tty: a cockpit that runs as its app user -- as the
# web UI does -- needs write access to /dev/bus/usb/<bus>/<dev>, which a stock host gives root only
# (root:root 0664). Found 2026-10-16 when the bench gate first ran as the app user: "Permission
# denied" at the USB reset, then "sudo: a password is required" at the env write. The fix is on the
# HOST: udev/60-linorobot2-usb.rules (scripts/install_udev_rules.sh) gives these devices group dialout.
RP2_USB_VENDOR = "2e8a"
UDEV_HINT = "sudo scripts/install_udev_rules.sh on the host (udev/60-linorobot2-usb.rules), then replug the board"


def rp2_usb_access_problem(sys_root: str = "/sys/bus/usb/devices", dev_root: str = "/dev/bus/usb") -> Optional[str]:
    """Why this process cannot drive an RP2 board's USB device, or None (root, or every one writable)."""
    if hasattr(os, "geteuid") and os.geteuid() == 0:
        return None
    blocked = []
    for d in sorted(glob.glob(os.path.join(sys_root, "*"))):
        try:
            with open(os.path.join(d, "idVendor")) as f:
                if f.read().strip().lower() != RP2_USB_VENDOR:
                    continue
            with open(os.path.join(d, "busnum")) as f:
                bus = int(f.read())
            with open(os.path.join(d, "devnum")) as f:
                dev = int(f.read())
        except (OSError, ValueError):
            continue
        node = os.path.join(dev_root, f"{bus:03d}", f"{dev:03d}")
        if os.path.exists(node) and not os.access(node, os.W_OK):
            blocked.append(node)
    if not blocked:
        return None
    return (f"[NO USB ACCESS] this user cannot write the RP2 board's USB device ({', '.join(blocked)}): "
            f"picotool cannot reach its bootloader. Fix: {UDEV_HINT}.")


def find_picotool_binaries() -> List[str]:
    """Discover all picotool executables across system PATH and PlatformIO package directories."""
    candidates = []
    which_pt = shutil.which("picotool")
    if which_pt:
        candidates.append(which_pt)

    search_roots = [
        os.environ.get("PLATFORMIO_CORE_DIR", os.path.expanduser("~/.platformio")) + "/packages",
        os.path.expanduser("~/.platformio/packages"),
        "/pio/packages",
    ]
    for root in search_roots:
        if os.path.exists(root):
            for pat in [
                os.path.join(root, "tool-picotool*", "picotool"),
                os.path.join(root, "tool-picotool*", "bin", "picotool"),
            ]:
                candidates.extend(glob.glob(pat))

    candidates.extend(["/usr/bin/picotool", "/usr/local/bin/picotool"])
    # Deduplicate while preserving order
    seen = set()
    valid = []
    for c in candidates:
        if c not in seen and os.path.isfile(c) and os.access(c, os.X_OK):
            seen.add(c)
            valid.append(c)
    return valid


def picotool_load_timeout(uf2_path: str) -> int:
    """Seconds a `picotool load` of this image may take before it counts as hung.

    A load erases, writes and (with -x) verifies the whole image over a
    full-speed USB link, so its time grows with the image. A fixed 20 s held
    until the RP2040 image reached 1.34 MB: on a slow host controller that load
    takes 23 s, and every attempt was killed part-way, leaving the board in
    BOOTSEL with half its flash erased (rc-20261013.2 gate). 60 s plus 60 s per
    MB sits well past the slowest load seen (~17 s per MB).
    """
    try:
        mb = os.path.getsize(uf2_path) / 1e6
    except OSError:
        mb = 2.0
    return int(60 + 60 * mb)


def flash_via_picotool(uf2_path: str, env: str = "pico2",
                       env_bin: Optional[str] = None) -> bool:
    """Attempt direct upload via picotool with family filter to prevent device confusion.

    The env block goes down FIRST when one is supplied. Both writes need the
    board in BOOTSEL, and loading the application with `-x` runs it, which leaves
    BOOTSEL -- so the application has to be the last thing written. Doing it here
    rather than at the call site means the recovery paths provision the board too.
    """
    if not os.path.exists(uf2_path):
        return False
    pts = find_picotool_binaries()
    if not pts:
        log("No picotool binaries discovered on system.")
        return False

    if env_bin:
        flash_env_via_picotool(env_bin, env)

    # Ensure open permissions on USB bus
    try:
        subprocess.run(["sudo", "-n", "chmod", "-R", "a+rw", "/dev/bus/usb"], capture_output=True, timeout=2)
    except Exception:
        pass

    is_rp2350 = "2350" in env.lower() or "pico2" in env.lower() or "xrp" in env.lower()
    family_flag = ["--family", "rp2350-arm-s"] if is_rp2350 else ["--family", "rp2040"]
    # Which board. The family only says which CHIP; with two RP2350s, or with a
    # Pico and a Pico 2 both in BOOTSEL, picotool still has a choice to make and
    # refuses to make it. See remember_usb_path().
    target = write_target("firmware")
    if target is None:
        return False
    if target and not verify_board_identity(target, pts):
        return False
    # `-f` (force a RUNNING board to reset) is picotool's OWN way of choosing a
    # device, and it refuses to combine with an explicit one:
    #     ERROR: unexpected option: --bus
    # So the forced variants are only tried when we have nothing better. No
    # loss: forcing never worked on this firmware anyway -- it exposes no
    # picotool reset interface (AGENTS.md §6) -- and a board we can name is a
    # board we have already identified through its tty.
    forced = [] if target else ["-f"]
    load_timeout = picotool_load_timeout(uf2_path)

    for pt in pts:
        log(f"Attempting direct picotool upload with: {pt} ({' '.join(family_flag + target)})...")
        # Standard load with family constraint
        cmd = [pt, "load", "-x"] + family_flag + [uf2_path] + target
        t0 = time.monotonic()
        res = run_tool(cmd, timeout=load_timeout)
        if res.returncode == 0:
            log(f"✅ Firmware flashed successfully via {pt} ({' '.join(family_flag)})! "
                f"(load {time.monotonic() - t0:.0f} s of {load_timeout} s allowed)")
            time.sleep(3.0)
            return True

        # If permission denied, try with sudo -n
        out_combined = ((res.stderr or "") + (res.stdout or "")).lower()
        if "permission" in out_combined or "sudo" in out_combined:
            sudo_cmd = ["sudo", "-n", pt, "load", "-x"] + family_flag + [uf2_path] + target
            sudo_res = run_tool(sudo_cmd, timeout=load_timeout)
            if sudo_res.returncode == 0:
                log(f"✅ Firmware flashed successfully via sudo {pt} ({' '.join(family_flag)})!")
                time.sleep(3.0)
                return True

        # Force load, when forcing is still on the table at all.
        res_f = res
        out_f_combined = out_combined
        if forced:
            cmd_f = [pt, "load", "-f", "-x"] + family_flag + [uf2_path]
            res_f = run_tool(cmd_f, timeout=load_timeout)
            if res_f.returncode == 0:
                log(f"✅ Firmware flashed successfully via {pt} (-f {' '.join(family_flag)})!")
                time.sleep(3.0)
                return True

            out_f_combined = ((res_f.stderr or "") + (res_f.stdout or "")).lower()
            if "permission" in out_f_combined or "sudo" in out_f_combined:
                sudo_cmd_f = ["sudo", "-n", pt, "load", "-f", "-x"] + family_flag + [uf2_path]
                sudo_res_f = run_tool(sudo_cmd_f, timeout=load_timeout)
                if sudo_res_f.returncode == 0:
                    log(f"✅ Firmware flashed successfully via sudo {pt} "
                        f"(-f {' '.join(family_flag)})!")
                    time.sleep(3.0)
                    return True

        # Fallback without family constraint if older picotool didn't support --family
        if "unknown option" in out_combined or "unknown option" in out_f_combined:
            plain_res = run_tool([pt, "load", "-x", uf2_path] + target, timeout=load_timeout)
            if plain_res.returncode == 0:
                log(f"✅ Firmware flashed successfully via {pt} (plain)!")
                time.sleep(3.0)
                return True

        if "single rp-series device" in (out_combined + out_f_combined) and not target:
            # Naming the real problem. The generic message that follows this
            # ("not in BOOTSEL") is wrong here and sends the user to hold down
            # a button that is not the issue.
            log("⚠️  more than one RP-series board is in BOOTSEL and this run "
                "could not tell which one to write. Plug the board in while it "
                "is RUNNING (so the tty exists and identifies it), or leave "
                "only one board in BOOTSEL.")
        log(f"picotool attempt ({pt}) failed: {res_f.stderr or res.stderr or res_f.stdout}")

    return False


def flash_env_via_picotool(env_bin: str, env: str = "pico2") -> bool:
    """Write the env block to an RP2 board's top flash sector.

    The counterpart of the `env` partition on ESP32. There is no partition table
    here, so the address comes from scripts/mcu_env.py, which derives it the way
    arduino-pico's builder does: the last 4 KB of flash, above both the sketch
    and the filesystem. Writing it is therefore independent of the application --
    and, for the same reason, flashing the application never disturbs it.

    Written as a separate picotool invocation rather than merged into the UF2 so
    that re-keying a board does not involve the application image at all.
    """
    if not env_bin or not os.path.isfile(env_bin):
        return False
    pts = find_picotool_binaries()
    if not pts:
        log("No picotool binaries discovered; cannot write the env block.")
        return False

    offset = rp2_env_offset(env)
    if offset is None:
        log(f"No env offset known for '{env}'; skipping the env block.")
        return False

    is_rp2350 = "2350" in env.lower() or "pico2" in env.lower() or "xrp" in env.lower()
    family_flag = ["--family", "rp2350-arm-s"] if is_rp2350 else ["--family", "rp2040"]

    for pt in pts:
        # -t bin says the file is raw rather than UF2; -o places it. Both are
        # required: without -t picotool guesses from the extension, and picotool's
        # default load address for a bin IS 0x10000000, so without -o the block
        # would land at the start of flash, over the application. -v verifies --
        # 4 KB is cheap to read back, and a silently bad env block presents later
        # as a board that ignores its configuration.
        #
        # ORDER MATTERS, and getting it wrong looks like a device problem rather
        # than a syntax one. picotool's synopsis is
        #     load [--family <id>] [-v] [-x] <filename> [-t <type>] [-o <offset>]
        # -- `-t` and `-o` are positional-ish options that belong AFTER the
        # filename. Passing them before it (the natural reading) makes picotool
        # 2.1.1 answer `ERROR: unexpected option: -o`, and since this runs inside
        # the recovery path whose next step is a successful application load, the
        # whole flash still reported success while the board kept whatever env it
        # already had. Found on a 2026-09-16 rig run: a board flashed on a
        # fresh box had no env block at all and fell back to the header.
        target = write_target("env block")
        if target is None:
            return False
        if target and not verify_board_identity(target, [pt]):
            return False
        base = ([pt, "load"] + family_flag + ["-v", env_bin, "-t", "bin",
                "-o", hex(offset)] + target)
        forms = [base, ["sudo", "-n"] + base]
        # -f only without an explicit device: picotool treats the two as rival
        # ways of saying which board, and rejects the pair outright.
        if not target:
            forms.append(base[:2] + ["-f"] + base[2:])
        for cmd in forms:
            # (base[:2] is [picotool, load], so -f still precedes the filename.)
            res = run_tool(cmd, timeout=20)
            if res.returncode == 0:
                log(f"✅ env block written at {offset:#x} via {pt}")
                time.sleep(1.0)
                return True
        log(f"env write via {pt} failed: {res.stderr or res.stdout}")
        why = rp2_usb_access_problem()
        if why:
            log(why)

    return False


def find_esptool() -> Optional[List[str]]:
    """argv prefix that runs esptool: system binary, importable module, or PlatformIO's copy."""
    for name in ("esptool", "esptool.py"):
        found = shutil.which(name)
        if found:
            return [found]
    try:
        subprocess.run([sys.executable, "-m", "esptool", "version"],
                       capture_output=True, timeout=15, check=True)
        return [sys.executable, "-m", "esptool"]
    except Exception:
        pass
    for candidate in sorted(glob.glob(os.path.expanduser(
            "~/.platformio/packages/tool-esptoolpy*/esptool.py"))):
        if os.path.isfile(candidate):
            return [sys.executable, candidate]
    return None


def esp32_flash_plan(build_dir: str, env: str) -> List[tuple]:
    """
    [(offset, file)] for an ESP32 PlatformIO build.

    firmware.bin alone is not a bootable image -- without bootloader.bin and
    partitions.bin at their ESP-IDF offsets the chip lands in a reset loop.
    ESP32-S3/C3 put the bootloader at 0x0, the classic ESP32 at 0x1000.
    """
    merged = os.path.join(build_dir, "firmware-merged.bin")
    if os.path.isfile(merged):
        return [("0x0", merged)]

    boot_offset = "0x0" if re.search(r"esp32(s3|c3|c6)", env or "", re.I) else "0x1000"
    plan = []
    for name, offset in (("bootloader.bin", boot_offset), ("partitions.bin", "0x8000")):
        path = os.path.join(build_dir, name)
        if os.path.isfile(path):
            plan.append((offset, path))
    # boot_app0.bin resets `otadata` so the chip boots app0, where firmware.bin goes.
    # A release profile ships its own copy; a local build finds it in the framework
    # package. It matters since OTA: an image written over the air boots from the
    # OTHER slot, and a USB flash that skipped this file left otadata pointing there --
    # the board rebooted into the previous image (a Yahboom S3, 2026-10-07).
    for boot_app0 in [os.path.join(build_dir, "boot_app0.bin")] + sorted(glob.glob(os.path.expanduser(
            "~/.platformio/packages/framework-arduinoespressif32*/tools/partitions/boot_app0.bin"))):
        if os.path.isfile(boot_app0):
            plan.append(("0xe000", boot_app0))
            break
    firmware = os.path.join(build_dir, "firmware.bin")
    if os.path.isfile(firmware):
        plan.append(("0x10000" if plan else "0x0", firmware))
    return plan


ENV_PARTITION_OFFSET = "0x3FF000"   # the `env` row of firmware/common/partitions_lino.csv


def rp2_env_offset(env: str) -> Optional[int]:
    """Top-sector address the env block goes to on an RP2 board, or None.

    Deferred to scripts/mcu_env.py so the address is stated once: the firmware
    reads the sector arduino-pico reserves, and two copies of that arithmetic
    would be two chances to disagree with it.
    """
    sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
    try:
        import mcu_env as _mcu_env
        name = (env or "").replace("_lyrical", "").replace("_rolling", "")
        return _mcu_env.RP2_ENV_OFFSETS.get(name)
    except Exception as exc:
        log(f"could not resolve the RP2 env offset: {exc}")
        return None


def resolve_env_bin(args, prebuilt_dir: Optional[str]) -> Optional[str]:
    """The env block to write alongside an application image, built on demand.

    Used by both families. On ESP32 it lands in the `env` partition; on RP2 in
    the top flash sector arduino-pico reserves (see flash_env_via_picotool).

    The application image carries no Wi-Fi credentials and no agent, syslog or
    LiDAR-UDP address — those are site facts, and an image with them compiled in
    would work on one LAN only. They go into their own flash partition instead,
    so this generates the 4 KB block from the config directory's secrets.yaml at flash time.
    """
    if args.env_bin:
        return args.env_bin
    params = getattr(args, "params", None)
    if not prebuilt_dir and not params:
        return None          # a local build still has its own header values
    if prebuilt_dir:
        manifest_path = os.path.join(prebuilt_dir, "manifest.json")
        with open(manifest_path) as fh:
            manifest = json.load(fh)
        if "env_partition" not in manifest and not params:
            return None      # a serial profile has nothing to provision
        # --params wins. A prebuilt image was compiled for whichever robot the
        # build script happened to name, and its header fallbacks are that
        # robot's pins; for the board actually in front of the user the env is
        # not an override, it is the only true description of the hardware.
        params = params or manifest["config"]

    # A Wi-Fi robot needs its network before anything goes on the board: after this
    # flash it may leave the cable, and the placeholder SSID joins nothing.
    if params and has_radio(getattr(args, "env", "") or ""):
        sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
        import mcu_env
        if mcu_env.wifi_keys_missing(os.path.abspath(params)):
            log(f"❌ {mcu_env.WIFI_KEYS_MISSING}")
            sys.exit(1)
    # A Wi-Fi robot's env carries its OTA password, generated here on its first flash
    # when it has none: every write after this one comes over the air and must
    # authenticate. A serial robot gets none (its radio is off).
    if has_radio(getattr(args, "env", "") or ""):
        try:
            sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
            import mcu_env
            mcu_env.ensure_ota_password(os.path.abspath(params))
        except SystemExit:
            raise
        except Exception as exc:
            log(f"⚠️  could not set up an OTA password: {exc}")
    out = os.path.join(tempfile.gettempdir(), f"lino_env_{os.getpid()}.bin")
    cmd = [sys.executable, os.path.join(REPO_ROOT, "scripts", "mcu_env.py"), "build",
           "--params", os.path.abspath(params),
           "--board", getattr(args, "env", "") or "",
           "--out", out]
    # The image boots base (user, 2026-10-16: the tool is the boot escape's alone, firmware
    # tools.cpp toolSelect). `app=base` is still written: an older firmware on the board
    # reads the key, and one an older cockpit left naming a tool boots the robot again.
    cmd += ["--set", "app=base"]
    sensors = getattr(args, "sensors", None)
    if sensors and sensors != "config":
        cmd += ["--sensors", sensors]
    log("Building the env block (Wi-Fi keys + agent/syslog/lidar addresses)...")
    res = run_tool(cmd, timeout=30)
    if res.returncode == 3:      # mcu_env.MIXED_SIM_EXIT: refused, and said why above
        # Fatal, not "flash without an env": that would leave the board running the
        # previous robot's env, which is worse than not flashing at all.
        log("NEXT ACTION: a real robot simulates nothing -- turn every simulation toggle off "
            "(Sensors tab) and use Real mode; or run the whole robot in Sim mode. Nothing was written.")
        sys.exit(2)
    if res.returncode != 0 or not os.path.isfile(out):
        log("⚠️  could not build the env block; flashing the application only.")
        log("    The board will report a missing env partition over serial.")
        return None
    return out


# The ESP32 this port held at its last flash, as its banner said it (`uid`, the
# eFuse MAC with its bytes reversed: MAC a0:f2:62:f4:49:e0 prints uid=E049F462F2A0).
# esptool prints the chip's MAC right after connecting, before it uploads its stub
# or touches the flash, so a different chip is stopped there and nothing is written.
_ESP_EXPECTED_UID: Optional[str] = None


def uid_from_mac(mac: str) -> str:
    return "".join(reversed(mac.strip().split(":"))).upper()


def esp_identity_watch(line: str) -> Optional[str]:
    if not _ESP_EXPECTED_UID:
        return None
    m = re.search(r"\bMAC:\s*([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})", line)
    if not m:
        return None
    got = uid_from_mac(m.group(1))
    if got == _ESP_EXPECTED_UID:
        return None
    return (f"❌ [BOARD MISMATCH] the ESP32 on this port is uid={got} (MAC {m.group(1)}), "
            f"but this port's last flash was uid={_ESP_EXPECTED_UID}. esptool was stopped "
            f"before writing anything. If the board was replaced on purpose, flash again "
            f"with --new-board.")


def wait_for_port_return(port: str, before: str) -> bool:
    """Wait up to PORT_RETURN_WAIT_S for a re-enumerating board's node to come back.

    A native-USB ESP32-S3 drops off the bus on every esptool reset. Inside a
    container its node returns only after the host re-attaches it, and behind a
    chain of hubs that took ~3 s (a bench host, 2026-10-05: three re-enumerations in 3 s);
    both fallback attempts started at once, found no port and the flash failed,
    twice in a row, while the board was fine.
    """
    if not port or os.path.exists(port):
        return bool(port)
    log(f"{port} is not present; waiting up to {PORT_RETURN_WAIT_S:.0f}s for it to come back before {before}...")
    deadline = time.time() + PORT_RETURN_WAIT_S
    while time.time() < deadline and not os.path.exists(port):
        time.sleep(0.25)
    if not os.path.exists(port):
        log(f"{port} did not come back; {before} will fail")
        return False
    time.sleep(0.5)                      # let the CDC driver finish its line setup
    log(f"{port} is back")
    return True


def esptool_before(port: str) -> list:
    """`--before usb-reset` for a native-USB ESP32-S3, nothing for a bridge board.

    esptool picks its reset sequence from the USB ids it reads in sysfs for the
    port name. Inside a container the tty is a bind mount, so /sys/class/tty/<name>
    is whatever the HOST calls that name -- on a bench host (2026-10-05) the cell's ttyACM0
    was the host's Pico 2 W, esptool used the classic UART reset on the S3's
    USB-Serial/JTAG, the board dropped off the bus, and every attempt failed with
    "Could not configure port: Input/output error". mcu_identity resolves the tty by
    device number, so it knows the real board; tell esptool rather than let it guess.
    """
    family, chip, _ = mcu_identity.identify_port(port)
    if family == "esp32s3" and "Native USB" in (chip or ""):
        log(f"    {chip}: esptool --before usb-reset")
        return ["--before", "usb-reset"]
    return []


def flash_via_esptool(build_dir: str, env: str, port: str, baud: int, timeout: int = 300,
                      env_bin: Optional[str] = None) -> bool:
    """Write an ESP32 build with esptool. The only way this script touches an ESP32."""
    esptool_argv = find_esptool()
    if not esptool_argv:
        log("esptool not found. Install it with: pip install esptool")
        return False

    plan = esp32_flash_plan(build_dir, env)
    if env_bin and os.path.isfile(env_bin):
        plan.append((ENV_PARTITION_OFFSET, env_bin))
    if not plan:
        log(f"No .bin images found in {build_dir} — was the firmware built?")
        return False

    cmd = esptool_argv + ["--port", port, "--baud", str(baud)] + esptool_before(port) + ["write_flash", "-z"]
    for offset, path in plan:
        cmd += [offset, path]
        log(f"    {offset} <- {os.path.basename(path)}")
    res = run_tool(cmd, timeout=timeout, watch=esp_identity_watch)
    return res.returncode == 0


def rp2_reboot_into_app(env: str) -> bool:
    """Leave BOOTSEL and start the application again.

    `picotool load` without `-x` does not run anything, so an --env-only write
    finishes with the board sitting in BOOTSEL: the tty is gone, the agent has
    nothing to talk to, and the robot looks dead for a reason that has nothing to
    do with what was written. The application load path never needed this because
    it passes `-x`.

    `picotool reboot -f` reaches the board here for the same reason the write did
    -- it is in BOOTSEL, which is the one state whose USB interface accepts it.
    This is NOT the `reboot -f -u` that cannot reach a RUNNING board (AGENTS.md
    §6): that fails because our firmware exposes no picotool reset interface, and
    it is the opposite situation.
    """
    # No --family here: `picotool reboot` (2.x) takes only the device-selection
    # options, and the family variant used to be tried first, so every env-only
    # write ended with two `ERROR: unexpected option` blocks before the plain
    # form succeeded. The family filter belongs to `load`, where it stops an
    # image built for one RP2 landing on the other.
    target = write_target("reboot")
    if target is None:
        return False
    forced = [] if target else ["-f"]
    for pt in find_picotool_binaries():
        for cmd in ([pt, "reboot"] + forced + target,
                    ["sudo", "-n", pt, "reboot"] + forced + target):
            if run_tool(cmd, timeout=15).returncode == 0:
                log("✅ board rebooted into the application")
                return True
    log("⚠️  could not reboot the board out of BOOTSEL; press RESET or replug it.")
    return False


def esp32_reset_into_app(port: str, baud: int) -> bool:
    """Start the application again after a write. See mcu_probe.esp32_boot_app().

    One implementation, because the failure is the same one in both places: a
    serial open can leave this board in the ROM download mode, and nothing
    downstream can tell that from a board that simply booted too fast to be
    heard. Kept as a named wrapper so the flash path reads like its RP2
    counterpart, rp2_reboot_into_app().
    """
    try:
        sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
        import mcu_probe
    except Exception as exc:
        log(f"⚠️  cannot reset the board ({exc}); press EN or replug it "
            f"if the robot stays silent.")
        return False
    if mcu_probe.esp32_boot_app(port, baud):
        return True
    log(f"⚠️  could not pulse EN on {port}; press EN or replug it "
        f"if the robot stays silent.")
    return False


def flash_env_via_esptool(env_bin: str, env: str, port: str, baud: int,
                          timeout: int = 60) -> bool:
    """Write ONLY the `env` partition on an ESP32, leaving the application alone.

    This is the cheap operation the whole one-image design is built around
    (AGENTS.md §5): changing the robot's pins, its transport, its credentials or
    which application it boots is a 4 KB write here, and the application image is
    not touched -- not rebuilt, not restaged, not rewritten. esptool addresses
    the partition directly, so nothing else on the chip is read or erased.
    """
    esptool_argv = find_esptool()
    if not esptool_argv:
        log("esptool not found. Install it with: pip install esptool")
        return False
    cmd = esptool_argv + ["--port", port, "--baud", str(baud)] + esptool_before(port) + ["write_flash", "-z",
                          ENV_PARTITION_OFFSET, env_bin]
    log(f"    {ENV_PARTITION_OFFSET} <- {os.path.basename(env_bin)} (env partition only)")
    return run_tool(cmd, timeout=timeout, watch=esp_identity_watch).returncode == 0


def print_failure_troubleshooting(target_name: str, env: str, port: str, uf2_path: str):
    """Output comprehensive, prominent troubleshooting guidance to help user resolve hardware flash failures."""
    print("\n" + "=" * 80, flush=True)
    print(f"❌ [FLASH FAILED] Microcontroller Firmware Upload Failed for Target '{target_name}'", flush=True)
    print(f"   Environment: {env} | Port: {port}", flush=True)
    print("=" * 80, flush=True)
    why = rp2_usb_access_problem() if mcu_identity.env_family(env) in ("pico", "pico2") else None
    if why:
        print(f"   {why}", flush=True)
    print("⛔ HALTING EXECUTION: Cockpit will NOT proceed to bringup or ROS 2 navigation!", flush=True)
    print("   Starting bringup without valid firmware causes agent timeouts and hardware faults.", flush=True)

    print("-" * 80, flush=True)
    print("📋 REQUIRED USER ACTION TO RESOLVE FLASHING:", flush=True)

    # One line the cockpit can lift into a banner: the single thing to do
    # next. The numbered steps below are the long form.
    if is_pico_family(env):
        print("NEXT ACTION: Unplug the board, hold BOOTSEL, plug it back in, release BOOTSEL, then press Start again.", flush=True)
    elif is_esp_family(env):
        print(f"NEXT ACTION: Unplug and replug the USB cable (or hold BOOT, tap EN, release BOOT), check {port} exists, then press Start again.", flush=True)
    else:
        print(f"NEXT ACTION: Unplug and replug the USB cable, check {port} exists, then press Start again.", flush=True)

    if is_pico_family(env):
        print(f"\n👉 For Raspberry Pi Pico / Pico 2 (RP2040 / RP2350):", flush=True)
        print("   1. UNPLUG the USB cable from the Pico board.", flush=True)
        print("   2. Press and HOLD the white 'BOOTSEL' button on the board.", flush=True)
        print("   3. While holding 'BOOTSEL', PLUG the USB cable back into the computer.", flush=True)
        print("   4. RELEASE the 'BOOTSEL' button.", flush=True)
        print("      • The Pico will enter ROM Bootloader mode and appear as a USB drive", flush=True)
        print("        named 'RPI-RP2' (RP2040) or 'RP2350' (RP2350).", flush=True)
        if os.path.exists(uf2_path):
            print(f"   5. Manual Drag & Drop Option:", flush=True)
            print(f"      • Copy the compiled firmware directly to the mounted drive:", flush=True)
            print(f"        cp {uf2_path} /media/$USER/RPI-RP2/   (or RP2350)", flush=True)
        print("   6. Container / Distrobox Environment Check:", flush=True)
        print("      • Ensure USB devices are passed into Distrobox: verify with 'lsusb' or 'ls /dev/ttyACM*'.", flush=True)
        print("      • Fix device permissions: 'sudo chmod 666 /dev/ttyACM*'.", flush=True)
        print("   7. Confirm which mode the board is in — the PID is the same either way:", flush=True)
        print("      lsusb -d 2e8a: -v | grep bInterfaceClass", flush=True)
        print("      • Communications / CDC  -> running the application, a tty exists", flush=True)
        print("      • Mass Storage / Vendor -> BOOTSEL, picotool can load", flush=True)
        print("   8. Click 'Start 1-Click' or 'Flash MCU' once plugged in!", flush=True)

    elif is_esp_family(env):
        print(f"\n👉 For ESP32 / ESP32-S3 / GenDrv Board:", flush=True)
        print("   1. UNPLUG and RE-PLUG the USB cable to reset the USB-UART bridge.", flush=True)
        print("   2. Manual Download Mode:", flush=True)
        print("      • Press and HOLD the 'BOOT' (GPIO0) button on the board.", flush=True)
        print("      • Press and release the 'EN' (or 'RST') reset button.", flush=True)
        print("      • Release the 'BOOT' button. (The ESP32 is now in bootloader mode).", flush=True)
        print(f"   3. Check Port Existence & Permissions:", flush=True)
        print(f"      • Verify port: ls -l {port} or ls -l /dev/ttyUSB*", flush=True)
        print(f"      • Grant access: sudo chmod 666 {port}", flush=True)
        print("      • Ensure dialout group membership: sudo usermod -aG dialout $USER", flush=True)
        print("   4. Verify the USB cable supports data (not power-only).", flush=True)
        print("   5. Re-run 'Start 1-Click' or 'Flash MCU' in Cockpit!", flush=True)
    else:
        print(f"\n👉 General Microcontroller Recovery:", flush=True)
        print("   1. Unplug and replug the USB cable.", flush=True)
        print("   2. Check serial port connection: 'ls -l /dev/ttyACM* /dev/ttyUSB*'.", flush=True)
        print(f"   3. Ensure permissions: 'sudo chmod 666 {port}'.", flush=True)
        print("   4. Re-run flashing once re-connected.", flush=True)

    print("=" * 80 + "\n", flush=True)



# Which RP2 configs promise a wireless chip. The family is four images now:
# pico/pico2 are built from board rpipico/rpipico2 (no -DPICO_CYW43_SUPPORTED,
# no radio code, enumerate as "Pico"/"Pico 2"); picow/pico2w from
# rpipicow/rpipico2w (with -DPICO_CYW43_SUPPORTED, enumerate as "Pico W"/
# "Pico 2W"). The banner's radio= is still the only evidence of a radio that
# is really there -- the chip answering over its SPI link
# (firmware/src/main.cpp:radioField); a W image on a non-W board answers
# radio=none, and arduino-pico calls it a W when it cannot tell. User,
# 2026-10-13: "every non-W module will read as W. we have to check spi wifi to
# verify."
RADIO_MCUS = {"picow", "pico2w", "xrp"}
NO_RADIO_MCUS = {"pico", "pico2"}


def radio_mismatch(mcu: Optional[str], radio: Optional[str]) -> Optional[str]:
    """Why the board's radio contradicts the config's MCU, or None when it does not (or
    when either side says nothing: an older image has no radio= field)."""
    m = (mcu or "").strip().lower()
    r = (radio or "").strip().lower()
    if not m or not r:
        return None
    answered = r.startswith("cyw")
    if m in RADIO_MCUS and not answered:
        return (f"[NO RADIO] the config's mcu is '{m}', a board with a CYW43, but this board's "
                f"radio did not answer (radio={radio}): it is not a W. Its LED (pin 64) and Wi-Fi "
                f"cannot work -- use the plain '{'pico2' if m in ('pico2w', 'xrp') else 'pico'}' config.")
    if m in NO_RADIO_MCUS and answered:
        return (f"[IS A W] the config's mcu is '{m}', a board without a radio, but a CYW43 answered "
                f"(radio={radio}): this is a W. Its led 25 would drive the radio's chip select -- "
                f"use the '{m}w' config.")
    return None


def config_mcu(params: Optional[str]) -> Optional[str]:
    """base_controller.mcu of a robot config, or None."""
    if not params:
        return None
    try:
        import yaml
        with open(params) as fh:
            return ((yaml.safe_load(fh) or {}).get("base_controller") or {}).get("mcu")
    except Exception:
        return None


def record_stamp(env: str, port: str, app: Optional[str], env_bin: Optional[str],
                 params: Optional[str], baud: int, app_written: bool,
                 prebuilt_dir: Optional[str] = None):
    """Write down what this host just put on the board, and try to hear it back.

    This is the other half of scripts/mcu_probe.py. The board announces itself at
    boot -- `[fw] linorobot2_hardware app=... built=... git=...` -- and a flash is
    the one moment the host knows a reboot is about to happen, so it is the one
    moment the banner can be caught reliably. Catching it turns the stamp from
    "what I believe I wrote" into "what the board says it is running".

    If the banner is missed (the port takes a moment to re-enumerate and the line
    is printed within milliseconds of boot), the stamp still records what was
    written, flagged as unconfirmed. Recording nothing would send the next run
    back to reflashing blind, which is the behaviour this whole mechanism exists
    to end.
    """
    try:
        sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
        import mcu_probe
        import cockpit_paths
    except Exception as exc:
        log(f"(no stamp recorded: {exc})")
        return

    # The banner is printed at the APPLICATION's rate, not the upload rate this
    # function is handed. The pipeline caps uploads at 921600 (FLASH_BAUD_CEILING),
    # and on a board whose runtime rate is higher -- the GenDrv runs 1.5 Mbaud --
    # every listen below was at the wrong rate: the banner was noise, the stamp
    # said banner_confirmed: false on every GenDrv flash, and the comment further
    # down ("still nothing at the application's baud") described a listen that
    # never happened. The bare ESP32 only ever worked because both rates are
    # 921600 there. The robot config names the runtime rate; mcu_env writes the
    # env's `baud` from the same key.
    app_baud = int(baud)
    try:
        import yaml
        if params and os.path.isfile(params):
            with open(params, encoding="utf-8") as fh:
                _rate = ((yaml.safe_load(fh) or {}).get("base_controller") or {}).get("baudrate")
            if _rate:
                app_baud = int(_rate)
    except Exception:
        pass

    stamp = dict(mcu_probe.read_stamp(env, port))
    # prebuilt_dir MATTERS. local_build() answers "what would this machine
    # flash", and without the directory it answers for the source tree -- which
    # inside the published Docker image has no .git at all, so it returns
    # git="unknown". Stamping that after writing a release image makes the very
    # next probe compare "unknown" against the manifest's revision, call the
    # board stale, and reflash it. Every run. On an RP2 that is merely a wasted
    # minute (picotool leaves the board running either way); on an ESP32 it is
    # fatal, because the re-flash leaves the board not running and bringup then
    # finds no /odom, no /imu/data and no /scan.
    local = mcu_probe.local_build(env, prebuilt_dir)
    if app_written:
        stamp["git"] = local.get("git")
        # The distro is a property of the IMAGE and only of the image, so it is
        # recorded only when the image was actually written -- an --env-only
        # write must not restamp it (§10).
        stamp["distro"] = local.get("distro")
        stamp["built"] = local.get("artifact_built") or time.strftime("%Y-%m-%d")
        stamp["artifact_sha256"] = local.get("artifact_sha256")
    stamp["app"] = app or stamp.get("app") or "base"
    stamp["env"] = env
    stamp["port"] = port
    # Where this board physically is, so a later run can still name it when the
    # board is sitting in BOOTSEL and has no tty to be resolved through.
    if _TARGET_USB_PATH:
        stamp["usb_path"] = _TARGET_USB_PATH
    if _APP_USB_SERIAL:
        stamp["usb_serial"] = _APP_USB_SERIAL
    if env_bin and os.path.isfile(env_bin):
        stamp["env_sha256"] = hashlib.sha256(open(env_bin, "rb").read()).hexdigest()
    elif params:
        try:
            # The USER's secrets, resolved the one way they are ever resolved
            # (AGENTS.md: never build the config path anywhere else). Hashing
            # the repo's config/secrets.yaml -- a file that does not exist in a
            # clean tree -- recorded a digest no probe could ever match.
            digest, _ = mcu_probe.env_digest(
                os.path.abspath(params), cockpit_paths.secrets_path(),
                app or "base")
            stamp["env_sha256"] = digest
        except Exception:
            pass

    # The board re-enumerates after a flash; wait for the node to come back
    # before opening it, then listen briefly for the banner.
    # The board prints its banner within milliseconds of USB coming up, and the
    # device node appears at enumeration -- so the only way to catch it is to
    # poll hard for the node and open immediately. At 0.5 s the line was always
    # already gone; at 20 ms it is usually there. Missing it is not fatal (the
    # stamp still records what was written) but catching it is the difference
    # between "what I believe I wrote" and "what the board says it is running".
    banner = {}
    deadline = time.time() + 15
    while time.time() < deadline and not os.path.exists(port):
        time.sleep(0.02)
    if os.path.exists(port):
        captured = mcu_probe.listen_for_banner(port, app_baud, 6.0)
        banner = mcu_probe.parse_banner(captured)
    # A missed banner on an ESP32 is not cosmetic. esptool's own reset does not
    # start the application on every board, and a board that never started is
    # indistinguishable, from here, from a board that merely printed too early.
    # So ask it again the one way that always works, rather than recording a
    # guess and handing bringup a board that is not running.
    if not banner and app_written and is_esp_family(env) and os.path.exists(port):
        log("no banner yet — pulsing EN to start the application...")
        if esp32_reset_into_app(port, app_baud):
            captured = mcu_probe.listen_for_banner(port, app_baud, 8.0)
            banner = mcu_probe.parse_banner(captured)
    # Still nothing at the application's baud. An ESP32 that never reaches
    # setup() says why at the ROM's 115200 -- a flash-size mismatch, a panic
    # backtrace, a bootloader that cannot find the app -- and a listener at
    # 921600 hears that as silence. Listen there once, after one more reset,
    # and put the ROM's own words in the log instead of "no banner". This is
    # exactly what the Yahboom S3 said while the 8 MB-header image rebooted on
    # its 4 MB module: nothing at 921600, the whole story at 115200.
    rom_lines = []
    if not banner and app_written and is_esp_family(env) and os.path.exists(port) and app_baud != 115200:
        rom = mcu_probe.listen_for_banner(port, 115200, 3.0, reset=True)
        rom_lines = rom_boot_lines(rom)
        if rom_lines:
            log("no application banner; the ROM/bootloader at 115200 says:")
            for line in rom_lines:
                log(f"   | {line}")
            if any("Rebooting" in l or "assert failed" in l or "Guru Meditation" in l or "Probe failed" in l for l in rom_lines):
                log("   The board is in a boot loop: the image was written but the application does not start.")
    if banner:
        log(f"Board reports: linorobot2_hardware app={banner['app']} "
            f"distro={banner.get('distro') or 'unstated'} "
            f"built={banner['built']} git={banner['git']}"
            + (f" {banner['id_kind']}={banner['board_id']}"
               if banner.get("board_id") else ""))
        # Everything else the board said while booting -- which sensors answered
        # on the bus, which drivers it enabled, why it last reset. This is the
        # operator's only view of it on a USB-CDC board: the port disappears on
        # reboot, so a monitor cannot be attached across it, and these lines are
        # printed in the first milliseconds after it comes back.
        for line in captured.splitlines():
            line = line.strip()
            if line.startswith(("[i2c]", "[boot]", "[sensors]", "[imu]", "[mag]")):
                log(f"  | {line}")
        stamp.update({"git": banner["git"], "built": banner["built"],
                      "app": banner["app"], "banner_confirmed": True})
        # Only if the board stated one. A board running an image older than the
        # distro field says nothing here, and inventing the value this host
        # happens to build would be the one thing the banner exists to prevent.
        if banner.get("distro"):
            stamp["distro"] = banner["distro"]
        # Which board this is, as the board itself says. Recorded under the key
        # it used: `uid` is the silicon's own id, `flashid` only the external
        # flash chip's (an RP2040 has nothing else). Keeping them apart is the
        # point -- a flash swap must never read as the same chip, nor a chip
        # swap as the same board. Absent when the image predates the field.
        if banner.get("board_id"):
            stamp["board_id"] = banner["board_id"]
            stamp["id_kind"] = banner["id_kind"]
            # A Wi-Fi robot leaves the cable after this flash, and from then on it is
            # found by name: robot -> this uid -> the address its syslog banner comes
            # from. Heard over USB just now, so this is the one certain moment.
            if banner["id_kind"] == "uid" and is_esp_family(env) and params_wifi_transport(params):
                try:
                    import mcu_env
                    import wifi_boards
                    name = mcu_env.robot_name_of(mcu_env.load_yaml(params), params)
                    ip_m = re.search(r"\bip=(\d+\.\d+\.\d+\.\d+)", captured or "")
                    ip = ip_m.group(1) if ip_m else detect_wifi_address(banner["board_id"], params)
                    wifi_boards.remember_robot(name, banner["board_id"], env, ip)
                    log(f"Wi-Fi robot '{name}' is board uid={banner['board_id']}"
                        + (f", on Wi-Fi at {ip}" if ip else
                           " (not on Wi-Fi yet: its address is learned when it first answers)")
                        + ": it can be unplugged now and is written over the air from here on.")
                except Exception as exc:
                    log(f"⚠️  could not record which board '{params}' is: {exc}")
    else:
        stamp["banner_confirmed"] = False
        log("(the board did not print a boot banner in time — the stamp records "
            "what was written, not what was heard)")
    radio_problem = None
    if banner and banner.get("radio"):
        stamp["radio"] = banner["radio"]
        log(f"Board radio: {banner['radio']}")
        radio_problem = radio_mismatch(config_mcu(params), banner["radio"])
    mcu_probe.write_stamp(env, port, stamp)
    log(f"Recorded {mcu_probe.stamp_path(env, port)}")
    if radio_problem:
        log(f"❌ {radio_problem}")
        return False
    # The board must be running what was just written. A release profile names its
    # commit exactly, so a banner with another one means the write did not take: on
    # 2026-10-07 a USB flash after an OTA update left otadata on the other slot and the
    # board rebooted into the previous image, while this function recorded it as done.
    # A local build only warns: the tree can move after it was built.
    if app_written and banner.get("git") and local.get("git") and banner["git"] != local.get("git"):
        if prebuilt_dir:
            log(f"❌ [NOT THE NEW IMAGE] the board reports git={banner['git']} after a flash of "
                f"{local.get('git')}: it is running another image than the one just written.")
            return False
        log(f"⚠️  the board reports git={banner['git']}, this tree is {local.get('git')}.")
    return True


def main() -> int:
    parser = argparse.ArgumentParser(description="Intelligent Microcontroller Firmware Flasher & Recovery Engine")
    parser.add_argument("--firmware-dir", "--target-dir", dest="firmware_dir", default="firmware",
                        help="Path to the firmware project (there is one: `firmware`)")
    parser.add_argument("--env", default="pico2", help="PlatformIO environment (e.g. pico2, esp32)")
    parser.add_argument("--port", default="/dev/ttyACM0", help="Serial port of the base controller")
    parser.add_argument("--new-board", action="store_true",
                        help="the board on this port was replaced on purpose: do not hold it to "
                             "the identity the port's last flash recorded")
    parser.add_argument("--baud", type=int, default=921600, help="Upload baudrate")
    parser.add_argument("--sensors", choices=("config", "sim", "real"), default=None,
                        help="force the env's sensor flags: sim simulates everything "
                             "whatever the config says, real is the opposite, config "
                             "(default) lets the YAML stand. The status LED is never touched.")
    parser.add_argument("--app", choices=["base"], default="base",
                        help="the application the image boots: base, the robot firmware (the "
                             "only one; the test tool is opened at boot with the escape -- "
                             "scripts/lino_tool.py). Written as the `app` key of the env block.")
    # No default board name here. It used to be "pico2", so a hand-run flash of any
    # other board announced "Flashing firmware: pico2" and "flashed successfully to
    # pico2" while writing an ESP32 (seen on the bench, 2026-09-18, flashing the
    # release esp32 image). The env IS the board (AGENTS.md: base_controller.name
    # doubles as the PlatformIO env), and --prebuilt sets it from the manifest, so
    # it is the honest fallback; the pipeline and the supervisor still pass the
    # robot's own controller name.
    parser.add_argument("--firmware-name", "--target-name", dest="firmware_name", default=None,
                        help="Name used in telemetry and diagnostics (base controller or "
                             "sub-firmware; default: the PlatformIO env being flashed)")
    parser.add_argument("--skip-mcu-check", action="store_true",
                        help="Write the image even when the USB bus says the board is "
                             "different silicon than this env builds for")
    parser.add_argument("--prebuilt", metavar="PROFILE",
                        help="Flash the ready-made images in firmware/prebuilt/<PROFILE> "
                             "instead of a local build. No toolchain needed: nothing is "
                             "compiled and PlatformIO is never invoked. Sets --env from "
                             "the profile's manifest.json.")
    parser.add_argument("--env-bin", metavar="PATH",
                        help="U-Boot-style env block to write alongside an ESP32 image "
                             "(scripts/mcu_env.py). Holds the Wi-Fi keys and the agent, "
                             "syslog and lidar_udp addresses, which are deliberately not "
                             "in the application image. Defaults to building one from "
                             "<config dir>/secrets.yaml when the profile needs Wi-Fi.")
    parser.add_argument("--params", metavar="CONFIG",
                        help="Robot config the env block should describe (default: the one "
                             "the image was built from). This matters for a prebuilt image: "
                             "the env carries the pin matrix, so flashing the generic esp32 "
                             "image onto a Waveshare General Driver means naming "
                             "gendrv_config.yaml here — otherwise the board is "
                             "described by somebody else's wiring.")
    parser.add_argument("--build-dir", metavar="DIR",
                        help="Where the artifacts are, when they are not in "
                             "<firmware-dir>/.pio/build/<env> (a directory of files "
                             "built elsewhere, for instance).")
    parser.add_argument("--env-only", action="store_true",
                        help="Write ONLY the env block and leave the application alone. "
                             "This is the config-changed / switch-application case "
                             "(AGENTS.md §5): 4 KB instead of a whole image, and the "
                             "firmware on the board is not touched. Note it still needs "
                             "BOOTSEL on an RP2 board -- every write to RP2 flash does -- "
                             "so it is cheap in time and in risk-to-the-image, but not in "
                             "the 1200-baud touch. On ESP32 it costs nothing at all.")
    parser.add_argument("--app-only", action="store_true",
                        help="Write ONLY the application image and leave the env block "
                             "alone. A full flash writes the env FIRST -- it carries the "
                             "robot's Wi-Fi keys -- and then the app, so the board is back "
                             "on the network before the new image lands. Use this only to "
                             "re-run an application write on a board whose env is already "
                             "correct: a blank env plus an image without compiled-in Wi-Fi "
                             "credentials strands the board off the network.")
    parser.add_argument("--build", action="store_true",
                        help="Compile with `pio run` before flashing. Off by default: build and "
                             "flash are separate steps (see docs/flashing.md).")
    parser.add_argument("--no-build", action="store_true",
                        help=argparse.SUPPRESS)  # accepted for backwards compatibility; flashing never builds
    parser.add_argument("--ota", action="store_true",
                        help="Write an ESP32/ESP32-S3 Wi-Fi robot over the air even though its "
                             "USB port is present (without it, over the air is chosen only when "
                             "the port is absent). Needs --params.")
    parser.add_argument("--timeout", type=int, default=90, help="Timeout for a single upload attempt, in seconds")
    parser.add_argument("--total-timeout", type=int, default=600,
                        help="Budget for the whole flash including every recovery stage, in seconds")
    args = parser.parse_args()
    set_deadline(args.total_timeout)
    # A /dev/serial/by-id/... path is accepted anywhere a tty is: it is the only
    # name that follows a board across reboots and plug order (two Picos on one
    # bench swapped ttyACM numbers overnight). Everything downstream -- lsof,
    # esptool, picotool, the agent -- gets the node it points at.
    _real_port = mcu_identity.resolve_port(args.port)
    if _real_port != args.port:
        log(f"port {args.port} -> {_real_port}")
        args.port = _real_port
    # The 8x8 ToF on USB enumerates as a Raspberry Pi Pico. A port a robot config names as
    # its ToF (base_controller.tof.usb_port) is never flashed: robot firmware there would
    # replace the sensor's own (recoverable only by copying DFRobot's UF2 back).
    try:
        import tof_matrix
        if args.port and tof_matrix.is_claimed_tof(args.port):
            log(f"[NOT A BOARD] {args.port} is the 8x8 ToF a robot config names "
                f"(base_controller.tof.usb_port), not an MCU: refusing to flash it")
            return 1
    except ImportError:
        pass



    firmware_dir = os.path.abspath(os.path.join(REPO_ROOT, args.firmware_dir) if not os.path.isabs(args.firmware_dir) else args.firmware_dir)

    # A prebuilt profile replaces the build directory outright. The artifacts sit
    # flat in firmware/prebuilt/<profile>/ rather than under .pio/build/<env>/,
    # so that a user who has never installed PlatformIO can still flash a board.
    prebuilt_dir = None
    if args.prebuilt:
        prebuilt_dir = os.path.join(REPO_ROOT, "firmware", "prebuilt", args.prebuilt)
        manifest_path = os.path.join(prebuilt_dir, "manifest.json")
        if not os.path.isfile(manifest_path):
            log(f"❌ No prebuilt profile '{args.prebuilt}' — {manifest_path} is missing.")
            root = os.path.join(REPO_ROOT, "firmware", "prebuilt")
            available = sorted(d for d in os.listdir(root)
                               if os.path.isdir(os.path.join(root, d))) if os.path.isdir(root) else []
            log("   Available: " + (", ".join(available) if available else "(none built yet)"))
            return 1
        with open(manifest_path) as fh:
            manifest = json.load(fh)
        args.env = manifest["pio_env"]
        args.build = False
        args.firmware_name = args.firmware_name or args.prebuilt
        log(f"Prebuilt profile '{args.prebuilt}': {manifest.get('description', '')}")
        log(f"   built {manifest.get('built')} from commit {manifest.get('commit')}")
        # The shipped checksums are the only evidence the files are the ones that
        # were built; a truncated download would otherwise be flashed happily.
        for entry in manifest["files"]:
            path = os.path.join(prebuilt_dir, entry["name"])
            if not os.path.isfile(path):
                log(f"❌ {entry['name']} missing from {prebuilt_dir}")
                return 1
            digest = hashlib.sha256(open(path, "rb").read()).hexdigest()
            if digest != entry["sha256"]:
                log(f"❌ {entry['name']} does not match its manifest checksum.")
                return 1
        log(f"   ✅ {len(manifest['files'])} artifacts match their checksums")

    # The Arduino UNO Q's STM32 has no USB: everything goes over SWD, and none of the
    # USB identity, BOOTSEL or port handling below applies.
    if is_unoq_family(args.env):
        return flash_unoq(args, prebuilt_dir)

    # A board this port has flashed over USB is ON USB, even when its node is gone for
    # a moment: the probe just reset it, it re-enumerated within a second on the host,
    # and a cell's passthrough re-adds the node seconds later. Going over the air then
    # cannot work -- a Wi-Fi leg parks its board on a serial env, so it is not on the
    # network -- and four S3 Wi-Fi legs of one gate failed exactly so, [NO BOARD]
    # before anything ran. Wait for the port first; a robot that has really left the
    # cable costs PORT_RETURN_S once.
    if is_esp_family(args.env) and params_wifi_transport(args.params) and not args.ota:
        wait_for_stamped_port(args)

    # A Wi-Fi robot that has left the USB cable (or --ota): everything below is USB.
    # Only an ESP32/ESP32-S3 carries micro-ROS over Wi-Fi; an RP2's radio is off.
    if is_esp_family(args.env) and params_wifi_transport(args.params) and (
            args.ota or not os.path.exists(args.port)):
        if args.build:
            build_proc = run_tool(["pio", "run", "-d", os.path.abspath(os.path.join(REPO_ROOT, args.firmware_dir)),
                                   "-e", args.env], timeout=900)
            if build_proc.returncode != 0:
                log(f"❌ Build failed (exit {build_proc.returncode}); nothing was written.")
                return 1
        ota_build_dir = prebuilt_dir or (os.path.join(REPO_ROOT, args.build_dir) if args.build_dir
                                         else os.path.join(REPO_ROOT, args.firmware_dir, ".pio", "build", args.env))
        return flash_over_air(args, prebuilt_dir, ota_build_dir)
    if getattr(args, "ota", False):
        log("❌ --ota is for an ESP32/ESP32-S3 robot whose config sets the Wi-Fi (udp4) transport.")
        return 1

    # Pin the flash to one physical board -- its port, and its identity -- while
    # the tty still exists to say which one it is. Must happen before anything
    # touches the port, and after a prebuilt's manifest has named the env: the
    # stamp is filed under the env, and before the manifest args.env is still
    # the default ("pico2"), so a prebuilt flash read some other env's stamp.
    global _ESP_EXPECTED_UID
    if is_pico_family(args.env):
        try:
            remember_usb_path(args.port, stamp_path=stamped_usb_path(args.env, args.port),
                              stamp={} if args.new_board else stamp_for(args.env, args.port))
        except BoardSwapped as e:
            log(f"❌ [WRONG BOARD] {e}")
            return 1
    if is_esp_family(args.env) and not args.new_board:
        st = stamp_for(args.env, args.port)
        if st.get("id_kind") == "uid" and st.get("board_id"):
            _ESP_EXPECTED_UID = str(st["board_id"]).upper()
            log(f"board identity on record: uid={_ESP_EXPECTED_UID}")

    # Nothing is written to a board the USB bus says is different silicon.
    #
    # This lives HERE, not only in one_click_pipeline.py, because the pipeline is
    # not the only way to reach a flash: the Cockpit's "Flash MCU" button builds a
    # flash_mcu.py command directly (web/backend/main.py), and the script is a
    # documented CLI in its own right. A check that guards one entry point is a
    # check that the other entry points walk around.
    #
    # Only decisive evidence stops a flash. An RP2040/RP2350 is itself the USB
    # device, so 2e8a:<pid> names the silicon outright -- in the application and
    # in BOOTSEL alike. A classic ESP32 answers through a CP2102/CH340/FTDI,
    # which identifies the BRIDGE and says nothing about the chip behind it, so
    # that case never blocks. See scripts/mcu_identity.py.
    if not args.skip_mcu_check:
        expected = mcu_identity.env_family(args.env)
        family, chip, decisive = mcu_identity.identify_target(args.port)
        if mcu_identity.mismatch(expected, family, decisive):
            exp = mcu_identity.FAMILY_LABEL.get(expected, expected)
            got = mcu_identity.FAMILY_LABEL.get(family, family)
            log("")
            log("=" * 78)
            log(f"❌ [MCU MISMATCH] '{args.env}' builds for {exp}, but the board is {got}.")
            log("=" * 78)
            log(f"   Detected: {chip}")
            log(f"   Asked to flash: env '{args.env}' on {args.port}")
            log("")
            log(f"   Nothing has been written. An image built for {exp} does not belong on")
            log(f"   {got} silicon.")
            log("   Use the env that matches the board, or --skip-mcu-check to override.")
            log("=" * 78)
            return 1
        if family and decisive:
            log(f"Board on the bus: {chip} — matches '{args.env}'.")

    explicit_build_dir = None
    if args.build_dir:
        explicit_build_dir = (args.build_dir if os.path.isabs(args.build_dir)
                              else os.path.join(REPO_ROOT, args.build_dir))
        if not os.path.isdir(explicit_build_dir):
            log(f"❌ --build-dir {explicit_build_dir} does not exist.")
            return 1
    uf2_path = (os.path.join(prebuilt_dir, "firmware.uf2") if prebuilt_dir
                else os.path.join(explicit_build_dir or
                                  os.path.join(firmware_dir, ".pio", "build", args.env),
                                  "firmware.uf2"))

    log("==================================================================")
    args.firmware_name = args.firmware_name or args.env
    log(f"🚀 Flashing firmware: {args.firmware_name} ({args.env})")
    log(f"   Firmware Dir: {firmware_dir}")
    log(f"   Port: {args.port} | Baud: {args.baud}")
    log(f"   Attempt timeout: {args.timeout}s | Total budget: {args.total_timeout}s")
    log("==================================================================")

    # Step 1: Pre-flash Port Release (Directive 6)
    log(f"Ensuring serial port {args.port} is released from micro-ROS agent and active monitors...")
    release_serial_port(args.port)
    ensure_port_permissions(args.port)

    # Step 2a: Optional compile. `pio run` only ever builds -- it is never given
    # a -t upload target, so PlatformIO never opens the serial port.
    if args.build:
        build_cmd = ["pio", "run", "-d", firmware_dir, "-e", args.env]
        log(f"Building: {' '.join(build_cmd)}")
        build_proc = run_tool(build_cmd, timeout=900)
        if build_proc.returncode != 0:
            log(f"❌ Build failed (exit {build_proc.returncode}); nothing was flashed.")
            return 1
        log("✅ Build succeeded.")
    else:
        log("Flash-only mode: flashing an already-built image.")

    # Step 2b: Primary native flash — esptool for ESP32, picotool for RP2040/RP2350.
    build_dir = prebuilt_dir or explicit_build_dir or os.path.join(firmware_dir, ".pio", "build", args.env)

    # --env-only: the board keeps the firmware it has. Nothing here reads the
    # build directory, so this works on a machine that has never compiled
    # anything (a robot running a prebuilt release image).
    if args.env_only:
        env_bin = resolve_env_bin(args, prebuilt_dir)
        if not env_bin:
            log("❌ --env-only needs an env block: pass --params <robot config> or --env-bin.")
            return 1
        log(f"Writing the env block only — the application on the board is left alone.")
        if is_esp_family(args.env):
            ok = flash_env_via_esptool(env_bin, args.env, args.port, args.baud, args.timeout)
        elif is_pico_family(args.env):
            # Every write to RP2 flash goes through BOOTSEL, so this needs the
            # board there too. It is still the right operation: it does not
            # rebuild, does not restage a binary, and cannot leave a half-written
            # application behind.
            ok = flash_env_via_picotool(env_bin, args.env)
            if not ok and not out_of_time("the 1200-baud BOOTSEL pulse") and pulse_1200_baud(args.port):
                ok = flash_env_via_picotool(env_bin, args.env)
            if not ok and rp2_usb_mode() == "app":
                report_failed_bootsel_request(args.port)
            if ok:
                rp2_reboot_into_app(args.env)
        else:
            log(f"❌ Cannot tell the MCU family from environment '{args.env}'.")
            return 1
        if ok:
            log("✅ env block written.")
            if record_stamp(args.env, args.port, args.app, env_bin, args.params,
                            args.baud, app_written=False, prebuilt_dir=prebuilt_dir) is False:
                return 1
            return 0
        log("❌ The env block could not be written.")
        return 1
    if is_esp_family(args.env):
        env_bin = resolve_env_bin(args, prebuilt_dir)
        log("Flashing via esptool...")
        flashed = flash_via_esptool(build_dir, args.env, args.port, args.baud,
                                    timeout=args.timeout, env_bin=env_bin)
    elif is_pico_family(args.env):
        env_bin = resolve_env_bin(args, prebuilt_dir)
        log("Flashing via picotool...")
        flashed = flash_via_picotool(uf2_path, args.env, env_bin=env_bin)
    else:
        log(f"❌ Cannot tell the MCU family from environment '{args.env}'.")
        return 1

    # Every success below goes through this, because every one of them is a
    # write to the board and the next run's decision depends on knowing about it.
    # Recording only in the primary path was enough to lose the stamp on the very
    # first real run: the board was in application mode, so the flash landed in
    # recovery 4 (1200-baud touch, then picotool), which returned 0 directly --
    # and the next probe then reported a board that had "never been flashed by
    # this host" moments after this host flashed it.
    def flashed_ok(message: str = None) -> int:
        if message:
            log(message)
        time.sleep(2.0)
        if record_stamp(args.env, args.port, args.app, env_bin, args.params,
                        args.baud, app_written=True, prebuilt_dir=prebuilt_dir) is False:
            return 1
        return 0

    if flashed:
        return flashed_ok(f"✅ Firmware flashed successfully to {args.firmware_name} on {args.port}.")

    log("⚠️ Primary flash failed (the board is most likely not in BOOTSEL / bootloader mode).")

    # Step 3: Automatic Resolution & Recovery Attempt
    log("Initiating automatic recovery protocol...")

    if is_pico_family(args.env):
        log("Family detected: Raspberry Pi Pico / RP2040 / RP2350.")

        # Recovery 1: Check already mounted UF2 drive
        mounted_vol = find_mounted_uf2_volume(args.env)
        if mounted_vol and flash_via_uf2_copy(uf2_path, mounted_vol):
            return flashed_ok()

        # Recovery 2: Check unmounted block device and temporarily mount
        dev_mount = find_and_mount_pico_device(args.env)
        if dev_mount and flash_via_uf2_copy(uf2_path, dev_mount):
            return flashed_ok()

        # Recovery 3: Send 1200-baud pulse to kick CDC into BOOTSEL mode
        if not out_of_time("the 1200-baud BOOTSEL pulse") and pulse_1200_baud(args.port):
            log("Checking for mounted bootloader volume after 1200-baud pulse...")
            mounted_vol = find_mounted_uf2_volume(args.env) or find_and_mount_pico_device(args.env)
            if mounted_vol and flash_via_uf2_copy(uf2_path, mounted_vol):
                return flashed_ok()

            # Recovery 4: Try picotool load directly with family constraint
            if flash_via_picotool(uf2_path, args.env, env_bin=env_bin):
                return flashed_ok()

            # Recovery 5: Re-attempt the native picotool flash once more
            release_serial_port(args.port)
            ensure_port_permissions(args.port)
            log("Re-attempting picotool flash after 1200-baud pulse...")
            if flash_via_picotool(uf2_path, args.env, env_bin=env_bin):
                return flashed_ok("✅ Firmware flashed successfully on retry!")

            # Everything above needs BOOTSEL and none of it found it. Read the
            # interface classes once and say which of the two very different
            # states this is, instead of leaving the generic "not in BOOTSEL".
            if rp2_usb_mode() == "app":
                report_failed_bootsel_request(args.port)

        # Recovery 6: Direct picotool fallback even if 1200-baud failed
        if flash_via_picotool(uf2_path, args.env, env_bin=env_bin):
            return flashed_ok()

    elif is_esp_family(args.env) and not out_of_time("the ESP32 fallback baudrates"):
        log("Family detected: ESP32 / ESP32-S3.")
        release_serial_port(args.port)
        ensure_port_permissions(args.port)

        # Retry with lower flash baudrate — a marginal USB-UART bridge often
        # enumerates fine but cannot sustain 921600 through a whole write.
        for safe_baud in [460800, 115200]:
            wait_for_port_return(args.port, f"the {safe_baud}-baud attempt")
            log(f"Attempting ESP32 flash at fallback baudrate {safe_baud}...")
            if flash_via_esptool(build_dir, args.env, args.port, safe_baud, timeout=args.timeout):
                return flashed_ok(f"✅ Firmware flashed successfully at fallback baudrate {safe_baud}!")

    # Step 4: Complete Failure & Halting Directive
    #
    # There is no blink fallback any more. It built and flashed a second, smaller
    # image to prove the board was alive -- but there is one image now, so the
    # only thing left to flash is the one that just failed. What distinguished a
    # dead board from a bad build was never blink itself, it was whether ANY
    # write succeeded, and the interface-class check below says that directly.
    print_failure_troubleshooting(args.firmware_name, args.env, args.port, uf2_path)
    return 1


if __name__ == "__main__":
    sys.exit(main())
