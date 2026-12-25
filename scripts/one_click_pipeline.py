#!/usr/bin/env python3
# ==============================================================================
# one_click_pipeline.py — 1-Click Pipeline from Bare Module to Nav2/SLAM/Map
#
# Runs ON THE ROBOT COMPUTER: the machine the microcontroller is plugged into
# and the machine that runs ROS 2. There is no other machine in the picture --
# the browser that pressed the button is just a browser.
#
#   config -> firmware (local build or prebuilt release image) -> probe
#          -> flash (only what the probe says is needed) -> bringup
#          -> topic gate -> SLAM -> Nav2 -> map
#
# Process safety (AGENTS.md): targeted PID signalling only, never pkill or
# killall; ports 8000, 5173 and 9090 are immune.
# ==============================================================================

import argparse
import json
import tempfile
import math
import os
import re
import shutil
import signal
import subprocess
import sys
import threading
import time
import yaml

# test_nav2_goal.py waits up to 120 s for costmaps that can read the scan before its first
# goal (COSTMAP_READY_TIMEOUT_SEC); its run_ros timeouts carry that wait.
COSTMAP_READY_BUDGET_S = 130

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
import cockpit_paths  # noqa: E402
import fetch_prebuilt  # noqa: E402
import gen_bare_config  # noqa: E402
import host_firmware  # noqa: E402  (the Sim MCU as the firmware itself)
import depth_camera  # noqa: E402  (who makes /scan: a LiDAR or a depth camera)
import mcu_identity  # noqa: E402
import robot_stack  # noqa: E402  (what a kept-running stack leaves behind)
import battery_sag  # noqa: E402  (the pack's sag over the run)

CONFIG_DIR = cockpit_paths.ensure_config_dir(quiet=True)
DEFAULT_ROBOT = cockpit_paths.DEFAULT_ROBOT
# One directory per run, so a second run cannot erase the evidence of the first.
# A Wi-Fi leg overwrote a serial leg's nav2.log on 2026-09-22 and the failure it
# held could not be read again. `logs/<stamp>/`, plus `logs/latest` and a
# top-level symlink per file so anything that knows `logs/nav2.log` still works.
RUN_ID = time.strftime("%Y%m%d-%H%M%S")
LOG_ROOT = os.path.join(REPO_ROOT, "logs")
LOG_DIR = os.path.join(LOG_ROOT, RUN_ID)


def user_map_path(path: str) -> str:
    """A map path as the user knows it. Inside the maps directory it reads
    `maps/<name>` -- the Saved Maps gallery lists the same map by that name --
    instead of the container's own absolute path (/ws/maps/...), which meant
    nothing to anyone reading the transcript outside the container (Sim MCU
    walkthrough, 2026-12-21). Anything else is shown as given."""
    p = os.path.abspath(path or "")
    maps = os.path.abspath(cockpit_paths.maps_dir())
    if p == maps or p.startswith(maps + os.sep):
        rel = os.path.relpath(p, maps)
        return "maps" if rel == "." else os.path.join("maps", rel)
    return path


class ProgressLog:
    """logs/<run>/progress.log: where a 1-Click run is, with times, and that it is still moving.

    One timestamped line each time the run enters a stage -- the `[n/6] [STAGE]` lines
    it prints -- with the seconds since the start; every failure (❌) and the verdict
    lines; a heartbeat every `beat` seconds while a stage has not changed ("still at
    [3/6] FLASH for 840 s"); and how the run ended. It reads the run's own output, so
    a stage added later is tracked without touching this. A UNO Q run sat at
    "[3/6] [FLASH]" for a quarter of an hour on 2026-10-06 (an `lsof` that did not
    return) and nothing showed whether it was flashing slowly or not at all.
    """
    STAGE = re.compile(r"^\s*\[(\d+(?:\.\d+)?)/6\]\s*\[([A-Z0-9_ -]+)\]\s*(.*)$")
    EVENT = re.compile(r"(❌|✅ NAV2 GOAL|✅ EXPLORE|EXPLORE:|NOT REACHED|MAP SAVED|FAILED STEP|VERDICT:)")

    def __init__(self, path, beat=60.0):
        self.path, self.beat = path, beat
        self.t0 = self.t_stage = time.time()
        self.stage, self._buf, self._stop = "start", "", False
        self._lock = threading.Lock()
        self.write(f"START {' '.join(sys.argv[1:])}")
        threading.Thread(target=self._heartbeat, daemon=True).start()

    def write(self, msg):
        line = (f"{time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime())} "
                f"+{time.time() - self.t0:7.1f}s  {msg}\n")
        with self._lock:
            try:
                with open(self.path, "a") as fh:
                    fh.write(line)
            except OSError:
                pass

    def feed(self, text):
        """Each complete output line, as the run prints it."""
        self._buf += text
        while "\n" in self._buf:
            raw, self._buf = self._buf.split("\n", 1)
            m = self.STAGE.match(raw)
            if m:
                self.stage, self.t_stage = f"[{m.group(1)}/6] {m.group(2)}", time.time()
                self.write(f"{self.stage}  {m.group(3).strip()[:160]}")
            elif self.EVENT.search(raw):
                self.write(f"    {raw.strip()[:200]}")

    def _heartbeat(self):
        while not self._stop:
            time.sleep(self.beat)
            if self._stop:
                break
            held = time.time() - self.t_stage
            if held >= self.beat:
                self.write(f"    still at {self.stage} for {held:.0f} s")

    def end(self, how):
        self._stop = True
        self.write(f"END {how} after {time.time() - self.t0:.0f} s")


class _Tee:
    """stdout as it was, with every line also offered to the progress log (when given) and
    written whole to the run's output log (when given)."""
    def __init__(self, stream, progress=None, out=None):
        self._s, self._p, self._o = stream, progress, out

    def write(self, text):
        if self._p is not None:
            try:
                self._p.feed(text)
            except Exception:
                pass
        if self._o is not None:
            try:
                self._o.write(text)
                if "\n" in text:
                    self._o.flush()
            except Exception:
                pass
        return self._s.write(text)

    def flush(self):
        return self._s.flush()

    def __getattr__(self, name):
        return getattr(self._s, name)


PROGRESS = None


def start_progress_log():
    """Open this run's progress.log and route stdout through it (once)."""
    global PROGRESS
    if PROGRESS is None:
        PROGRESS = ProgressLog(run_log_path("progress"))
        # The whole output too (logs/<run>/oneclick.log): a run started from the web UI
        # streamed only to the page, and once the page was gone so was every line the
        # summary kept out -- a UNO Q's test_acc "no room" could not be traced (2026-10-15).
        try:
            out = open(run_log_path("oneclick"), "a", encoding="utf-8", errors="replace")
        except OSError:
            out = None
        sys.stdout = _Tee(sys.stdout, PROGRESS, out)
        sys.stderr = _Tee(sys.stderr, None, out)
    return PROGRESS


# The pack over the run (battery_sag.py): the logger's samples from bringup to the end, the
# steps on a timeline -- a label ending "(at rest)" is a stretch with the motors off, which
# is where the rest voltage comes from -- and test_acc's own figures from the board (the
# host hears no /battery while a tool runs). One BATTERY_SAG line at the end of every run.
BATTERY = {"proc": None, "file": "", "phases": [], "test_acc": None}


def battery_phase(label: str) -> None:
    if BATTERY["file"]:
        BATTERY["phases"].append((time.time(), label))


def battery_start(distro: str, ns: str, bg_processes: list) -> None:
    if BATTERY["proc"] is not None:
        return
    BATTERY["file"] = os.path.join(LOG_DIR, "battery_sag.jsonl")
    try:
        os.makedirs(LOG_DIR, exist_ok=True)
        open(BATTERY["file"], "w").close()
    except OSError:
        BATTERY["file"] = ""
        return
    BATTERY["proc"] = launch_bg(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'battery_sag.py')} log "
                                f"--out {BATTERY['file']}" + (f" --ns {ns}" if ns else ""),
                                log_tag="battery_sag", distro=distro)
    bg_processes.append(BATTERY["proc"])
    battery_phase("bringup (at rest)")
    # The rest voltage is read before the first motion, and the next step can be one (the
    # clearance inch): wait for the logger's first readings, 15 s at most (a board with no
    # /battery never sends one, and the run goes on without).
    t_end = time.time() + 15.0
    while time.time() < t_end and BATTERY["proc"].poll() is None:
        try:
            with open(BATTERY["file"], encoding="utf-8") as fh:
                if sum(1 for _ in fh) >= 3:
                    break
        except OSError:
            break
        time.sleep(0.5)


def battery_report() -> None:
    """The run's BATTERY_SAG line (app-workflow.js oneClickBatterySag shows it)."""
    if not BATTERY["file"]:
        return
    s = battery_sag.summarize(battery_sag.read_samples(BATTERY["file"]), BATTERY["phases"],
                              BATTERY["test_acc"])
    print(f"\n🔋 {battery_sag.sag_line(s)}", flush=True)


def run_log_path(tag: str) -> str:
    """This run's log for `tag`, with the compatibility symlinks refreshed."""
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, f"{tag}.log")
    for link, target in ((os.path.join(LOG_ROOT, "latest"), LOG_DIR),
                         (os.path.join(LOG_ROOT, f"{tag}.log"), path)):
        try:
            if os.path.islink(link) or os.path.exists(link):
                os.remove(link)
            os.symlink(target, link)
        except OSError:
            pass                      # a read-only or odd mount is not worth failing a run
    return path


# ------------------------------------------------------------------ robot config
def select_robot_config(robot: str = None, controller: str = None) -> str:
    """The robot config this run is for.

    --controller has to select the config too, not just rename what is in it:
    the Cockpit passes --controller alone, and resolving the DEFAULT robot's
    file and then overwriting nothing but the name once ran one robot's
    controller against another robot's port and pins. Resolution order:
    --robot, then <controller>_config.yaml, then the config whose
    base_controller.name matches (first by filename, and the run says which).
    """
    if robot:
        return cockpit_paths.robot_config_path(robot)
    if controller:
        direct = os.path.join(CONFIG_DIR, f"{controller}_config.yaml")
        if os.path.isfile(direct):
            return direct
        matches = []
        for path in cockpit_paths.robot_config_files():
            try:
                with open(path) as fh:
                    cand = yaml.safe_load(fh) or {}
            except Exception:
                continue
            if (cand.get("base_controller") or {}).get("name") == controller:
                matches.append(path)
        if matches:
            if len(matches) > 1:
                names = ", ".join(os.path.basename(m) for m in matches)
                print(f"  ⚠️ {len(matches)} robot configs declare base controller "
                      f"'{controller}' ({names}); using {os.path.basename(matches[0])}. "
                      f"Pass --robot <name> to choose explicitly.")
            return matches[0]
    return cockpit_paths.robot_config_path()


def detect_default_distro() -> str:
    env_distro = os.environ.get("ROS_DISTRO")
    if env_distro:
        return env_distro
    for d in ("lyrical", "jazzy", "rolling"):
        if os.path.exists(f"/opt/ros/{d}"):
            return d
    return "lyrical"


# ------------------------------------------------------------------- shell env
def get_ros_env(distro: str = "auto") -> str:
    """The shell prefix every ROS 2 step of the run is executed under.

    The PlatformIO venv dirs go LAST on PATH, and that is load-bearing: a venv
    bin dir also owns `python3`, and reached through it Python loses
    /usr/lib/python3/dist-packages -- numpy vanishes and rclpy.node fails
    several frames deep. `pio` has no competitor on PATH and loses nothing by
    being resolved last.

    Every step also gets the Fast DDS service QoS profile: rmw_fastrtps drops a
    service reply when the response writer has not matched within 100 ms, and
    bringing nav2 up starts enough participants at once to miss that window
    (docs/ros2-stack.md). It is a ceiling, not a delay.
    """
    path_export = ("export PATH=$HOME/.local/bin:/usr/local/bin:$PATH:"
                   "$HOME/.pioenv/bin:$HOME/.platformio/penv/bin")
    qos = cockpit_paths.FASTDDS_PROFILE
    qos_export = (f'[ -f "{qos}" ] && export FASTDDS_DEFAULT_PROFILES_FILE="{qos}"; true')
    ros_setup = (
        f"if [ -n \"{distro}\" ] && [ \"{distro}\" != \"auto\" ] && [ -f /opt/ros/{distro}/setup.bash ]; "
        f"then source /opt/ros/{distro}/setup.bash; "
        "elif [ -f /opt/ros/lyrical/setup.bash ]; then source /opt/ros/lyrical/setup.bash; "
        "elif [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash; "
        "elif [ -f /opt/ros/rolling/setup.bash ]; then source /opt/ros/rolling/setup.bash; fi"
    )
    uros_setup = (
        "if [ -f /uros_ws/install/setup.bash ]; then source /uros_ws/install/setup.bash; "
        "elif [ -f /opt/uros_ws/install/setup.bash ]; then source /opt/uros_ws/install/setup.bash; "
        "elif [ -f $HOME/uros_ws/install/setup.bash ]; then source $HOME/uros_ws/install/setup.bash; fi"
    )
    # Nav2 built from source, on the distros where it has no binary package
    # (lyrical has the nav2_* components but no nav2_bringup). Sourced before
    # the cockpit overlay so the overlay still wins on any shared name.
    nav2_setup = (
        "if [ -f /opt/nav2_ws/install/setup.bash ]; then "
        "source /opt/nav2_ws/install/setup.bash; fi"
    )
    ws_setup = (
        "if [ -f /opt/lino_ws/setup.bash ]; then source /opt/lino_ws/setup.bash; "
        f"elif [ -f {REPO_ROOT}/install/setup.bash ]; then source {REPO_ROOT}/install/setup.bash; "
        f"elif [ -f {REPO_ROOT}/../../install/setup.bash ]; then source {REPO_ROOT}/../../install/setup.bash; "
        "elif [ -f $HOME/cockpit_ws/install/setup.bash ]; then source $HOME/cockpit_ws/install/setup.bash; "
        "elif [ -f $HOME/linorobot2_ws/install/setup.bash ]; then source $HOME/linorobot2_ws/install/setup.bash; fi"
    )
    return (f"{path_export} && {qos_export} && {ros_setup} && {uros_setup}"
            f" && {nav2_setup} && {ws_setup}")


# Every place a built ROS 2 workspace can be, in the order the shell chain below
# tries them. The container image this project ships puts one at
# /opt/lino_ws/setup.bash -- NOT at <ws>/install/setup.bash -- and the cockpit's
# own "is the workspace built?" check only knew the source-checkout layout, so
# on the official image the Bringup tab refused to start and ran a colcon build
# in a directory that does not exist. One list, both readers.
WORKSPACE_SETUPS = (
    "/opt/lino_ws/setup.bash",
    os.path.join(REPO_ROOT, "install", "setup.bash"),
    os.path.join(REPO_ROOT, "..", "..", "install", "setup.bash"),
    os.path.expanduser("~/cockpit_ws/install/setup.bash"),
    os.path.expanduser("~/linorobot2_ws/install/setup.bash"),
)


def workspace_setup() -> str:
    """The first workspace setup.bash that exists, or "" when none does."""
    for path in WORKSPACE_SETUPS:
        if os.path.isfile(path):
            return os.path.abspath(path)
    return ""


# Seconds a Nav2 goal leg waits. A leg that must ARRIVE drives 7-8 m around the
# wall; the gate and soak legs have always passed 180. 25 s only suffices to see
# the planner route around it.
GOAL_TIMEOUT_ARRIVE = 180
GOAL_TIMEOUT_PLAN = 25


def goal_timeout_default(require_goal: bool, round_trips: int) -> int:
    return GOAL_TIMEOUT_ARRIVE if (require_goal or round_trips) else GOAL_TIMEOUT_PLAN


SIM_MCU = "sim"
# Step 4.8: the room a real robot needs round it before anything drives it.
CLEARANCE_REAL_M = 0.40
CLEARANCE_EDGE_M = 0.15     # beyond the robot's own radius


def clearance_real(params: dict) -> float:
    """The room a real robot needs before anything moves it: 0.40 m, or its radius plus
    0.15 m when it is bigger -- a fixed 0.40 m left a robot of radius 0.35 m with 5 cm."""
    import gen_firmware_header
    return max(CLEARANCE_REAL_M, round(gen_firmware_header.nav2_robot_radius(params) + CLEARANCE_EDGE_M, 2))


_DESIGN_NAME_CACHE = {}


def reference_design_names(root: str = None) -> set:
    """The robot names the repo ships as reference designs (config/reference/*_config.yaml).

    Discovered, never listed: a design added later is covered the day it lands.

    Each file's name is cached by (path, mtime, size), so an added, removed or edited
    design is still seen at once. Parsing them all on every call cost the cockpit's
    /api/status 2.7 s on a 4-core cell (2026-10-07): robot_kind() asked twice per
    robot, 91 YAML parses per poll, and the page's overlapping polls held a core."""
    import glob
    names = set()
    for path in glob.glob(os.path.join(root or REPO_ROOT, "config", "reference", "*_config.yaml")):
        try:
            st = os.stat(path)
            key = (path, st.st_mtime_ns, st.st_size)
            if key not in _DESIGN_NAME_CACHE:
                with open(path) as fh:
                    _DESIGN_NAME_CACHE[key] = ((yaml.safe_load(fh) or {}).get("robot", {}).get("name")
                                               or os.path.basename(path)[:-len("_config.yaml")])
            names.add(_DESIGN_NAME_CACHE[key])
        except (OSError, yaml.YAMLError):
            continue
    names.discard(None)
    return names


def is_bare_config(params: dict) -> bool:
    """A bare module: no pin assigned but the LED (and a simulated LiDAR's output pin)."""
    import pin_catalog
    return not pin_catalog.assigned_pins(params)


def robot_kind(robot_name: str, reference: str = None, bare: bool = True) -> str:
    """What a robot is, from its name, the design it was built from, and its pins.

      design     a shipped reference design (config/reference/): a template, real
      real       built from a design (robot.reference), or ANY robot with a pin assigned:
                 simulates nothing, needs its own board
      generated  a bare module or the Sim MCU robot (bare_*), no pin assigned: all simulated
      sim        the user's robot with no design and no pin assigned: a bare module

    User, 2026-10-06: "once a pin is assigned, it is no longer a bare module, it can not run
    sim". The full logic: the lab's cockpit/docs/robots-sim-vs-reference.md."""
    if robot_name in reference_design_names():
        return "design"
    if reference or not bare:
        return "real"
    return "generated" if is_generated_robot(robot_name) else "sim"


def is_real_robot(params: dict, robot_name: str = None) -> bool:
    """A real robot simulates nothing, runs in Real mode only, and needs its own board."""
    name = robot_name or (params.get("robot") or {}).get("name")
    return robot_kind(name, (params.get("robot") or {}).get("reference"),
                      is_bare_config(params)) in ("design", "real")


def simulate_nothing_if_real(params: dict, robot_name: str = None) -> list:
    """A real robot simulates nothing: turn every `use_sim_*` flag off when the config is real
    (a pin assigned, or built from a design). Returns the flags it turned off, in order.

    User, 2026-10-13: "when user assign a pin, it moves from bare module to a real robot, turn
    sim mode sim devices off automatically." The pipeline's Real mode already ignored the
    flags, but the saved config kept them: the Sensors tab still ticked them, Flash MCU wrote
    them into the env, the tool refused the wheels as simulated, and with sim_wheel on every
    motor and encoder pin went to -1 (mcu_env.disconnect_simulated_drivetrain)."""
    if not is_real_robot(params, robot_name):
        return []
    sensors = (params.get("base_controller") or {}).get("sensors")
    if not isinstance(sensors, dict):
        return []
    turned = [k for k, v in sensors.items() if k.startswith("use_sim_") and v]
    for k in turned:
        sensors[k] = False
    return turned


def simulate_everything_if_bare(params: dict, robot_name: str = None) -> list:
    """The way back: a robot that is a bare module again (its last pin unassigned) simulates
    what its board's bare module simulates. Returns the flags it turned on, in order.

    Only from the state a real robot leaves (every use_sim_* off): a bare module with some
    devices deliberately off keeps them off. Without this, unassigning the last pin left a
    "bare module" that simulated nothing -- no scan source, so its 1-Click skipped SLAM and
    then failed saving a map it never made."""
    if is_real_robot(params, robot_name):
        return []
    ctrl = params.get("base_controller") or {}
    sensors = ctrl.get("sensors")
    if not isinstance(sensors, dict):
        return []
    flags = [k for k in sensors if k.startswith("use_sim_")]
    if not flags or any(sensors[k] for k in flags):
        return []
    mcu = str(ctrl.get("mcu") or ctrl.get("name") or "").lower()
    if mcu not in gen_bare_config.KNOWN:
        return []
    bare = (gen_bare_config.bare_config(mcu).get("base_controller") or {}).get("sensors") or {}
    turned = [k for k, v in bare.items() if k.startswith("use_sim_") and v]
    for k in turned:
        sensors[k] = True
    return turned


def is_generated_robot(robot_name: str) -> bool:
    """A bare module or the Sim MCU robot (`bare_*`), generated rather than designed.

    Only these may run on the Sim MCU in place of a missing board. Every other robot is
    real -- a reference design from config/reference/, or one the user saved -- and its
    actions need its own board."""
    return not robot_name or robot_name.startswith("bare_")


def no_board_attached(controller_cfg: dict) -> bool:
    """Nothing to flash: the configured port is absent AND no RP2/Espressif
    device is on the USB bus (a board in BOOTSEL has no tty, so the port alone
    would call a flashable board missing)."""
    port = mcu_identity.resolve_port(controller_cfg.get("serial_port", "/dev/ttyACM0"))
    return not os.path.exists(port) and not mcu_identity.identify_bus()


def wireless_board(controller_cfg: dict, params_path: str, params: dict) -> dict:
    """A Wi-Fi robot that has left the USB cable, found on the network.

    Only an ESP32/ESP32-S3 carries micro-ROS over Wi-Fi (udp4). After its first USB
    flash it is unplugged and runs on the robot, and from then on it is found by
    the robot's name: the uid its USB flash recorded, and the board answering a ping
    (or sending a syslog banner) as that uid. Returns the board's entry with its
    `uid` and `ip`; {"uid": ...} when this host knows the board but it did not
    answer; {} when the robot is not a Wi-Fi robot, its USB port is present, or this
    host never flashed it.
    """
    import mcu_env
    import wifi_boards
    if not mcu_env.transport_is_wifi(controller_cfg.get("transport")):
        return {}
    if os.path.exists(mcu_identity.resolve_port(controller_cfg.get("serial_port", "/dev/ttyACM0"))):
        return {}
    try:
        env = mcu_env.env_from_config(params_path, cockpit_paths.secrets_path())
    except SystemExit:
        env = {}
    uid, entry = wifi_boards.find_robot_board(
        mcu_env.robot_name_of(params, params_path),
        port=int(env.get("syslog_port") or wifi_boards.syslog_port()),
        ping_port=int(env.get("ping_port") or wifi_boards.PING_PORT),
        mdns_name=mcu_env.robot_mdns_name(params, params_path),
        pinned_ip=mcu_env.robot_ip_for(params))
    if not uid:
        return {}
    return dict(entry, uid=uid) if entry else {"uid": uid}


def probe_wireless(found: dict, pio_env: str, prebuilt_dir: str = None) -> dict:
    """The probe for a board on Wi-Fi: its own banner, as it just answered a ping,
    against the image this run would install -- the same verdict rules as
    mcu_probe.py, minus the USB evidence it does not have. The env is written on
    every run regardless, so whether it changed is not asked."""
    import mcu_probe
    local = mcu_probe.local_build(pio_env, prebuilt_dir)
    installed = {"git": found.get("git"), "app": found.get("app"), "distro": found.get("distro")}
    if not installed["git"]:
        verdict = "unknown"
    elif installed["git"] != local.get("git") or (
            installed["distro"] and installed["distro"] != local.get("distro")):
        verdict = "stale"
    else:
        verdict = "up_to_date"
    human = (f"Wi-Fi  uid={found.get('uid')} at {found.get('ip')} (not on USB)\n"
             f"  installed      app={installed['app']} distro={installed['distro']} "
             f"git={installed['git']}   [board]\n"
             f"  this tree      git={local.get('git')} distro={local.get('distro')}\n"
             f"  env over air   {'yes' if found.get('envota') else 'NO -- update the application first'}\n"
             f"  verdict        {verdict}")
    return {"verdict": verdict, "installed": installed, "local": local, "wireless": True,
            "needs_env_write": True, "firmware_differs": verdict in ("stale", "unknown"),
            "_human": human}


def stop_previous_stack(state_dir: str = None) -> list:
    """Stop what an earlier 1-Click run left running before this one starts.

    A run keeps its stack alive for the person who pressed Start, and the next
    Start used to launch a second one beside it. Measured 2026-09-25 on the UI
    path: the old launch respawned its micro-ROS agent onto the tty the flasher
    had just released (the 1200-baud pulse then timed out), two agents shared one
    serial port (/imu/data went silent), and the old Nav2 kept driving the new
    run's robot. The new run owns the robot; the old one goes first."""
    entries = robot_stack.load(state_dir)
    if not entries:
        return []
    live = [e for e in entries if robot_stack.is_alive(e)]
    stopped = robot_stack.stop(state_dir=state_dir)
    if live:
        print("   Stopping what the previous 1-Click run left running: "
              + ", ".join(f"{e['tag']} (pgid {e['pgid']})" for e in live))
    left = [e for e in live if robot_stack.is_alive(e)]
    for e in left:
        print(f"   ⚠️ {e['tag']} (pgid {e['pgid']}) did not stop -- started by another "
              f"user? Stop it from that user, or it will fight this run for the robot.")
    return stopped


def wants_stamped_cmd_vel(distro: str, controller_cfg: dict, params: dict) -> bool:
    """Is /cmd_vel TwistStamped for this run?

    Unified stamped contract: yes on every distro (jazzy, lyrical, rolling),
    matching the firmware default and nav2.launch.py. Only an explicit
    `stamped_cmd_vel: false` in the controller/kinematics config opts back
    to plain Twist. `distro` is accepted for callers; it no longer decides.
    """
    if controller_cfg.get("stamped_cmd_vel") not in (None, "auto", ""):
        return str(controller_cfg["stamped_cmd_vel"]).lower() in ("true", "1", "yes")
    kine = (params.get("kinematics") or {}).get("stamped_cmd_vel")
    if isinstance(kine, bool):
        return kine
    if isinstance(kine, str) and kine.strip().lower() in ("false", "0", "no"):
        return False
    return True


# What each fitted sensor is expected to publish. The firmware guards every one
# of these behind a compile-time macro that gen_firmware_header.py derives from
# this same `sensors:` block, so the config is the only thing that knows which
# chips a board carries:
#
#   imu      -> /imu/data       rate-gated always; required here for its value check
#   mag      -> /imu/mag        firmware/src/main.cpp, #ifdef PUBLISH_MAG
#   current  -> /battery        BATTERY_PIN, or an INA219 found on the bus
#   env      -> /pressure, /temperature   a barometer on the bus, and only when
#                                         the chip answered at boot (env_present)
#
# `env` is the one that can legitimately be configured and still silent: the
# publisher is created only if the barometer answered. That is precisely the
# failure worth catching on a real base, so it is required like the rest.
SENSOR_TOPICS = {
    # /imu/data is already rate-gated on every run. Naming it here is what turns
    # on its physical check on a real base: the specific force rebuilt from the
    # board's gravity subtraction, which is what proves the accelerometer is
    # alive (verify_topics._imu_range). The board publishes no raw IMU topic --
    # it fuses the orientation itself, with or without a magnetometer.
    "imu":     ["/imu/data"],
    "mag":     ["/imu/mag"],
    "current": ["/battery"],
    "env":     ["/pressure", "/temperature"],
}


# How every config in this project spells "not fitted". Not a chip name:
# read as one, `current: NONE` made a real-sensor run demand /battery from a
# board with nothing wired to its battery input.
NOT_FITTED = {"", "none", "null", "off", "false", "no"}

# The fastest rate esptool is asked to upload at, whatever the robot's runtime
# micro-ROS rate is. Every ESP32 leg of the matrix has flashed at 921600; the
# GenDrv's runtime rate is 1.5 M and there is no reason to put a proven upload
# path at risk to match it.
FLASH_BAUD_CEILING = 921600


# Values that were right once and now fail a run without saying so. Measured
# 2026-09-25 on the UI's Start 1-Click, against configs from older releases:
#   * ekf base_link_frame: base_footprint -- the EKF parents a frame the URDF
#     already parents; the TF tree splits and Nav2's controller never configures.
#   * imu0_remove_gravitational_acceleration: true -- the board removes gravity
#     since the AHRS moved on board; a second subtraction fabricates 9.81 m/s2.
#   * sensors.imu/mag: FAKE -- the pre-rename name of SIM; outside --mode sim it
#     reaches the firmware as an unknown driver.
# Such a file is REPLACED, not repaired: a fresh config is one copy away, and a
# repaired one still carries whatever else its release got wrong.
def _ekf_params(params: dict) -> dict:
    ekf = params.get("ekf") or {}
    return ((ekf.get("ekf_filter_node") or {}).get("ros__parameters")) or ekf


def _all_keys(node):
    if isinstance(node, dict):
        for k, v in node.items():
            yield str(k)
            yield from _all_keys(v)
    elif isinstance(node, list):
        for item in node:
            yield from _all_keys(item)


def stale_faults(params: dict) -> list:
    """What in this config breaks a run today, one line each; [] when nothing."""
    faults = []
    fake = sorted({k for k in _all_keys(params) if k.startswith("use_fake_")})
    if fake:
        faults.append(f"{', '.join(fake)}: renamed use_sim_* on 2026-09-24")
    ekf = _ekf_params(params)
    frame = ekf.get("base_link_frame")
    if frame is not None and str(frame) != "base_link":
        faults.append(f"ekf base_link_frame is {frame!r}: the EKF must publish odom -> base_link, "
                      f"or the TF tree splits and Nav2 never configures")
    if ekf.get("imu0_remove_gravitational_acceleration") is True:
        faults.append("ekf imu0_remove_gravitational_acceleration is true: the board already "
                      "removes gravity, a second subtraction fabricates 9.81 m/s2")
    sensors = ((params.get("base_controller") or {}).get("sensors")) or {}
    for field in ("imu", "mag"):
        if str(sensors.get(field, "")).strip().upper() == "FAKE":
            faults.append(f"sensors.{field} is FAKE: renamed SIM")
    return faults


def lidar_fitted(controller_cfg: dict) -> bool:
    """Does this robot have a LiDAR -- a real one named in the config, or the
    simulated sim_ld19?

    `bool(model)` read the string "NONE" as a LiDAR, so a robot configured with
    `lidar.model: NONE` was made to wait for /scan and then failed topic
    verification -- aborted before SLAM even in a topics-only run. Found
    2026-09-25 on a Pico 2 with a real IMU and no LiDAR; the gate cannot see it,
    because every gate config has one. NOT_FITTED is how every config here spells
    "not fitted", the same set sensor_topics() already honours.
    """
    # One rule, shared with bringup.launch.py (scripts/depth_camera.py).
    return depth_camera.lidar_fitted(controller_cfg)


def sensor_topics(controller_cfg: dict) -> list:
    """Auxiliary topics the fitted sensors must publish, in a stable order.

    A sensor counts as fitted when the config NAMES A CHIP for it AND does not
    ask for the sim version -- `use_sim_mag: true` means the driver is
    synthesising values, which is a different thing to verify and never a real
    chip on the bus.

    "NONE" is how every config in this project spells "not fitted", so it is not
    a chip name. Reading it as one made a real-sensor run demand /battery from a
    board whose battery input has nothing connected to it, and abort before SLAM.
    """
    sensors = controller_cfg.get("sensors") or {}
    topics = []
    for key, tops in SENSOR_TOPICS.items():
        chip = sensors.get(key)
        if chip is None or chip is False:
            continue
        if isinstance(chip, str) and chip.strip().lower() in NOT_FITTED:
            continue
        # AUTO names no chip: the board probes its bus at boot and advertises only what
        # answered, so nothing found is a robot without one, never a dead sensor. Its topic
        # is still sampled when advertised. The IMU's AUTO has its own path (--imu-auto).
        # Required, it failed a real XRP (LSM6DSOX only) on the template's mag/current/env AUTO.
        if key != "imu" and isinstance(chip, str) and chip.strip().lower() == "auto":
            continue
        if sensors.get(f"use_sim_{key}"):
            continue
        topics.extend(tops)
    return topics


def is_unoq_env(pio_env: str) -> bool:
    """The Arduino UNO Q's STM32U585: flashed over SWD (unoq_swd.py), not over USB."""
    return mcu_identity.env_family(pio_env) == "unoq"


def resolve_pio_env(pio_env: str, distro: str) -> str:
    """The PlatformIO env that matches the ROS 2 distro of the run.

    Native (Phase 3): every env builds the identical distro-independent
    binary, so `<env>_<distro>` is only a thin alias kept for callers that
    name it. Anything but jazzy maps to the `<env>_<distro>` variant
    firmware/platformio.ini declares.
    """
    if is_unoq_env(pio_env):
        return "unoq"        # Zephyr, not PlatformIO: one distro-independent image
    if not distro or distro == "jazzy" or pio_env.endswith(f"_{distro}"):
        return pio_env
    candidate = f"{pio_env}_{distro}"
    ini = os.path.join(REPO_ROOT, "firmware", "platformio.ini")
    try:
        declared = f"[env:{candidate}]" in open(ini).read()
    except OSError:
        declared = False
    if not declared:
        raise SystemExit(
            f"\n❌ No PlatformIO env '{candidate}' in firmware/platformio.ini.\n"
            f"   board_microros_distro is fixed at link time, so a '{distro}' run needs its own\n"
            f"   image; flashing '{pio_env}' would link jazzy micro_ros and never hold a session."
        )
    return candidate


# ------------------------------------------------------------- process safety
IMMUNE_PORTS = (8000, 5173, 9090)


def _immune_pids() -> set:
    """PIDs that must never be signalled: ours, and whoever owns an immune port.

    The flasher runs as a child of the very backend that holds 8000, so
    "release the serial port" must never be allowed to reach it.
    """
    immune = {os.getpid(), os.getppid()}
    try:
        immune.add(os.getpgid(0))
    except Exception:
        pass
    try:
        res = subprocess.run(["ss", "-tlnp"], capture_output=True, text=True)
        for line in res.stdout.splitlines():
            if not any(f":{port} " in line or line.rstrip().endswith(f":{port}") for port in IMMUNE_PORTS):
                continue
            for match in re.findall(r"pid=(\d+)", line):
                immune.add(int(match))
    except Exception:
        pass
    return immune


def port_holders(path: str, proc: str = "/proc") -> list:
    """PIDs with `path` open, read straight from /proc/<pid>/fd.

    It was `lsof -t <port>`. On the Arduino UNO Q, inside the cockpit container, one call
    did not return in 30 s (lsof stats every mount and process first), and the eight
    calls this loop may make held a 1-Click at "[3/6] [FLASH]" for a quarter of an hour.
    A /proc walk answers the one question asked, in milliseconds, with no tool to install.
    """
    try:
        target = os.path.realpath(path)
    except OSError:
        return []
    out = []
    try:
        pids = [d for d in os.listdir(proc) if d.isdigit()]
    except OSError:
        return []
    for pid in pids:
        fd_dir = os.path.join(proc, pid, "fd")
        try:
            fds = os.listdir(fd_dir)
        except OSError:
            continue                     # gone, or not ours to look at
        for fd in fds:
            try:
                if os.readlink(os.path.join(fd_dir, fd)) == target:
                    out.append(pid)
                    break
            except OSError:
                continue
    return out


def release_serial_port(serial_port: str):
    """Release the serial port from MicroXRCEAgent or any other holder, by PID."""
    if not serial_port or not os.path.exists(serial_port):
        return
    immune = _immune_pids()

    def signal_pid(pid: int, sig) -> bool:
        if pid in immune or pid <= 1:
            return False
        try:
            os.kill(pid, sig)
            return True
        except Exception:
            return False

    # By EXECUTABLE NAME, never by a substring of the command line: a shell that
    # sources uros_ws or an editor holding the file open mentions the string too.
    try:
        ps_res = subprocess.run(["ps", "-eo", "pid=,comm=,args="], capture_output=True, text=True)
        for line in ps_res.stdout.splitlines():
            parts = line.split(None, 2)
            if len(parts) < 2:
                continue
            argv = parts[2] if len(parts) > 2 else ""
            exe = os.path.basename(argv.split()[0]) if argv.split() else ""
            if parts[1] not in ("MicroXRCEAgent", "micro_ros_agent") and exe not in ("MicroXRCEAgent", "micro_ros_agent"):
                continue
            try:
                signal_pid(int(parts[0]), signal.SIGINT)
            except ValueError:
                pass
    except Exception:
        pass

    try:
        for _ in range(8):
            holders = port_holders(serial_port)
            if not holders:
                break
            signalled = False
            for pid in holders:
                try:
                    pid_i = int(pid)
                except ValueError:
                    continue
                if pid_i in immune:
                    print(f"  ⚠️ {serial_port} is held by PID {pid_i}, which owns an immune "
                          f"port -- not signalling it.")
                    continue
                if signal_pid(pid_i, signal.SIGINT):
                    signalled = True
                    time.sleep(0.2)
                    signal_pid(pid_i, signal.SIGTERM)
            if not signalled:
                break
            time.sleep(0.5)
    except Exception:
        pass
    time.sleep(1.0)


# ------------------------------------------------------------------ execution
def run_streamed(full_cmd: list, timeout: int, log_tag: str = None,
                 prefix: str = "  ") -> subprocess.CompletedProcess:
    """Run a long step with its output relayed live and mirrored to logs/<tag>.log.

    Each step gets its own process group; a timeout signals the group so no
    pio/picotool child is left holding the serial port.
    """
    sink = None
    if log_tag:
        os.makedirs(LOG_DIR, exist_ok=True)
        try:
            sink = open(run_log_path(log_tag), "w")
        except Exception:
            sink = None
    try:
        proc = subprocess.Popen(full_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                text=True, bufsize=1, start_new_session=True)
    except FileNotFoundError as exc:
        if sink:
            sink.close()
        return subprocess.CompletedProcess(full_cmd, 127, "", str(exc))

    lines = []

    def pump():
        try:
            for line in proc.stdout:
                lines.append(line)
                sys.stdout.write(prefix + line)
                sys.stdout.flush()
                if sink:
                    sink.write(line)
                    sink.flush()
        except Exception:
            pass

    reader = threading.Thread(target=pump, daemon=True)
    reader.start()
    timed_out = False
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        timed_out = True
        print(f"  ⏱ Step exceeded {timeout}s — terminating its process group.", flush=True)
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
                proc.wait(timeout=3)
                break
            except ProcessLookupError:
                break
            except Exception:
                continue
    reader.join(timeout=3)
    try:
        proc.stdout.close()
    except Exception:
        pass
    if sink:
        sink.close()
    rc = 124 if timed_out else (proc.returncode if proc.returncode is not None else 1)
    err = f"Command timed out after {timeout}s" if timed_out else ""
    return subprocess.CompletedProcess(full_cmd, rc, "".join(lines), err)


def run_ros(cmd_str: str, timeout: int = 60, distro: str = "lyrical") -> subprocess.CompletedProcess:
    """A short ROS 2 command, under the run's environment, output captured."""
    full_cmd = ["bash", "-c", f"{get_ros_env(distro)} && {cmd_str}"]
    # Its own process group, and the whole group goes on a timeout: subprocess.run's timeout
    # kills only bash, and the ros2 under it lived on (MC200 2026-10-16: a `topic echo --once`
    # of /map, 200 MB, still running ten minutes later while Nav2 failed to start in what
    # memory was left).
    proc = subprocess.Popen(full_cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True,
                            start_new_session=True)
    try:
        out, err = proc.communicate(timeout=timeout)
        return subprocess.CompletedProcess(full_cmd, proc.returncode, out, err)
    except subprocess.TimeoutExpired:
        for sig, wait in ((signal.SIGINT, 3), (signal.SIGKILL, 3)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                out, err = proc.communicate(timeout=wait)
                break
            except subprocess.TimeoutExpired:
                out, err = "", ""
        return subprocess.CompletedProcess(full_cmd, 124, out or "", err or f"Command timed out after {timeout}s")


open_log_files = []


def launch_bg(cmd_str: str, log_tag: str = "launch", distro: str = "lyrical") -> subprocess.Popen:
    """A long step (bringup, SLAM, Nav2) in its own process group, logged to logs/<tag>.log."""
    f = open(run_log_path(log_tag), "w")
    open_log_files.append(f)
    full_cmd = ["bash", "-c", f"{get_ros_env(distro)} && exec {cmd_str}"]
    return subprocess.Popen(full_cmd, stdout=f, stderr=subprocess.STDOUT, text=True, preexec_fn=os.setsid)


def start_motion_guard(params_path: str, ns: str, room_bound: bool, distro: str):
    """motion_guard.py beside a real robot's motion: (process, trip_file, why-not) -- why-not
    is '' once the guard says the scan and battery are good enough to move on."""
    trip, ready = run_log_path("motion_guard_trip"), run_log_path("motion_guard_ready")
    fence = run_log_path("motion_guard_fenced")
    for f in (trip, ready, fence):
        if os.path.exists(f):
            os.remove(f)
    cmd = (f"python3 {os.path.join(REPO_ROOT, 'scripts', 'motion_guard.py')} --params {params_path} "
           f"--trip-file {trip} --ready-file {ready} --fence-file {fence}" + (f" --ns {ns}" if ns else "")
           + (" --room-bound" if room_bound else ""))
    proc = launch_bg(cmd, log_tag="motion_guard", distro=distro)
    t0 = time.time()
    while time.time() - t0 < 30:
        if os.path.exists(trip):
            return proc, trip, open(trip).read().strip().replace("MOTION_GUARD_TRIPPED: ", "")
        if os.path.exists(ready):
            return proc, trip, ""
        if proc.poll() is not None:
            break
        time.sleep(0.5)
    return proc, trip, "the guard never said the robot may move (logs/motion_guard.log)"


def watch_exploration(args, trip_file: str, poll_s: float = 0.5, stall_s: float = 0.0,
                      base_frame: str = "base_link") -> subprocess.CompletedProcess:
    """explore_watch.py, stopped as soon as the motion guard trips: (its output, its exit).
    Read only after it returned, a trip let explore_lite send goal after goal for up to the
    whole exploration time, the guard cancelling each within half a second -- the robot
    moving in bursts on a stopped or starved scan. It also stops at the battery floor
    (--explore-stop-volts: exit 6) and on a stall (stall_s: exit 7); the caller drives home."""
    cmd = (f"python3 {os.path.join(REPO_ROOT, 'scripts', 'explore_watch.py')} "
           f"--timeout {args.explore_timeout} --min-area {args.explore_min_area}"
           f" --stop-volts {getattr(args, 'explore_stop_volts', 0.0)} --stall-s {stall_s} --base-frame {base_frame}"
           + (f" --fence-file {run_log_path('motion_guard_fenced')}" if trip_file else ""))
    proc = launch_bg(cmd, log_tag="explore_watch", distro=args.distro)
    deadline = time.time() + args.explore_timeout + 60
    rc = None
    while time.time() < deadline:
        rc = proc.poll()
        if rc is not None:
            break
        if motion_guard_tripped(trip_file):
            stop_bg(proc)
            rc = 3
            break
        time.sleep(poll_s)
    else:
        stop_bg(proc)
        rc = 124
    log = run_log_path("explore_watch")      # launch_bg wrote it; read it back
    try:
        out = open(log, encoding="utf-8", errors="replace").read()
    except OSError:
        out = ""
    return subprocess.CompletedProcess(cmd, rc, out, "")


def motion_guard_tripped(trip_file: str) -> str:
    """The guard's reason, when it stopped the motion, else ''."""
    if trip_file and os.path.exists(trip_file):
        return open(trip_file).read().strip().replace("MOTION_GUARD_TRIPPED: ", "")
    return ""


def stop_all_bg(procs: list, kept: set = frozenset(), stop=None):
    """Stop a run's background steps in the reverse of their start order: what was started on
    top of another goes first. The motion guard starts after the bringup whose LiDAR it watches;
    stopped in start order, the bringup went first and the guard, still watching, latched
    "/scan stopped: the last one is 2.0 s old" after a run that had passed (2026-10-15).
    `kept` holds the id()s of processes to leave running (--keep-running)."""
    stop = stop or stop_bg
    for p in reversed(procs):
        if id(p) not in kept:
            stop(p)


def stop_bg(proc, first=signal.SIGINT, step_s: float = 3.0):
    """Stop a background step: its process GROUP, by the pid we started, SIGINT
    first because `ros2 launch` tears its nodes down on SIGINT and is merely
    killed by SIGTERM. Never a name match.

    Escalates until the GROUP is empty, not until `ros2 launch` exits: the
    launch leaves in a second while Nav2's composed container is still
    shutting its servers down, and stopping there orphaned the container into
    the next run (robot_stack.live_members)."""
    if proc is None:
        return
    try:
        pgid = os.getpgid(proc.pid)
    except Exception:
        return
    for sig in (first, signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            break
        deadline = time.time() + step_s
        while time.time() < deadline:
            proc.poll()                       # reap our own leader
            if not robot_stack.live_members(pgid):
                return
            time.sleep(0.2)
    proc.poll()


def _nav2_unmatched(lines: list, log_path: str, keep: int = 6) -> str:
    """Nothing matched, so widen instead of reporting silence.

    The pattern above is the list of phrases PAST failures used. A failure
    whose phrase is not on it got "nav2.log logged no transform or path
    complaint", which reads as "Nav2 had nothing to say" when it means "we did
    not ask the right question" -- and the log dies with the container before
    anyone can ask a better one.

    Measured 2026-09-25: the mecanum RP2350 lyrical leg drove 6 m out of the
    room on both attempts, with Nav2's own feedback reporting 0.000 m
    remaining, and this reporter said Nav2 complained about nothing. A reader
    that finds nothing must widen its window, not narrow its claim.
    """
    sev = [l.rstrip() for l in lines if "[ERROR]" in l or "[WARN]" in l]
    if sev:
        head = "     --- no known complaint matched; Nav2's last WARN/ERROR lines instead ---"
        tail = sev[-keep:]
    else:
        servers = ("controller_server", "planner_server", "bt_navigator",
                   "behavior_server", "collision_monitor", "velocity_smoother")
        tail = [l.rstrip() for l in lines if any(sv in l for sv in servers)][-keep:]
        head = ("     --- no known complaint and no WARN/ERROR; "
                "the last lines from Nav2's own servers ---")
    if not tail:
        return (f"     ({os.path.basename(log_path)} has nothing from Nav2 at all "
                f"-- {len(lines)} lines)")
    return "\n".join([head] + [f"     {l[:400]}" for l in tail])


def _nav2_complaints(log_path: str, keep: int = 6) -> str:
    """The distinct complaints Nav2 logged, most frequent first.

    A leg fails with `error_code=203` (controller TF_ERROR) or `103` (planner
    TF_ERROR) and the code alone cannot say which transform was missing or by
    how much it was late. The log has that, and on a bench it is inside a
    container that the next leg destroys -- so the reason has to reach the
    transcript while the log still exists.
    """
    try:
        with open(log_path, errors="replace") as fh:
            lines = fh.readlines()
    except OSError:
        return f"     (no {os.path.basename(log_path)} to explain it)"
    # The collision monitor is in this list even though its lines are INFO, not
    # WARN or ERROR. It sits between cmd_vel_smoothed and cmd_vel and can zero
    # the command every cycle -- and when it does, the only thing the rest of
    # the stack reports is "Failed to make progress", which reads like a
    # controller or planner fault and sent 2026-09-23 chasing the wrong layer
    # for an afternoon. It also speaks only ONCE per state change
    # (notifyActionState fires on a change of polygon_name), so a robot held
    # from the first second to the last produces a single line that is trivial
    # to miss and decisive to have.
    pat = re.compile(r"(?:Could not transform|Lookup would require extrapolation|"
                     r"Transform .*? timeout|Timed out waiting for transform|"
                     r"extrapolation into the (?:past|future)|"
                     r"No valid path|Failed to make progress|invalid path|"
                     r"passed to lookupTransform argument|"
                     r"Robot to stop due to|Robot to slowdown|Robot to limit speed|"
                     r"Robot to approach for|Robot to continue normal operation)", re.I)
    counts: dict = {}
    exemplar: dict = {}
    for line in lines:
        if pat.search(line):
            msg = line.strip()
            for cut in (" at line ", " [ERROR] ", " [WARN] "):
                if cut in msg:
                    msg = msg.split(cut)[-1]
            # Two complaints are the same complaint when only their numbers
            # differ. Counting the raw text instead split one recurring stall
            # into one-of-each rows, and 160 characters of it cut the message
            # off at "Requested time ... but t" -- losing the latest-data stamp,
            # which is the whole of "by how much it was late".
            key = re.sub(r"[0-9]+(?:\.[0-9]+)?", "N", msg)
            counts[key] = counts.get(key, 0) + 1
            if key not in exemplar:
                # Truncate the MESSAGE, then append the note. Computing the
                # note first and cutting the result put the annotation past
                # 400 characters on a long global_costmap line and threw away
                # the number the whole function exists to produce -- which is
                # the very bug this reporter was written to fix, one level up.
                exemplar[key] = msg[:400] + _tf_frames(msg) + _tf_lateness(msg)
    if not counts:
        return _nav2_unmatched(lines, log_path, keep)
    out = ["     --- what Nav2 complained about (distinct, most frequent first) ---"]
    for key, n in sorted(counts.items(), key=lambda kv: -kv[1])[:keep]:
        out.append(f"     {n:5d}x {exemplar[key]}")
    return "\n".join(out)


def _slam_complaints(log_path: str, keep: int = 6, lifecycle: str = None) -> str:
    """How far slam_toolbox got, and what it complained about.

    "no map was published" is the least informative sentence the pipeline can
    print, because every interesting failure produces it: the lifecycle node
    stuck in `inactive`, a solver plugin that would not load, or scans dropped
    because odom->laser was not in the TF buffer yet. Those are three different
    repairs and the transcript said "check logs/slam.log" -- a file inside the
    leg's container, which the next leg destroys. On 2026-09-24 the Yahboom
    skid_steer jazzy leg failed exactly this way, with every topic green at
    rate, and the log that could have named the layer was gone by the time
    anyone read the gate.

    Same reason as _nav2_complaints, same shape: extract while it still exists.
    """
    try:
        with open(log_path, errors="replace") as fh:
            lines = fh.readlines()
    except OSError:
        return f"     (no {os.path.basename(log_path)} to explain it)"

    # Where it stopped. slam_toolbox logs each lifecycle transition as it takes
    # it, so the LAST one reached is the whole diagnosis for the stuck-inactive
    # case: "Configuring" and no "Activating" means the configure result event
    # was missed and the node is sitting in `inactive` -- the case the manual
    # `lifecycle set activate` above exists to rescue. Reaching "Activating"
    # and still publishing no map is a different fault entirely.
    # slam_toolbox's OWN transition lines only ("[slam_toolbox]: Activating"): the activation
    # guard's "... Activating it." matched the bare word, and a node that never activated was
    # reported as "Configuring -> Activating" (2026-10-11).
    seen = [s for s in ("Creating", "Configuring", "Activating", "Deactivating", "Cleaning up")
            if any(re.search(r"\[slam_toolbox\]: " + s + r"\b", ln) for ln in lines)]
    out = []
    if seen:
        out.append(f"     --- slam_toolbox reached: {' -> '.join(seen)}")
        if "Activating" not in seen and lifecycle is not None and "active" not in lifecycle:
            # The log alone reads the same for both; the node's own answer does
            # not. A node inside on_configure cannot serve get_state.
            out.append(f"     it never finished configuring: asked for its lifecycle state it answered"
                       f" '{lifecycle or 'nothing'}', so it is stuck inside its configure step,"
                       f" not waiting in `inactive`")
        elif "Activating" not in seen:
            out.append("     it never activated: the lifecycle node is stuck in `inactive`, so"
                       " no map is published and the map frame never exists")
    else:
        out.append("     --- slam_toolbox logged no lifecycle transition at all")

    pat = re.compile(r"(?:Message Filter dropping message|discarding message|queue is full|"
                     r"Failed to compute odom pose|Unable to get transform|"
                     r"Could not transform|Lookup would require extrapolation|"
                     r"Invalid frame ID|does not exist|"
                     r"failed to load|plugin|solver|"
                     r"scan (?:topic )?(?:is )?(?:empty|not)|no laser)", re.I)
    counts: dict = {}
    exemplar: dict = {}
    for line in lines:
        if pat.search(line):
            msg = line.strip()
            for cut in (" [ERROR] ", " [WARN] ", " [INFO] "):
                if cut in msg:
                    msg = msg.split(cut)[-1]
            # Two complaints are the same complaint when only their numbers
            # differ -- a dropped-scan message carries a moving timestamp and
            # would otherwise fill the whole report with one fault.
            key = re.sub(r"[0-9]+(?:\.[0-9]+)?", "N", msg)
            counts[key] = counts.get(key, 0) + 1
            if key not in exemplar:
                exemplar[key] = msg[:400] + _tf_frames(msg) + _tf_lateness(msg)
    if counts:
        out.append("     --- what slam_toolbox complained about (distinct, most frequent first) ---")
        for key, n in sorted(counts.items(), key=lambda kv: -kv[1])[:keep]:
            out.append(f"     {n:5d}x {exemplar[key]}")
    else:
        out.append("     (slam.log logged no transform, scan or plugin complaint)")
    return "\n".join(out)


def _tf_frames(msg: str) -> str:
    """Which transform the lookup wanted, as a note, or "" when tf2 did not say.

    tf2 puts the frames at the very END of the message -- "...when looking up
    transform from frame [odom] to frame [map]" -- so the 400-character cut
    that keeps the timestamps throws the frames away. On 2026-09-23 a 102 was
    reported as a 20.9 ms future request "when looking " and the two candidate
    publishers (slam_toolbox at 50 Hz for map->odom, the EKF at 50 Hz for
    odom->base_link) could not be told apart, which is the difference between
    a SLAM fault and a filter fault.

    So the frames are lifted out and appended, exactly like the lateness.
    """
    m = re.search(r"looking up transform from frame \[([^\]]*)\] to frame \[([^\]]*)\]", msg)
    if not m:
        m = re.search(r"from frame \[?([A-Za-z0-9_/]+)\]? to frame \[?([A-Za-z0-9_/]+)\]?", msg)
    if not m:
        return ""
    return f" [the lookup was {m.group(1)} -> {m.group(2)}]"


def _tf_lateness(msg: str) -> str:
    """How stale the TF tree was, as a note to append, or "" when tf2 said nothing.

    "extrapolation into the future" reads like a clock skew and is usually a
    stall: the lookup asked for a time the tree had not reached yet because
    nothing had published since. The gap says which -- milliseconds is a busy
    host, seconds is a publisher that stopped.
    """
    m = re.search(r"Requested time ([0-9.]+) but the latest data is at time ([0-9.]+)", msg)
    if m:
        try:
            gap = float(m.group(1)) - float(m.group(2))
        except ValueError:
            return ""
        return f"   [TF tree was {gap * 1000:.0f} ms behind the request]"
    # The other direction, and the one that says "startup" rather than "late":
    # tf2 reports the EARLIEST entry when the request predates the buffer, so
    # the gap is how much history the buffer was still missing. Seen at 176 ms
    # on a leg 1/8, where the tree had only just begun to fill.
    m = re.search(r"Requested time ([0-9.]+) but the earliest data is at time ([0-9.]+)", msg)
    if not m:
        return ""
    try:
        gap = float(m.group(2)) - float(m.group(1))
    except ValueError:
        return ""
    return f"   [the TF buffer began {gap * 1000:.0f} ms after the request: it was still filling]"


# rmw's own line when a server could not deliver a service reply: the client's
# response reader had not matched yet. For a lifecycle transition that client is
# lifecycle_manager, which then waits for the reply forever.
_LOST_REPLY = re.compile(r"failed to send response to /([A-Za-z0-9_/]+)/change_state")


def wait_for_nav2_activation(timeout_sec: int = 240, log_tag: str = "nav2") -> tuple:
    """Watch logs/<log_tag>.log for lifecycle_manager's verdict.

    "Launched" and "active" are different events: one node that fails to
    configure aborts the whole managed set, after the healthy ones logged a
    clean configure. Returns (ok, detail); detail names the failed node when
    the log shows it.

    The window is four minutes because this stack is meant for a weak robot PC:
    twelve lifecycle nodes, each waiting on TF and a costmap, on a machine whose
    control loop makes 7-8 Hz. 90 s expired mid-bringup on a loaded bench host
    and the run reported "the stack never activated" about a stack that was
    still coming up.
    """
    log_path = os.path.join(LOG_DIR, f"{log_tag}.log")   # this run's, never a previous one's
    deadline = time.time() + timeout_sec
    while time.time() < deadline:
        try:
            with open(log_path, "r", errors="replace") as fh:
                text = fh.read()
        except OSError:
            text = ""
        if "Failed to bring up all requested nodes" in text:
            who = ""
            for line in text.splitlines():
                if "Failed to change state for node" in line:
                    who = line.rsplit(":", 1)[-1].strip()
            fatal = [ln for ln in text.splitlines() if "[FATAL]" in ln]
            detail = f"node '{who}' failed to configure" if who else "a node failed to configure"
            if fatal:
                detail += f" -- {fatal[-1].split('] ', 2)[-1].strip()}"
            return False, detail
        if "Managed nodes are active" in text:
            return True, "managed nodes are active"
        # No verdict is coming: say so now rather than after four minutes.
        lost = _LOST_REPLY.search(text)
        if lost:
            return False, (f"{lost.group(1)} could not deliver its change_state reply to "
                           f"lifecycle_manager, which waits for it forever")
        time.sleep(1.0)
    return False, f"lifecycle_manager reported neither success nor failure within {timeout_sec}s"


def start_nav2(cmd: str, distro: str, bg_processes: list, stack_processes: list,
               tag: str = "nav2") -> tuple:
    """Launch Nav2 and wait for it to activate, restarting it once if it hangs. Returns (ok, detail, log_path).

    lifecycle_manager drives twelve servers through configure and activate,
    one service call each. When a server's reply cannot be delivered -- rmw
    logs "failed to send response to /<node>/change_state (timeout)", because
    the manager's response reader had not matched yet -- the call never
    returns and Nav2 never activates. The RP2040 jazzy 2wd leg of gate
    20260926-disp8 stopped exactly there, on route_server; the same line is in
    26 of 1683 Nav2 starts kept on the bench cells since 2026-09-22, and not
    one of those 26 activated; on the cell counted in full, the 3 of 105 starts
    that never activated were exactly its 3 with the line. It is a discovery
    race, so a new launch clears it: restart once, into logs/nav2_retry.log.

    A manager that REPORTS a failure ("Failed to bring up all requested
    nodes") has named a real fault -- a plugin that will not load, a bad
    parameter -- and a restart would only hide it, so that is reported, not
    retried.
    """
    for attempt, tag in enumerate((tag, f"{tag}_retry")):
        proc = launch_bg(cmd, log_tag=tag, distro=distro)
        bg_processes.append(proc)
        stack_processes.append(("nav2", proc))
        log_path = os.path.join(LOG_DIR, f"{tag}.log")
        print("  Waiting for Nav2 lifecycle activation...")
        ok, detail = wait_for_nav2_activation(log_tag=tag)
        if ok:
            print("  ✅ Nav2 stack active." + (" (Nav2 needed a restart)" if attempt else ""))
            return True, detail, log_path
        try:
            with open(log_path, errors="replace") as fh:
                reported = "Failed to bring up all requested nodes" in fh.read()
        except OSError:
            reported = False
        if attempt == 0 and not reported:
            print(f"  ⚠️ Nav2 did not activate: {detail}")
            print("  ↻ restarting Nav2 once: a new launch matches its services afresh.")
            _stop_group_and_wait(proc)
            stack_processes[:] = [(t, q) for t, q in stack_processes if q is not proc]
            bg_processes[:] = [q for q in bg_processes if q is not proc]
            continue
        return False, detail, log_path
    return False, detail, log_path


def _odom_xy(distro: str):
    """The base's current (x, y) from one /odom/unfiltered message, or None."""
    res = run_ros("ros2 topic echo --once --field pose.pose.position /odom/unfiltered",
                  timeout=15, distro=distro)
    m = re.search(r"x:\s*(-?[0-9.eE+-]+)\s*y:\s*(-?[0-9.eE+-]+)", res.stdout or "")
    return (float(m.group(1)), float(m.group(2))) if m else None


def map_extent(text: str):
    """(x0, y0, x1, y1) in metres from `ros2 topic echo --field info /map` output, or None."""
    res = re.search(r"resolution:\s*([0-9.eE+-]+)", text or "")
    w = re.search(r"\bwidth:\s*(\d+)", text or "")
    h = re.search(r"\bheight:\s*(\d+)", text or "")
    o = re.search(r"origin:\s*position:\s*x:\s*(-?[0-9.eE+-]+)\s*y:\s*(-?[0-9.eE+-]+)", text or "")
    if not (res and w and h and o):
        return None
    r, x0, y0 = float(res.group(1)), float(o.group(1)), float(o.group(2))
    return (x0, y0, x0 + int(w.group(1)) * r, y0 + int(h.group(1)) * r)


def map_surrounds_origin(distro: str, margin: float = 0.5, say: bool = False) -> bool:
    """Does the latest /map reach `margin` past the start pose (0, 0) on every side?"""
    # VOLATILE, so it waits for SLAM's next publish (map_update_interval, 5 s):
    # joining the latched history instead handed back the FIRST map it kept --
    # the same forward-only extent at every poll while the map grew behind it
    # (measured 2026-09-26, both distros).
    res = run_ros("ros2 topic echo --once --qos-durability volatile "
                  "--qos-reliability reliable --field info /map", timeout=15, distro=distro)
    ext = map_extent(res.stdout)
    if say:
        print("     map spans " + (f"x {ext[0]:+.2f}..{ext[2]:+.2f}, y {ext[1]:+.2f}..{ext[3]:+.2f}"
                                   if ext else "(no /map read)"), flush=True)
    return bool(ext) and ext[0] <= -margin and ext[1] <= -margin and ext[2] >= margin and ext[3] >= margin


# How far from (0, 0) the base and the EKF may sit after the reset and still
# count as "at the origin". The goal is 3 m away and the start gap the gate
# needs is 1 m, so a few cm change nothing; 0.05 argued with a healthy GenDrv.
ORIGIN_TOL = 0.10
# How far from the origin the robot may be when SLAM starts. The goal is 3 m
# away and the gate needs a 1 m start gap, so a few cm are immaterial.
POSE_START_TOL = 0.25
# The firmware puts a simulated pose back at the origin only when its agent was
# gone at least this long (main.cpp SIM_POSE_RESET_AFTER_MS): a shorter gap is
# the same run's session rebuilt after a blip, and resetting the pose there once
# teleported the robot home in the middle of a Nav2 goal. The pose reset below
# restarts the bringup, and it keeps the agent down for longer than this, or the
# new session would count as the same run and keep the pose it exists to clear.
SIM_POSE_RESET_AFTER_S = 3.0


def _odom_speed(distro: str):
    """|v| of the base from one /odom/unfiltered message, or None."""
    res = run_ros("ros2 topic echo --once --field twist.twist.linear /odom/unfiltered",
                  timeout=15, distro=distro)
    m = re.search(r"x:\s*(-?[0-9.eE+-]+)\s*y:\s*(-?[0-9.eE+-]+)", res.stdout or "")
    return math.hypot(float(m.group(1)), float(m.group(2))) if m else None


def _ekf_xy(distro: str):
    """The EKF's current (x, y) from one /odom message -- what Nav2 steers by -- or None."""
    res = run_ros("ros2 topic echo --once --field pose.pose.position /odom",
                  timeout=15, distro=distro)
    m = re.search(r"x:\s*(-?[0-9.eE+-]+)\s*y:\s*(-?[0-9.eE+-]+)", res.stdout or "")
    return (float(m.group(1)), float(m.group(2))) if m else None


def wait_for_topic(topic_name: str, timeout_sec: int = 30, require_publisher: bool = False,
                   distro: str = "lyrical", require_message: str = None) -> bool:
    """Wait for a topic to exist, to have a publisher, or to actually carry data.

    `require_message` is a field path to echo, and it is the only one of the
    three that proves anything about a LIFECYCLE node. slam_toolbox creates its
    publishers in on_configure(), so /map is listed and has a publisher the
    moment the node configures -- whether or not it ever activates. A pico2
    release test passed this gate with "✅ /map is active" against a
    slam_toolbox that had logged "Configuring", chosen its solver and then
    stopped; the map frame never existed, and Nav2 failed thirty seconds later
    with planner_server unable to transform base_link to map. The gate named
    the wrong step, which is worse than no gate.

    Each echo gets 15 s, not 5: on the UNO Q's Cortex-A53 a cold `ros2 topic
    echo --once` of a latched topic took 3.5-5.1 s on an IDLE board (CLI start
    plus discovery). Under Nav2 load the 5 s bound timed out on a slam_toolbox
    that was active and publishing, and the leg failed "SLAM: no map was
    published" with Nav2 then reaching 8/8 on that map.
    """
    start = time.time()
    while time.time() - start < timeout_sec:
        try:
            if require_message:
                left = timeout_sec - (time.time() - start)
                echo_s = max(5, min(15, int(left)))
                res = run_ros(f"timeout {echo_s} ros2 topic echo {topic_name} --once "
                              f"--field {require_message} 2>/dev/null",
                              timeout=echo_s + 5, distro=distro)
                if res.returncode == 0 and res.stdout.strip():
                    return True
            elif require_publisher:
                # 15 s and no daemon, as the echo: the UNO Q's CLI takes 3.5-5.1 s to start idle,
                # so a 5 s bound under SLAM and Nav2 timed out on every try and a board that was
                # back read "did not come back" for 120 s (2026-10-15); the daemon's cached graph
                # answers for a node that has gone.
                res = run_ros(f"timeout 15 ros2 topic info --no-daemon {topic_name} 2>/dev/null",
                              timeout=20, distro=distro)
                if res.returncode == 0:
                    for line in res.stdout.splitlines():
                        if "Publisher count:" in line:
                            parts = line.split(":")
                            if len(parts) > 1 and int(parts[1].strip()) > 0:
                                return True
            else:
                res = run_ros(f"ros2 topic list | grep -w '{topic_name}'", timeout=5, distro=distro)
                if res.returncode == 0 and topic_name in res.stdout:
                    return True
        except Exception:
            pass
        time.sleep(1.0)
    return False



def slam_lifecycle_state(distro: str) -> str:
    """slam_toolbox's lifecycle state in its own words ("inactive [2]"), or "" when it does not answer.

    --no-daemon: the ros2 CLI daemon caches the graph, and it was measured
    answering "Node not found" for 36 s straight about a slam_toolbox that was
    active at the time, in the same container where --no-daemon answered
    "active [3]" at once. A question put to the cache can be told the node is
    not there.
    """
    res = run_ros("ros2 lifecycle get --no-daemon /slam_toolbox", timeout=15, distro=distro)
    return (res.stdout or "").strip() if res.returncode == 0 else ""


def _stop_group_and_wait(proc, grace_s: float = 10.0):
    """stop_bg, then wait for the whole process GROUP to be gone.

    stop_bg returns once `ros2 launch` exits. A restart must also know that the
    node it launched is gone: two /slam_toolbox nodes on one graph share one
    name, and a lifecycle call or a map->odom lookup may reach either.
    """
    try:
        pgid = os.getpgid(proc.pid)
    except Exception:
        pgid = None
    stop_bg(proc)
    if pgid is None:
        return
    t0 = time.time()
    while time.time() - t0 < grace_s:
        try:
            os.killpg(pgid, 0)
        except ProcessLookupError:
            return
        time.sleep(0.5)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def start_slam(cmd: str, distro: str, bg_processes: list, stack_processes: list) -> list:
    """Launch SLAM and see a map, repairing the two ways slam_toolbox fails to start. Returns failures.

    slam_toolbox is a lifecycle node and its own launch file drives the
    transitions, so it can stop short in two places, and the lifecycle state it
    answers with is what tells them apart:

    `inactive` -- configured, activation never asked for. The launch file
    activates from an event handler fed by one volatile ~/transition_event
    message; when that message is missed the node sits in `inactive` forever.
    The transition is idempotent and cheap, so ask for it directly.

    no answer (or a state that is neither) -- still INSIDE its configure. The
    Yahboom skid_steer jazzy leg of gate 20260926-disp8: "Configuring", the
    Ceres solver lines, then nothing, and not one of twelve `lifecycle get`s
    over 36 s was answered: the node spins one thread, and it was inside
    on_configure, so nothing served get_state. A manual activate cannot rescue
    that node; it was asked, and a Nav2 with no map frame failed behind it.
    The same log signature is in 11 of 1668 SLAM starts kept on the bench
    cells since 2026-09-22, on every board kind. A new process configures, so
    restart it -- once. A node that answers `active` and still
    publishes no map is a different fault that a restart would only hide, so
    it is reported, not retried.

    Either way the map is published by a node that logged how it got there,
    and each attempt keeps its own log (slam.log, slam2.log): one run, one path.
    """
    for attempt, tag in enumerate(("slam", "slam2")):
        proc = launch_bg(cmd, log_tag=tag, distro=distro)
        bg_processes.append(proc)
        stack_processes.append(("slam", proc))
        log_path = os.path.join(LOG_DIR, f"{tag}.log")
        print("  Waiting for /map...")
        if wait_for_topic("/map", timeout_sec=40, distro=distro, require_message="info.width"):
            print("  ✅ /map is publishing." + (" (slam_toolbox needed a restart)" if attempt else ""))
            return []
        state = slam_lifecycle_state(distro)
        if "inactive" in state:
            print("  ⚠️ no map in 40 s and slam_toolbox is `inactive` — asking it to activate directly...")
            run_ros("ros2 lifecycle set --no-daemon /slam_toolbox activate", timeout=20, distro=distro)
            if wait_for_topic("/map", timeout_sec=30, distro=distro, require_message="info.width"):
                print("  ✅ /map is publishing (slam_toolbox needed a manual activate).")
                return []
            state = slam_lifecycle_state(distro)
            print(f"  ⚠️ still no map after a manual activate (slam_toolbox answers '{state or 'nothing'}').")
        elif "active" in state:
            print(f"  ⚠️ no map in 40 s from a slam_toolbox that answers '{state}'.")
        else:
            print(f"  ⚠️ no map in 40 s and slam_toolbox answers '{state or 'nothing'}': "
                  f"it has not finished configuring.")
        # Not "check logs/slam.log" -- that file dies with this leg's
        # container. Read it here, while it exists.
        print(_slam_complaints(log_path, lifecycle=state))
        if attempt == 0 and "active" not in state:
            print("  ↻ restarting SLAM once: a new process configures.")
            _stop_group_and_wait(proc)
            stack_processes[:] = [(t, q) for t, q in stack_processes if q is not proc]
            bg_processes[:] = [q for q in bg_processes if q is not proc]
            continue
        return ["SLAM: no map was published"]
    return ["SLAM: no map was published"]

# ------------------------------------------------------------------- firmware
def clearance_step(args, params: dict, controller_cfg: dict, need: float, save: str = "",
                   max_travel: float = None) -> bool:
    """The room round a real robot (clearance.py): True when nothing is within `need` m,
    after inching it there when the run moves the robot. A run that commands no motion
    (--topics-only) only reports, and never fails on it."""
    import gen_firmware_header
    radius = gen_firmware_header.nav2_robot_radius(params)
    stamped = " --stamped" if wants_stamped_cmd_vel(args.distro, controller_cfg, params) else ""
    moves = not args.topics_only
    verb = "inch" if (moves and args.inch) else "check"
    cmd = (f"python3 {os.path.join(REPO_ROOT, 'scripts', 'clearance.py')} {verb} --need {need:.2f} "
           f"--radius {radius:.2f}{stamped}{blind_flags(controller_cfg, look=moves)}{holonomic_flag(params)}"
           + (f" --max-travel {max_travel if max_travel is not None else args.inch_max:.2f}"
              if verb == "inch" else "")
           + (f" --save {save}" if save else "")
           + last_map_flag(args, controller_cfg, moves))
    res = run_ros(cmd, timeout=300, distro=args.distro)
    for ln in (res.stdout or "").splitlines():
        print(ln if ln.startswith("  ") else "  " + ln)
    if res.returncode != 0 and res.stderr:
        print(f"  STDERR:\n{res.stderr[-1500:]}")
    if res.returncode != 0 and not moves:
        print("  (reported only: this run commands no motion)")
        return True
    return res.returncode == 0


def odom_pose(distro: str):
    """(x, y, yaw) of one /odom message (the EKF's), or None."""
    r = run_ros("ros2 topic echo --once /odom nav_msgs/msg/Odometry --field pose.pose", timeout=20, distro=distro)
    try:
        doc = yaml.safe_load((r.stdout or "").split("---")[0])
        p, q = doc["position"], doc["orientation"]
        yaw = math.atan2(2.0 * (q["w"] * q["z"] + q["x"] * q["y"]), 1.0 - 2.0 * (q["y"] ** 2 + q["z"] ** 2))
        return (float(p["x"]), float(p["y"]), yaw)
    except Exception:
        return None


def ekf_set_pose(pose, distro: str) -> bool:
    """robot_localization's set_pose: the EKF's state becomes `pose` (x, y, yaw) in odom, at rest."""
    x, y, yaw = pose
    req = ("{pose: {header: {frame_id: odom}, pose: {pose: {position: {x: %.6f, y: %.6f, z: 0.0}, "
           "orientation: {x: 0.0, y: 0.0, z: %.9f, w: %.9f}}}}}" % (x, y, math.sin(yaw / 2), math.cos(yaw / 2)))
    r = run_ros(f"ros2 service call /set_pose robot_localization/srv/SetPose \"{req}\"", timeout=30, distro=distro)
    return r.returncode == 0 and "response" in (r.stdout or "")


def slam_pause_toggle(distro: str) -> bool:
    """slam_toolbox's pause_new_measurements -- a TOGGLE: call it exactly twice."""
    r = run_ros("ros2 service call /slam_toolbox/pause_new_measurements slam_toolbox/srv/Pause \"{}\"",
                timeout=30, distro=distro)
    return r.returncode == 0 and "response" in (r.stdout or "")


def self_return_step(args, params_path: str) -> str:
    """Nav2 is up: does its collision monitor see the robot itself? '' when not; else why the
    Nav2 step is refused (self_returns.py: the arcs, the ranges and the mask sector to add).

    Returns inside the footprint -- a LiDAR seeing its own mount just past lidar.mask.sectors --
    are a collision in progress to the monitor, which then holds every command at zero: on a
    mecanum robot Nav2 came up active, cmd_vel_smoothed carried 0.03 m/s, /cmd_vel stayed 0.00
    for 180 s a leg, and the clearance step had passed (it drops returns that near as the
    robot's body). Nothing moves here. No scan read is not a refusal: the goals say the rest."""
    res = run_ros(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'self_returns.py')} "
                  f"--params {params_path}", timeout=60, distro=args.distro)
    for ln in (res.stdout or "").splitlines():
        print(ln if ln.startswith("  ") else "  " + ln)
    if res.returncode == 1:
        why = next((ln for ln in (res.stdout or "").splitlines()
                    if ln.startswith("SELF_RETURNS REFUSED: ")), "")
        return why[len("SELF_RETURNS REFUSED: "):] or "LiDAR returns inside the robot's footprint"
    if res.returncode not in (0, 2):
        print(f"  ⚠️ the self-return check did not run (exit {res.returncode})"
              + (f": {res.stderr.strip()[-300:]}" if res.stderr and res.stderr.strip() else ""))
    return ""


def blind_flags(controller_cfg: dict, look: bool = True) -> str:
    """clearance.py's --blind for each lidar.mask sector (its margin included): the robot's own
    mast or deck is there, so the LiDAR sees nothing beyond it. With `look` (a run that moves
    the robot), --look-around too: it turns in place to see those bearings before judging the
    room. '' for a LiDAR with nothing masked."""
    import lidar_mask
    m = lidar_mask.mask_config(controller_cfg)
    out = "".join(f" --blind {(a - m['margin_deg']) % 360.0:g}:{min(359.0, w + 2 * m['margin_deg']):g}"
                  for a, w in m["sectors"])
    return out + (" --look-around" if out and look else "")


def last_map_flag(args, controller_cfg: dict, moves: bool) -> str:
    """clearance.py's --map: the last run's saved map (this run's is written only at its end),
    which stands in for the LiDAR's masked sector when no open ground is in sight -- if the
    live scan fits it at one pose. '' for a robot with nothing masked or a run that does not move."""
    path = f"{args.map_output}.yaml"
    if not moves or not blind_flags(controller_cfg, look=False) or not os.path.exists(path):
        return ""
    return f" --map {path}"


def holonomic_flag(params: dict) -> str:
    """clearance.py home's --holonomic for a mecanum base, which slides home with its heading
    held (a masked LiDAR keeps facing the snapshot); '' for the rest."""
    base = str((params.get("kinematics") or {}).get("base_type", "2wd")).lower()
    return " --holonomic" if base == "mecanum" else ""


def home_guesses(transcript: str) -> str:
    """clearance.py home's --guess for test_acc's own count of where it ended: the last HOME
    line of its transcript, once with the gyro's yaw and once with the wheels' (they disagree
    by 20-30 deg on a mecanum base, either way); '' without one. Only more first-fix starts:
    the fix's gate still judges them against the snapshot."""
    try:
        text = open(transcript, encoding="utf-8", errors="replace").read()
    except OSError:
        return ""
    found = re.findall(r"HOME \w+ x=(-?[\d.]+) y=(-?[\d.]+) yaw_imu=(-?[\d.]+) yaw_wheels=(-?[\d.]+)", text)
    if not found:
        return ""
    x, y, yi, yw = found[-1]
    return "".join(f" --guess {yaw}:{x}:{y}" for yaw in dict.fromkeys((yi, yw)))


TEST_ACC_PHASE_S = 1.0      # each run's drive phase (the firmware's ta_ms, 1000 unless --set)
TEST_ACC_COAST_S = 0.1      # what the robot rolls on after the motors stop
TEST_ACC_MARGIN_M = 0.05


TEST_ACC_TRAVEL_M = 2.5   # how far test_acc's room check may move the robot to find its room


def test_acc_room(params: dict, floor: float) -> float:
    """The room test_acc needs all round, m: its full-power phase carries the robot's edge
    v_max * (phase + coast) past where it stood, plus the robot's own radius and a margin --
    or `floor`, whichever is more. A fixed 1.0 m let a mecanum robot doing 0.73 m/s reach
    1.11 m from where it started (and the firmware itself asks for 2 m); a faster robot
    would have met the wall."""
    import drivetrain_report
    import gen_firmware_header
    try:
        d = drivetrain_report.drivetrain(params)
        v = float(d["motor_rpm"]) * float(d["circ"]) / 60.0
    except Exception:
        return floor
    need = (gen_firmware_header.nav2_robot_radius(params)
            + v * (TEST_ACC_PHASE_S + TEST_ACC_COAST_S) + TEST_ACC_MARGIN_M)
    return max(floor, round(need, 2))


def test_acc_phase(args, params: dict, controller_cfg: dict, params_path: str, pio_env: str,
                   serial_port: str, flash_baud: int, controller: str, robot_name: str,
                   sim: bool = False) -> tuple:
    """test_acc with the EKF and SLAM kept out of it.

    test_acc runs as its own application, so for the whole of it the board publishes
    no /odom/unfiltered and no /imu/data -- and robot_localization, with no
    measurements, goes on predicting from its last velocity and acceleration. On a
    real robot (2026-10-11) /odom ran off in a straight line at a frozen heading,
    0.2 m then 2.2 m per half second, while the robot spun in place; when the board
    came back, odom sat ~300 m from the truth, SLAM had followed it, and Nav2's next
    goal aborted INCOHERENT. So: SLAM takes no new measurements while test_acc runs,
    and once the robot is back where it started (by the LiDAR, not the odometry) the
    EKF is set to the pose /odom had then -- the pose of the start snapshot, taken after any
    inching, not the pose before it: set back to the earlier one, a robot that had inched
    0.6 m for room came home 0.6 m from where /odom then said it was, and SLAM's narrow
    search window could not take that back. The Sim MCU never stops publishing."""
    if sim:
        return _test_acc_body(args, params, controller_cfg, params_path, pio_env, serial_port,
                              flash_baud, controller, robot_name, sim=True)
    pose0 = odom_pose(args.distro)
    paused = slam_pause_toggle(args.distro)
    print(f"  odometry before test_acc: {'(%+.3f, %+.3f, %+.1f deg)' % (pose0[0], pose0[1], math.degrees(pose0[2])) if pose0 else 'not read'};"
          f" SLAM {'paused' if paused else 'NOT paused (the service did not answer)'}")
    state = {}
    try:
        return _test_acc_body(args, params, controller_cfg, params_path, pio_env, serial_port,
                              flash_baud, controller, robot_name, sim=False, state=state)
    finally:
        pose_home = state.get("pose_home") or pose0
        if pose_home and state.get("home"):
            ok = ekf_set_pose(pose_home, args.distro)
            print(f"  the EKF set back to the pose before test_acc: {'done' if ok else 'FAILED (set_pose did not answer)'}")
        elif pose_home:
            print("  the EKF left as it is: the robot is not known to be back where test_acc started")
        if paused:
            print(f"  SLAM resumed: {'done' if slam_pause_toggle(args.distro) else 'FAILED (call it again by hand)'}")


def _test_acc_body(args, params: dict, controller_cfg: dict, params_path: str, pio_env: str,
                   serial_port: str, flash_baud: int, controller: str, robot_name: str,
                   sim: bool = False, state: dict = None) -> tuple:
    """--test-acc, between the initial map and the goals: (failure, tuned_params_path).

    Nav2 is already stopped. In order: room for full-power runs (test_acc_clearance all
    round, moving up to TEST_ACC_TRAVEL_M to find it) and that scan kept; test_acc over Wi-Fi or, on a
    serial robot, on its tty (test_acc_run.py: the tool by its boot escape, `acc`, and always the stop and
    `base`); back to the kept
    scan by the LiDAR (clearance.py home), which is where test_acc_phase() then sets
    the EKF back to its pose before test_acc (state["home"] says it got there); the plant identified and the PID
    gains and Nav2 limits derived from it (drivetrain_report.tune_from_test_acc) into
    a copy of the config for the rest of this run; and that copy's env written, so the
    board runs the new gains. The robot's own config is not rewritten: the command to
    keep the result is printed."""
    import gen_firmware_header
    import mcu_env
    import drivetrain_report
    battery_phase("test_acc")
    print(f"\n[6.2/6] [TEST_ACC] Measuring the drivetrain on the initial map...")
    on_serial = not sim and not mcu_env.transport_is_wifi(controller_cfg.get("transport"))
    found = {} if (sim or on_serial) else wireless_board(controller_cfg, params_path, params)
    if not sim and not on_serial and not found.get("ip"):
        return f"test_acc: '{robot_name}' did not answer on Wi-Fi", None
    snap = os.path.join(tempfile.gettempdir(), f"lino_testacc_start_{os.getpid()}.json")
    need = test_acc_room(params, args.test_acc_clearance)
    if need > args.test_acc_clearance:
        print(f"  room for test_acc: {need:.2f} m all round (its full-power phase at this "
              f"robot's top speed, plus its radius), not {args.test_acc_clearance:.2f} m")
    # 2.5 m of travel: clearance.py inch first moves straight to the open floor it sees (one
    # planned move), and a cluttered corner's nearest 1 m room was 1.3-2.7 m away (2026-10-15).
    if not clearance_step(args, params, controller_cfg, need, save=snap, max_travel=TEST_ACC_TRAVEL_M):
        return (f"test_acc: no room of {need:.2f} m found -- carry the robot to open floor with "
                f"{need:.2f} m clear all round and start again, or run without test_acc"), None
    if state is not None:
        try:
            odom = json.load(open(snap)).get("odom")
            state["pose_home"] = tuple(odom[:3]) if odom else None
        except (OSError, ValueError, TypeError):
            pass
    transcript = os.path.join(LOG_DIR, f"test_acc_{time.strftime('%Y%m%d-%H%M%S')}.txt")
    if sim:
        # The firmware refuses test_acc on simulated wheels (test_acc.cpp: a table
        # measured off the simulator would invite tuning from a model); the same
        # model, stepped on the host on test_acc's own profile, is the honest stand-in.
        m = drivetrain_report.run_test_acc(drivetrain_report.drivetrain(params))
        with open(transcript, "w", encoding="utf-8") as fh:
            fh.write(f"MAX VEL {m['max_vel']:6.2f}   0.00 m/s    0.00 rad/s\n"
                     f"time to 0.9x max vel {m['t_to_90']:6.2f} sec\n[test_acc] done (host model)\n")
        print(f"  Sim MCU: test_acc's model on the host -- MAX VEL {m['max_vel']:.2f} m/s, "
              f"0.9x in {m['t_to_90']:.2f} s (nothing moves)")
        res = subprocess.CompletedProcess([], 0, "", "")
    else:
        res = run_streamed([sys.executable, "-u", os.path.join(REPO_ROOT, "scripts", "test_acc_run.py"),
                            "--params", params_path, "--env", pio_env, "--port", serial_port,
                            "--baud", str(flash_baud), "--controller", controller, "--transcript", transcript]
                           # a serial robot's tool console is its tty at the micro-ROS rate, not the
                           # upload rate the env writes use
                           + (["--serial", "--console-baud", str(int(controller_cfg.get("baudrate", 921600)))]
                              if on_serial else ["--ip", found["ip"]]),
                           timeout=900, log_tag="test_acc", prefix="  ")
        try:
            BATTERY["test_acc"] = battery_sag.test_acc_figures(open(transcript, encoding="utf-8").read())
        except OSError:
            pass
        # `base` restarts the board: a new micro-ROS session, then the scan again. Data, not a
        # listing: only a message proves the board opened a session with the agent again.
        if not wait_for_topic("/odom/unfiltered", timeout_sec=120, distro=args.distro,
                              require_message="header.stamp"):
            return "test_acc: micro-ROS did not come back after base", None
        wait_for_topic("/scan", timeout_sec=90, distro=args.distro, require_message="header.frame_id")
        # The drive home is closed on /odom, and the EKF has dead-reckoned with no measurements
        # for the whole of test_acc (2026-10-15, a tracked robot: 1-3 m/s along a frozen heading, 258 m
        # by the end; the drive home refused and the EKF was never set back). Stop it first:
        # the snapshot's pose, at rest. Home places the robot by the LiDAR and needs only the
        # odometry's increments to be true; the pose is set again once it is there.
        pose_home = (state or {}).get("pose_home")
        if pose_home:
            ok = ekf_set_pose(pose_home, args.distro)
            print(f"  the EKF stopped for the drive home (set to the start snapshot's pose): "
                  f"{'done' if ok else 'FAILED (set_pose did not answer)'}")
    radius = gen_firmware_header.nav2_robot_radius(params)
    stamped = " --stamped" if wants_stamped_cmd_vel(args.distro, controller_cfg, params) else ""
    print("  Back to where test_acc started, by the LiDAR...")
    home = run_ros(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'clearance.py')} home --snap {snap} "
                   f"--radius {radius:.2f}{stamped}{holonomic_flag(params)}{home_guesses(transcript)}"
                   f"{blind_flags(controller_cfg, look=False)}",
                   timeout=180, distro=args.distro)
    for ln in (home.stdout or "").splitlines():
        print(ln if ln.startswith("  ") else "  " + ln)
    if home.returncode != 0:
        for ln in (home.stderr or "").strip().splitlines()[-8:]:
            print("  | " + ln)
        return "test_acc: not back where it started (the map and the odometry now disagree)", None
    if state is not None:
        state["home"] = True
    if res.returncode != 0:
        return "test_acc: did not finish (see TEST_ACC_FAILED above)", None
    try:
        text = open(transcript, encoding="utf-8").read()
    except OSError:
        return f"test_acc: no transcript at {transcript}", None
    tuned = json.loads(json.dumps(params))
    tuned.setdefault("robot", {}).setdefault("name", robot_name)
    changed = drivetrain_report.tune_from_test_acc(tuned, text)
    if changed is None:
        return "test_acc: the transcript identifies no plant (no IDENT, no MAX VEL)", None
    step = (tuned.get("kinematics") or {}).get("step_response") or {}
    print(f"  measured: {step.get('max_vel')} m/s, 0.9x in {step.get('t_to_90')} s ({step.get('source', 'MAX VEL')})")
    for k, v in changed.items():
        print(f"    {k}: {v['from']} -> {v['to']}")
    if not changed:
        print("    (the derived values are the ones the config already has)")
    tuned_path = os.path.join(tempfile.gettempdir(), f"{robot_name}_tuned_{os.getpid()}.yaml")
    with open(tuned_path, "w", encoding="utf-8") as fh:
        yaml.safe_dump(tuned, fh, sort_keys=False)
    print(f"  this run continues on {tuned_path}. To keep it: python3 scripts/drivetrain_report.py "
          f"--params {params_path} --from-test-acc {transcript} --write")
    if sim and any(k.startswith("kinematics.") for k in changed):
        print("  Sim MCU: its env is read at start, so new gains take effect on the next bringup.")
    elif any(k.startswith("kinematics.") for k in changed):
        print("  the new gains to the board (env block, app=base)...")
        if not write_env_only(pio_env, serial_port, flash_baud, tuned_path, controller, timeout=300):
            return "test_acc: the tuned env block was not written", None
        if not wait_for_topic("/odom/unfiltered", timeout_sec=120, distro=args.distro,
                              require_message="header.stamp"):
            return "test_acc: micro-ROS did not come back after the tuned env", None
        wait_for_topic("/scan", timeout_sec=90, distro=args.distro, require_message="header.frame_id")
    return "", tuned_path


def pio_available(distro: str) -> bool:
    return run_ros("command -v pio >/dev/null 2>&1", timeout=15, distro=distro).returncode == 0


def firmware_source(mode: str, pio_env: str, distro: str) -> tuple:
    """("build", None) or ("prebuilt", <dir>): where the image for this run comes from.

    auto: build when PlatformIO is on this machine (a developer's tree should
    track the tree), otherwise the release image for this env, fetched if it is
    not already in firmware/prebuilt/. Building is the exception on a robot; a
    Pi can, through `docker compose run --rm pio pio run -e <env>`, but most
    users never need to.
    """
    if is_unoq_env(pio_env):
        if mode == "build":
            raise SystemExit("❌ The UNO Q's firmware is built with Zephyr (firmware/zephyr/unoq/build.sh), "
                             "not here. Use the release image (--firmware prebuilt) or package your own "
                             "build into firmware/prebuilt/ with scripts/package_unoq.py.")
        profile = "unoq"  # one distro-independent image, not unoq-<distro>
        local = os.path.join(REPO_ROOT, "firmware", "prebuilt", profile)
        try:
            return "prebuilt", fetch_prebuilt.fetch(profile)
        except SystemExit:
            if os.path.isfile(os.path.join(local, "firmware.elf")):
                print(f"  ⚠️  no {profile} in the release; using the image in {local}")
                return "prebuilt", local
            raise
    if mode == "build":
        return "build", None
    if mode == "auto" and pio_available(distro):
        return "build", None
    profile = fetch_prebuilt.profile_for_env(pio_env)
    try:
        return "prebuilt", fetch_prebuilt.fetch(profile)
    except SystemExit as exc:
        if "DOWNLOAD TIMEOUT" in str(exc):
            raise              # a slow link: stop, and do not point at a build
        raise SystemExit(f"{exc}\n   (no PlatformIO here either; install it or use the pio build image)")


def probe_board(pio_env: str, port: str, baud: int, params_path: str,
                app: str = "base", prebuilt_dir: str = None) -> dict:
    """Ask the board what it is running before anything is written to it."""
    argv = [sys.executable, os.path.join(REPO_ROOT, "scripts", "mcu_probe.py"),
            "--env", pio_env, "--port", port, "--baud", str(baud),
            "--params", params_path, "--app", app, "--json"]
    if prebuilt_dir:
        argv += ["--prebuilt-dir", prebuilt_dir]
    res = subprocess.run(argv, capture_output=True, text=True, check=False)
    try:
        board = json.loads(res.stdout[res.stdout.index("{"):])
    except Exception:
        # A probe that cannot run must not read as "nothing to do", and must
        # not read as "stale" either: auto-update acts only on a board that
        # ANSWERED and answered differently. The env write stays on (4 KB,
        # reversible).
        print(f"  ⚠️  could not probe the board: "
              f"{(res.stderr or res.stdout or 'no output').strip().splitlines()[-1:]}")
        return {"verdict": "unknown", "needs_env_write": True, "firmware_differs": True,
                "probe_failed": True, "installed": {}, "local": {"git": "unknown"}, "_human": ""}
    try:
        import mcu_probe
        board["_human"] = mcu_probe.human(board)
    except Exception:
        board["_human"] = json.dumps(board, indent=2)
    return board


def sensors_for_mode(mode: str):
    """What --mode means for the env block's sensor flags.

    sim forces every sim_* flag on and real forces them off, whatever the
    config says; auto lets the YAML stand. This is the whole meaning of the
    switch: a config that describes a real LD19 run in simulation mode used to reach
    the board with sim_ld19 0, and /scan then structurally could not arrive.
    """
    return {"sim": "sim", "real": "real"}.get(mode)


def write_env_only(pio_env: str, port: str, baud: int, params_path: str,
                   controller: str, timeout: int = 600, sensors: str = None) -> bool:
    """The 4 KB write: the board's description, without touching its firmware."""
    argv = [sys.executable, "-u", os.path.join(REPO_ROOT, "scripts", "flash_mcu.py"), "--env-only",
            "--env", pio_env, "--port", port, "--baud", str(baud),
            "--params", params_path, "--firmware-name", controller,
            "--app", "base", "--total-timeout", str(timeout)]
    if sensors:
        argv += ["--sensors", sensors]
    return run_streamed(argv, timeout=timeout + 60, log_tag="flash", prefix="    | ").returncode == 0


def probe_unoq(prebuilt_dir: str) -> dict:
    """The UNO Q's probe: the MCU over SWD, and whether its flash holds this release image.

    There is no banner to ask for -- the micro-ROS link is the MCU's only line to Linux and
    the firmware's console is a RAM buffer -- so the question is put to the flash itself:
    OpenOCD's verify_image against the image this run would install.
    """
    import unoq_swd
    elf = os.path.join(prebuilt_dir, "firmware.elf")
    try:
        dev, uid = unoq_swd.identify()
        current = unoq_swd.verify(elf)
    except unoq_swd.SwdError as exc:
        return {"verdict": "unknown", "probe_failed": True, "firmware_differs": True,
                "installed": {}, "local": {}, "_human": f"SWD: {exc}"}
    try:
        man = json.load(open(os.path.join(prebuilt_dir, "manifest.json")))
    except Exception:
        man = {}
    local = {"git": man.get("commit", "?"), "distro": man.get("ros_distro", "?")}
    human = (f"STM32U5 DEV_ID 0x{dev:03x} uid={uid} on SWD\n"
             + ("flash holds this release image" if current else "flash holds a different image"))
    return {"verdict": "current" if current else "stale", "firmware_differs": not current,
            "installed": {"git": local["git"] if current else "a different image"},
            "local": local, "_human": human}


def flash_unoq(prebuilt_dir: str, params_path: str, mode: str, firmware: bool,
               distro: str = None) -> bool:
    """The env block, built from this config, and the application when asked, over SWD.

    The image is distro-independent and the contract is unified stamped:
    `auto` writes no stamped_cmd_vel key (the firmware defaults to
    TwistStamped on /cmd_vel), so the env block is identical across
    distros. Only an explicit config pin is written.
    """
    import unoq_swd
    env_bin = os.path.join(tempfile.gettempdir(), f"lino_unoq_env_{os.getpid()}.bin")
    cmd = [sys.executable, os.path.join(REPO_ROOT, "scripts", "mcu_env.py"), "build",
           "--params", os.path.abspath(params_path), "--out", env_bin, "--set", "app=base"]
    if distro:
        try:
            import yaml as _yaml
            with open(params_path) as _fh:
                cfg = _yaml.safe_load(_fh)
        except Exception:
            cfg = None
        pinned = None
        if isinstance(cfg, dict):
            pinned = (cfg.get("base_controller") or {}).get("stamped_cmd_vel")
            if pinned in (None, "auto", ""):
                pinned = (cfg.get("kinematics") or {}).get("stamped_cmd_vel")
        if pinned not in (None, "auto", ""):
            cmd += ["--set", f"stamped_cmd_vel={str(pinned).lower() in ('true', '1', 'yes')}"]
        # else: `auto` -- write nothing; firmware defaults to stamped on
        # every distro, keeping the env block byte-identical across distros.
    sensors = sensors_for_mode(mode)
    if sensors:
        cmd += ["--sensors", sensors]
    res = run_streamed(cmd, timeout=60, log_tag="flash", prefix="    | ")
    if res.returncode != 0 or not os.path.isfile(env_bin):
        print("  ❌ could not build the env block (a mixed simulation is refused; see above).")
        return False
    elf = os.path.join(prebuilt_dir, "firmware.elf") if firmware else None
    # The boot lines first: the flash ends in a reset, and with BOOT0 floating (arduino-router
    # off and no boot service) the STM32 would come up in its ROM bootloader, not the app.
    try:
        unoq_swd.set_boot_lines()
        print("  STM32 boot lines: " + ", ".join(f"line {o}={v}" for o, v in unoq_swd.BOOT_LINES)
              + f" on {unoq_swd.BOOT_CHIP} (BOOT0 low: the MCU boots its application)")
    except unoq_swd.SwdError as exc:
        print(f"  ⚠️  {exc}. The flash goes on; if the board was power-cycled with nothing setting "
              f"them, the STM32 may boot its ROM bootloader (docker/unoq/lino-stm32-boot.service).")
    print(f"  SWD: {'firmware.elf and ' if elf else ''}env block at 0x{unoq_swd.ENV_ADDR:08X}...")
    try:
        unoq_swd.flash(env_bin, elf)
    except unoq_swd.SwdError as exc:
        print(f"  ❌ {exc}")
        return False
    finally:
        try:
            os.remove(env_bin)
        except OSError:
            pass
    print("  ✅ written over SWD, the env block read back and matched, the MCU reset into it.")
    return True


def flash_firmware(pio_env: str, port: str, baud: int, params_path: str, controller: str,
                   source: str, prebuilt_dir: str, args) -> bool:
    """Write the image (and the env block) with flash_mcu.py — never `pio run -t upload`."""
    argv = [sys.executable, "-u", os.path.join(REPO_ROOT, "scripts", "flash_mcu.py"),
            "--port", port, "--baud", str(baud), "--firmware-name", controller,
            "--params", params_path, "--app", "base",
            "--timeout", str(args.flash_attempt_timeout), "--total-timeout", str(args.flash_timeout)]
    if source == "prebuilt":
        argv += ["--prebuilt", os.path.basename(prebuilt_dir)]
    else:
        argv += ["--firmware-dir", "firmware", "--env", pio_env]
    sensors = sensors_for_mode(args.mode)
    if sensors:
        argv += ["--sensors", sensors]
    return run_streamed(argv, timeout=args.flash_timeout + 60, log_tag="flash", prefix="    | ").returncode == 0


# ----------------------------------------------------------------------- main
def _dds_shm_files() -> int:
    try:
        return sum(1 for f in os.listdir("/dev/shm") if f.startswith("fastdds_"))
    except OSError:
        return 0


def clean_dds_shm(distro: str) -> None:
    """Remove the Fast DDS shared-memory segments of stacks that are dead.

    A stack that ends with a kill leaves its /dev/shm/fastdds_* behind, and on a robot
    computer that is not rebooted they pile up in RAM (2,632 files, 676 MB on an Arduino
    UNO Q after four days); a participant created among them took longer than the
    micro-ROS client's 1 s and the Sim MCU's node was refused. `fastdds shm clean` checks
    each segment's lock, so a stack still running keeps its own. The container's
    entrypoint does the same at every start; this covers a container that stays up."""
    before = _dds_shm_files()
    if not before:
        return
    run_ros("fastdds shm clean", timeout=300, distro=distro)
    after = _dds_shm_files()
    if after < before:
        print(f"[0/6] [DDS] removed {before - after} dead Fast DDS shared-memory files "
              f"({before} -> {after})")


def main():
    _default_distro = detect_default_distro()
    parser = argparse.ArgumentParser(
        description="Linorobot2 1-Click Bringup Pipeline (config, firmware, flash, topics, bringup, SLAM, Nav2, map)")
    parser.add_argument("--robot", default=None,
                        help=f"Robot to bring up -> <config dir>/<robot>_config.yaml (default: {DEFAULT_ROBOT})")
    parser.add_argument("--controller", "--target", dest="controller", default=None,
                        help="Override the robot's base controller / PlatformIO env (e.g. pico2, gendrv)")
    parser.add_argument("--distro", default=_default_distro, choices=["jazzy", "lyrical", "rolling", "auto"],
                        help="ROS 2 distribution")
    parser.add_argument("--mode", default=None, choices=["sim", "auto", "real"],
                        help="Bringup mode (default: auto for a real robot -- built from a design or "
                             "with a pin assigned -- and sim for a bare module or the Sim MCU robot)")
    parser.add_argument("--firmware", default="auto", choices=["auto", "build", "prebuilt"],
                        help="Where the image comes from: a local `pio run` (build), the release image "
                             "for this env (prebuilt), or build-if-PlatformIO-is-here (auto, default)")
    parser.add_argument("--goal-x", type=float, default=3.0, help="Nav2 goal X behind the obstacle wall (m)")
    parser.add_argument("--goal-y", type=float, default=0.0, help="Nav2 goal Y (m)")
    parser.add_argument("--map-output", default=os.path.join(cockpit_paths.maps_dir(), "one_click_map"),
                        help="Output path prefix for the map saver")
    parser.add_argument("--no-nav2", action="store_true", help="Skip Nav2 (run SLAM only)")
    parser.add_argument("--map", default="",
                        help="Navigate on this saved map (its .yaml) with AMCL instead of mapping "
                             "with SLAM: no SLAM runs, and the robot starts at the map's origin")
    parser.add_argument("--topics-only", action="store_true",
                        help="Stop after the topics: bringup, topic verification and the eight "
                             "manoeuvres, with no SLAM, no Nav2 and no map. What a REAL-sensor "
                             "run is for -- the chips answer on the bus and publish at rate. "
                             "Navigation on a bench mixes a real IMU with simulated wheels and "
                             "measures the bench, so it is not asked for here.")
    parser.add_argument("--flash", action="store_true",
                        help="Write the application even when the probe says the board already runs this build.")
    # Auto-update, ON by default: a stale board is brought to this tree's build
    # without being asked. Off leaves the board strictly alone -- the setting
    # for an assembled robot in the field. Neither touches the env block, which
    # is written on its own terms, and neither suppresses the blank-board install.
    parser.add_argument("--auto-update", dest="auto_update", action="store_true", default=True,
                        help="Update the firmware when the probe reports it stale (default: on).")
    parser.add_argument("--no-auto-update", dest="auto_update", action="store_false",
                        help="Never write the application on account of a stale verdict; --flash still overrides.")
    parser.add_argument("--skip-build", action="store_true", help="Flash what is already built; do not run pio")
    parser.add_argument("--skip-flash", action="store_true", help="Do not touch the board at all")
    parser.add_argument("--require-board", action="store_true",
                        help="Fail when no board is on the USB bus, instead of falling back to the "
                             "simulated MCU (sim_base_node). A bench leg wants this: a board that "
                             "dropped off the bus must not pass as a simulation.")
    parser.add_argument("--skip-mcu-check", action="store_true",
                        help="Flash even when the USB bus says the board is different silicon "
                             "than the config builds for")
    parser.add_argument("--explore-sec", type=int, default=15, help="Seconds to simulate mapping movement")
    parser.add_argument("--explore", dest="explore", action="store_true", default=None,
                        help="Map the space by frontier exploration (explore_lite driving Nav2) "
                             "instead of the fixed Nav2 goal; the robot returns to its start (default: on)")
    parser.add_argument("--no-explore", dest="explore", action="store_false",
                        help="Skip frontier exploration and fall back to the fixed Nav2 goal")
    parser.add_argument("--explore-beyond-room", action="store_true",
                        help="a real robot's goals may lie outside the room its LiDAR saw at the start "
                             "(several rooms); by default the motion guard cancels them")
    parser.add_argument("--explore-timeout", type=int, default=900,
                        help="Seconds the frontier exploration may take (default 900)")
    parser.add_argument("--explore-stop-volts", type=float, default=0.0,
                        help="stop exploring and drive home when the battery's median of 10 readings, under "
                             "load, falls under this (V; 0 = no check): a stop near the floor leaves the "
                             "walk home none (a hexapod stopped at 7.0 V read 6.45 V on its way back)")
    parser.add_argument("--explore-stall-s", type=float, default=None,
                        help="stop exploring and drive home when the robot moved under 5 cm and 15 deg on "
                             "the map in this many s (default 120 on a real robot, off in simulation; 0 = off)")
    parser.add_argument("--explore-min-area", type=float, default=0.0,
                        help="m² the explored map must reach for the run to pass (0 = no check); "
                             "a test in a known world sets it, since 'complete' only means no frontier was found")
    parser.add_argument("--world", choices=list(depth_camera.WORLDS.keys()), default=None,
                        help="Override simulated world: 'wall' (default obstacle room), "
                             "'rooms' (multi-room space for exploration), or 'map'")
    parser.add_argument("--host-laser", action="store_true",
                        help="Sim mode: /scan from the robot computer's simulated laser (sim_laser_node) "
                             "instead of the board's emulator -- for a board whose link cannot carry "
                             "its simulated scan (an ESP32 / ESP32-S3 UART at 921600, no LiDAR bridge)")
    parser.add_argument("--world-map", type=str, default=None,
                        help="Path to map .yaml to feed into the simulator as the physical world (--world map)")
    parser.add_argument("--drive-test", dest="drive_test", action="store_true", default=True,
                        help="Run the eight-manoeuvre drive suite after the topic gate (default: on)")
    parser.add_argument("--no-drive-test", dest="drive_test", action="store_false",
                        help="Skip the drive suite")
    # A real robot's room is checked before anything drives it (step 4.8, clearance.py).
    # A simulated robot is not: its room is the one the simulation draws.
    parser.add_argument("--real-checks", action="store_true",
                        help="a simulated run goes through the real robot's safety steps too: the "
                             "room check (and its inching), the motion guard round Nav2 and test_acc. "
                             "For the simulation gate; a real robot always has them.")
    parser.add_argument("--clearance", type=float, default=None,
                        help="Nothing nearer than this (m) before SLAM, Nav2 or test_acc moves the robot; "
                             "0 skips the check (default: 0.40, or the robot's radius + 0.15 when bigger, on a real robot with a LiDAR, off in "
                             "simulation -- give it to rehearse the step on the Sim MCU)")
    parser.add_argument("--no-inch", dest="inch", action="store_false", default=True,
                        help="When the room is short of --clearance, stop instead of inching the robot "
                             "slowly to where it is not")
    parser.add_argument("--inch-max", type=float, default=0.60,
                        help="Give up inching after this many metres (default: 0.60)")
    parser.add_argument("--test-acc", action="store_true",
                        help="Measure the drivetrain between the initial map and the goals: the map is "
                             "built on conservative Nav2 limits, test_acc runs (a real robot, serial or "
                             "Wi-Fi: the firmware's PID identification and full-power runs; the Sim MCU: the same "
                             "model run on the host), and Nav2 restarts on the gains and limits derived "
                             "from it")
    parser.add_argument("--test-acc-clearance", type=float, default=1.0,
                        help="The least room test_acc needs all round, m (default: 1.0; a fast robot needs more: "
                             "its full-power phase at top speed plus its radius, and the run asks for that)")
    # The stack STAYS UP. Pressing Start 1-Click is how a person gets a running
    # robot; tearing bringup, SLAM and Nav2 down the instant the pipeline
    # finished handed them one that had just been switched off, with no way to
    # drive it and nothing on /scan. The pipeline exits, its children keep
    # running, and scripts/robot_stack.py remembers them so the cockpit's Stop
    # buttons still have something to signal.
    #
    # --shutdown-when-done is for automation: a bench run that leaves a stack
    # behind floods the DDS domain for whatever runs next.
    parser.add_argument("--shutdown-when-done", dest="keep_running",
                        action="store_false", default=True,
                        help="Stop bringup, SLAM and Nav2 when the pipeline finishes "
                             "(default: leave them running until they are stopped)")
    parser.add_argument("--build-timeout", type=int, default=900,
                        help="Seconds allowed for the PlatformIO build (a first build downloads the toolchain)")
    parser.add_argument("--goal-round-trips", type=int, default=4,
                        help="drive to the goal behind the wall and back home this many times "
                             "(default 4); every leg must arrive and plan around the wall. "
                             "0 = a single one-way goal.")
    parser.add_argument("--no-pose-reset", dest="pose_reset", action="store_false",
                        help="do not return the simulated robot to the origin between the "
                             "drive suite and SLAM (simulation mode only; a real base is never touched)")
    parser.add_argument("--skip-bringup-check", action="store_true",
                        help="Move a real robot even when its bench bring-up (robot_bringup.py "
                             "status) is not complete")
    parser.add_argument("--require-goal", action="store_true",
                        help="the Nav2 goal must actually be reached -- judged by the "
                             "displacement from the goal pose, with Nav2's error_code "
                             "reported when it is not. A verified plan is not enough.")
    parser.add_argument("--goal-tolerance", type=float, default=None,
                        help="metres from the goal pose that count as reached (--require-goal). "
                             "Default: the robot's own Nav2 goal checker plus 5 cm -- asking "
                             "for tighter than Nav2's xy_goal_tolerance asks for something "
                             "Nav2 never promised, and a leg that ends inside its checker but "
                             "outside the gate leaves the next leg starting on top of its goal.")
    parser.add_argument("--home-yaw-tolerance", type=float, default=None,
                        help="radians: the leg home must also end facing the start heading "
                             "within this. Default: the robot's own Nav2 yaw_goal_tolerance "
                             "plus 0.10 -- a home reached facing elsewhere starts the next run "
                             "in a turned frame.")
    parser.add_argument("--goal-timeout", type=int, default=None,
                        help="seconds each Nav2 goal leg waits. Default: 180 when the goal "
                             "must be reached (--require-goal, or --goal-round-trips > 0, "
                             "which is the default), else 25 -- enough to see the planner "
                             "route around the wall. The goal sits BEHIND the wall "
                             "(x=2, y=-1.5..1.5), so the path around it is 7-8 m, or ~30 s "
                             "of driving at the 0.26 m/s these configs cap at, before any "
                             "rotation or recovery. Measured at 45 s: 899 commands at a full "
                             "0.260 m/s, the base tracking at 0.262, and still short. The "
                             "Start 1-Click passed no timeout and inherited 25 s for a leg "
                             "that must arrive: it failed mid-detour, 3.7 m out.")
    parser.add_argument("--flash-attempt-timeout", type=int, default=90,
                        help="Seconds allowed for a single upload attempt inside the flasher")
    parser.add_argument("--flash-timeout", type=int, default=600,
                        help="Seconds allowed for the whole flash, including every recovery stage")
    args = parser.parse_args()
    if args.explore is None:
        # Default to frontier exploration, unless the caller specifically requested
        # the fixed goal gate (--require-goal) or passed --no-explore.
        args.explore = not args.require_goal
    if args.distro == "auto":
        args.distro = _default_distro
    if args.goal_timeout is None:
        args.goal_timeout = goal_timeout_default(args.require_goal, args.goal_round_trips)


    # A bare module is a rule, not a file (gen_bare_config.py), so its config is
    # regenerated on every run. The cells had been testing bare_*_config.yaml
    # files written by a release build two days earlier: 0.152 m wheels, inverted
    # even-numbered motors, LED -1 and a different Nav2 template than the one
    # every other default carries -- while the repo said otherwise.
    # Nothing named at all: the default robot (bare_sim), regenerated like any bare module.
    if not args.robot and not args.controller:
        args.robot = DEFAULT_ROBOT
    bare_mcu = re.fullmatch(r"bare_([a-z0-9]+)", args.robot or "")
    if bare_mcu and bare_mcu.group(1) in gen_bare_config.KNOWN:
        bare_path = os.path.join(CONFIG_DIR, f"{args.robot}_config.yaml")
        with open(bare_path, "w") as fh:
            yaml.safe_dump(gen_bare_config.bare_config(bare_mcu.group(1)), fh, sort_keys=False)
        print(f"[0/6] [CONFIG] {os.path.basename(bare_path)} regenerated from the bare rule "
              f"(one default chassis, every sensor simd, LED on).")

    params_path = select_robot_config(args.robot, args.controller)
    with open(params_path, "r") as f:
        params = yaml.safe_load(f) or {}
    if args.world:
        params.setdefault("base_controller", {}).setdefault("simulation", {})["world"] = args.world
    if args.world_map:
        params.setdefault("base_controller", {}).setdefault("simulation", {})["world"] = "map"
        params.setdefault("base_controller", {}).setdefault("simulation", {})["world_map"] = args.world_map
    controller_cfg = params.get("base_controller") or {}
    if args.goal_tolerance is None:
        # Nav2 stops when ITS goal checker is satisfied. A Yahboom leg ended
        # 0.340 m from home inside a 0.35 m checker and was failed by a 0.30 m
        # gate; the next leg then started 0.35 m from its goal and the planner
        # returned "Resulting plan has 0 poses in it".
        checker = ((((params.get("nav2") or {}).get("controller_server") or {})
                    .get("ros__parameters") or {}).get("general_goal_checker") or {})
        args.goal_tolerance = round(float(checker.get("xy_goal_tolerance", 0.25)) + 0.05, 3)
    if args.home_yaw_tolerance is None:
        # The leg home is judged on heading as well: Nav2's own yaw_goal_tolerance
        # plus a margin (0.10 rad) for the coast after the goal checker fires and for
        # SLAM's map->odom corrections after arrival. With 0.05 the 0.07 rad checker
        # gave 6.9 deg, and three mecanum home legs that Nav2 had finished within it
        # read 8.2-8.9 deg at rest while the other home legs of the same runs read
        # under 1 deg (rc-20261022.2 gate).
        checker = ((((params.get("nav2") or {}).get("controller_server") or {})
                    .get("ros__parameters") or {}).get("general_goal_checker") or {})
        args.home_yaw_tolerance = round(float(checker.get("yaw_goal_tolerance", 0.25)) + 0.10, 3)
    if not controller_cfg:
        raise SystemExit(f"{os.path.basename(params_path)} has no base_controller: block. "
                         "Run scripts/migrate_config_schema.py to convert it.")
    # One DDS domain for the whole run: the robot's base_controller.domain_id, else
    # the ROS_DOMAIN_ID this was started with. The board is flashed for it
    # (mcu_env), the Sim MCU asks for it (host_firmware), and every child -- the
    # launches, rosbridge, the gates' readers -- inherits it from here.
    domain = cockpit_paths.robot_domain_id(params)
    if str(domain) != os.environ.get("ROS_DOMAIN_ID", "0"):
        print(f"[0/6] [DOMAIN] ROS_DOMAIN_ID {os.environ.get('ROS_DOMAIN_ID', 'unset')} -> {domain} "
              f"(base_controller.domain_id in {os.path.basename(params_path)})")
    os.environ["ROS_DOMAIN_ID"] = str(domain)
    clean_dds_shm(args.distro)
    # Before anything touches the board: a config from before the fake->sim rename
    # is refused later by mcu_env, deep inside the flash step, and the UI then
    # reports only "Flashing or verification failed". Say it here, plainly, with
    # the fix -- and the same for every value that has since changed meaning and
    # fails a run silently. The file is replaced, not repaired (see stale_faults).
    stale = stale_faults(params)
    if stale:
        raise SystemExit(f"{os.path.basename(params_path)} predates conventions this "
                         f"release depends on:\n  - " + "\n  - ".join(stale) +
                         f"\nReplace it with a fresh config: select a bare_<board> robot, "
                         f"or copy one from config/reference/ over it and re-apply your "
                         f"own pins and kinematics.")
    robot_name = params.get("robot", {}).get("name") or DEFAULT_ROBOT
    controller = args.controller or controller_cfg.get("name") or "pico2"
    # A reference design is a real robot and simulates nothing (user, 2026-10-06: "a ref
    # design mean real robot, so no sim devices"). Sim mode forces every sim flag on and
    # the Sim MCU simulates the whole board, so neither runs a design: simulation belongs
    # to the generated robots -- the board's bare robot, or bare_sim.
    real_robot = is_real_robot(params, robot_name)
    # No --mode: the robot decides, as in the Web UI. A real robot run with no flag was refused
    # [SIM REFUSED], and the message never named the flag.
    if args.mode is None:
        args.mode = "auto" if real_robot else "sim"
        print(f"  mode: {args.mode} (from the robot; --mode sets it)")
    if real_robot and (args.mode == "sim" or controller == SIM_MCU):
        origin = (params.get("robot") or {}).get("reference")
        raise SystemExit(
            f"\n❌ [SIM REFUSED] '{robot_name}' is "
            f"{'built from the reference design ' + repr(origin) if origin else 'a reference design'} "
            f"-- a real robot, which "
            f"simulates nothing -- and this run asked for "
            f"{'the Sim MCU' if controller == SIM_MCU else 'Sim mode'}.\n"
            f"   Run it in Real mode on its own board (--mode real, or no --mode), or simulate with a generated robot: "
            f"its board's bare robot (bare_<mcu>) or the Sim MCU robot (bare_sim). Nothing was started.")
    # The simulated MCU: base controller `sim`, or no board on the bus at all.
    # sim_base_node stands in for the board on this computer (same wheel model,
    # same topics), so a person with nothing plugged in gets a running robot
    # instead of a flash error. Nothing is built, probed or flashed.
    sim_mcu = controller == SIM_MCU
    # A Wi-Fi robot off the USB cable is still a robot with a board: look for it on the
    # network before calling it absent (and never swap it for the Sim MCU when this
    # host knows its board -- that would run another robot under its name).
    wireless = ({} if (sim_mcu or args.skip_flash)
                else wireless_board(controller_cfg, params_path, params))
    if wireless.get("ip"):
        print(f"📡 '{robot_name}' is on Wi-Fi, not USB: board uid={wireless['uid']} answered "
              f"from {wireless['ip']}.")
    elif wireless.get("uid"):
        raise SystemExit(
            f"\n❌ [NO BOARD] '{robot_name}' is a Wi-Fi robot (board uid={wireless['uid']}) and it "
            f"is not on USB, did not answer a ping and sent no syslog banner. Is it powered "
            f"and on the network its config names? Nothing was started.")
    if (not sim_mcu and not args.skip_flash and not args.require_board and not wireless
            and no_board_attached(controller_cfg)):
        # Only a GENERATED robot (a bare module, `bare_<silicon>`) falls back. A real robot --
        # a reference design, or one the user saved -- runs on its own board or not at all:
        # swapping it for the Sim MCU ran some other robot under its name (user, 2026-10-06).
        if real_robot:
            raise SystemExit(
                f"\n❌ [NO BOARD] '{robot_name}' is a real robot and its {controller} board is not "
                f"attached (nothing on the USB bus, nothing at "
                f"{controller_cfg.get('serial_port', '/dev/ttyACM0')}).\n"
                f"   Plug its board in, or run the Sim MCU robot (--robot bare_sim) to try the "
                f"stack without hardware. Nothing was started.")
        print(f"⚠️  No board on the USB bus (and nothing at "
              f"{controller_cfg.get('serial_port', '/dev/ttyACM0')}): running '{robot_name}' "
              f"on the simulated MCU instead of '{controller}'. Plug a board in to flash it; "
              f"--require-board makes this an error.")
        controller, sim_mcu = SIM_MCU, True
    # A Wi-Fi robot needs its Wi-Fi keys before its first flash (the order is: Secrets,
    # then the 1-Click). Refused here, before anything is probed or written -- and only
    # now, once the run knows whether it is the Sim MCU after all: a robot run on the
    # Sim MCU (bare_sim, or a bare module with no board) has its udp4 on this computer
    # and needs no keys. Asked before the fallback, the Sim MCU's 1-Click was refused.
    if not sim_mcu and not args.skip_flash:
        import mcu_env
        if mcu_env.wifi_keys_missing(params_path):
            raise SystemExit(f"\n❌ {mcu_env.WIFI_KEYS_MISSING}")
    # The Sim MCU is the firmware compiled for this computer when the host build
    # is here (bringup.launch.py makes the same decision): a micro-ROS client
    # of the agent, its scan through the LiDAR driver's udp_server. Otherwise
    # the rclpy sim_base_node, with no micro-ROS in the loop.
    sim_mcu_fw = sim_mcu and host_firmware.binary() is not None
    # Auto is Real for a robot built from a reference design (or a design itself), not
    # only the GenDrv: rover-unoq, from the unoq design, ran as SIM and was never asked
    # for its sensors. A robot real only by its pins is Real too once its WHEELS are real:
    # it drives, so the room check, the motion guard and the bring-up hold apply (they were
    # all skipped for it). A bench board with one real chip, its wheels and LiDAR
    # simulated, keeps auto as it was.
    designed = bool((params.get("robot") or {}).get("reference")) or robot_name in reference_design_names()
    wheels_real = False
    if args.mode == "auto" and real_robot and not designed:
        import bringup_checklist
        wheels_real = bringup_checklist.parts(params, params_path)["wheels_real"]
    is_real = not sim_mcu and ((args.mode == "real")
                               or (args.mode == "auto" and (controller == "gendrv" or designed or wheels_real)))
    # The real-robot safety steps -- the room check and its inching, the motion guard round
    # Nav2 and test_acc, the guard's verdicts -- on a simulated run too (--real-checks), so the
    # simulation gate runs them: before, they ran only on a real robot, and their faults (a
    # false guard trip at teardown, inching that stalled in a corner) reached one first.
    real_checks = is_real or bool(getattr(args, "real_checks", False))
    if real_checks and not is_real:
        print("  [real-checks] a simulated run with the real robot's safety steps: room check, "
              "motion guard, test_acc's room")
    if is_real:
        if args.world or args.world_map:
            print("  ⚠️ Real hardware mode active: simulated world and map options (--world / --world-map) "
                  "are disabled. Physical MCU and sensors observe the real space directly.")
            args.world = None
            args.world_map = None
        sim_cfg = controller_cfg.setdefault("simulation", {})
        sim_cfg["mode"] = "real"
        sim_cfg["world"] = "none"
        sim_cfg["walls"] = []
    # Who makes /scan -- a LiDAR, or with none a depth camera -- is the rule
    # bringup.launch.py uses too (depth_camera.scan_source). `has_lidar` below
    # means "has a scan source", whichever it is.
    try:
        scan_from = depth_camera.scan_source(controller_cfg)
    except ValueError as exc:
        print(f"❌ {exc}")
        return 1
    has_lidar = scan_from is not None
    # The scan's carrier, by the rules bringup applies (depth_camera): raw_scan over an
    # ESP32's UART is refused, and a simulated `serial` scan with no port reaches nothing --
    # a bare ESP32 has no LIDAR_RXD bridge. Then this run has no /scan to map from: it
    # proves the topics and the drive, and says why there is no SLAM or Nav2.
    # --host-laser: the robot computer raycasts the room (sim_laser_node), so the board's
    # scan carrier does not matter -- Sim mode only, and never on the Sim MCU, whose own
    # emulator is the scan. A saved-map world on a board takes the same path in bringup.
    host_laser = bool(args.host_laser) and not sim_mcu
    try:
        board_map_world = (not sim_mcu and not is_real and depth_camera.sim_world(params) == "map")
    except ValueError:
        board_map_world = False
    if host_laser and is_real:
        print("❌ [HOST LASER REFUSED] --host-laser raycasts a simulated room; a real robot's "
              "/scan is its LiDAR.")
        return 1
    if host_laser:
        print("   /scan: the robot computer's simulated laser (--host-laser), not the board's emulator")
    if scan_from == "lidar" and not sim_mcu and not host_laser and not board_map_world:
        why = depth_camera.raw_scan_over_uart(controller_cfg)
        if why:
            print(f"❌ [RAW_SCAN OVER UART REFUSED] {why}")
            return 1
        lidar_port = str((controller_cfg.get("lidar") or {}).get("serial_port") or "/dev/ttyUSB1")
        why = depth_camera.sim_scan_unreachable(controller_cfg, lidar_port)
        if why:
            print(f"⚠️ No /scan: {why}. Topics and drive only -- no SLAM, no Nav2.")
            has_lidar = False
            args.topics_only = True
    # A robot with no IMU (`imu: NONE`) publishes no /imu/data; the gate must not
    # wait for it (mcu_env.robot_has_imu, the same answer bringup's EKF uses).
    import mcu_env  # noqa: E402
    has_imu = mcu_env.robot_has_imu(
        params, {"auto": "config", "sim": "sim", "real": "real"}.get(args.mode, "config"), params_path)
    # imu: AUTO on a real base: whether there is an IMU is the bus's answer, not the
    # config's (i2c_probe.cpp: nothing found is `none`). The topic gate asks the graph.
    imu_auto = has_imu and not sim_mcu and args.mode != "sim" and str(
        (controller_cfg.get("sensors") or {}).get("imu", "AUTO")).strip().upper() in ("AUTO", "")
    # Simulation mode simulates the camera too, like every other sensor: there
    # is no real one to read, and a robot with a camera and no LiDAR would
    # otherwise have no scan at all. `auto` lets the config's use_sim_depth stand.
    sim_depth = depth_camera.camera_fitted(controller_cfg) and (args.mode == "sim" or sim_mcu)
    # The 8x8 ToF likewise: in simulation mode it is rendered in the simulated room
    # (tof_matrix_node.py, connection sim), so Nav2's tof source has data and the
    # firmware's I2C driver stays off (mcu_env: tof_addr 0 under --mode sim).
    import tof_matrix
    try:
        sim_tof = tof_matrix.tof_fitted(controller_cfg) and (args.mode == "sim" or sim_mcu)
    except ValueError as e:
        print(f"[ERROR] {e}")
        sys.exit(1)

    # On a real base the sensors are soldered to the board and named in the
    # config, so their topics are evidence, not options. The firmware probes the
    # I2C bus at boot and adopts the drivers for what answered (i2cProbeSelect),
    # which is exactly why a silent topic has to fail: without this the run went
    # green with a dead magnetometer, because every auxiliary topic was optional
    # everywhere. In SIM mode the list stays empty -- there is no chip to be
    # silent about.
    required_aux = sensor_topics(controller_cfg) if is_real else []

    # A real robot moves only once its bench bring-up is on record (bringup_checklist.py:
    # sensors, battery, motors, rpm, lidar -- the steps the robot really has). A wheel that
    # turns backwards, an encoder that counts down or a counts_per_rev off by 4x sends the
    # first SLAM rotation or Nav2 goal anywhere (user, 2026-10-14: "one click can be used
    # on real robot only after sensors and motors are working correctly"). Simulated wheels
    # are not a real robot, and --topics-only commands nothing.
    if is_real and not sim_mcu and not args.topics_only and not args.skip_bringup_check:
        import bringup_checklist
        if bringup_checklist.parts(params, params_path)["wheels_real"]:
            ok, missing = bringup_checklist.gate(robot_name, params, params_path)
            if not ok:
                print(f"\n❌ [BRINGUP REQUIRED] '{robot_name}' has real wheels, and its bench bring-up "
                      f"is not complete:")
                for m in missing:
                    print(f"     - {m}")
                print("   Finish it on Hardware Tests > Real-robot bring-up, or with "
                      "scripts/robot_bringup.py (status lists the steps). --skip-bringup-check "
                      "runs anyway, at your own risk.")
                return 1
            print("   Bring-up: every bench step is on record (bringup_checklist)")
    print("==================================================================")
    print(f"🚀 Linorobot2 Cockpit 1-Click Pipeline [robot: {robot_name}, controller: {controller}, "
          f"distro: {args.distro}, mode: {'REAL' if is_real else 'SIM'}]")
    print(f"   Config: {params_path}")
    if required_aux:
        fitted = controller_cfg.get("sensors", {})
        roster = ", ".join(f"{k}={fitted[k]}" for k in ("imu", "mag", "current", "env")
                           if fitted.get(k))
        print(f"   Sensors (must publish): {roster}")
        print(f"   Required topics: {', '.join(required_aux)}")
        if fitted.get("imu") and str(fitted["imu"]).lower() not in NOT_FITTED \
                and controller_cfg.get("sensors", {}).get("use_sim_wheel", False):
            print("   ⚠️ A real IMU with simulated wheels: this EKF fuses vyaw from BOTH "
                  "odom/unfiltered and imu/data, and a board on a bench reports "
                  "gyro=(0, 0, 0) while the simulated wheels report a turn. The filtered "
                  "heading is then pulled toward zero on every IMU sample and lags the "
                  "simulated one, so a Nav2 goal from this combination measures the "
                  "bench, not the robot. Measured: the same board and config reach "
                  "8/8 legs in simulation mode and stall ~1.6 m short in auto, on both distros.")
    if args.topics_only:
        print("   Sequence: Config -> Firmware -> Probe -> Flash -> Bringup -> Topics -> Drive")
    else:
        print("   Sequence: Config -> Firmware -> Probe -> Flash -> Bringup -> Topics -> SLAM -> Nav2 -> Map")
    print("==================================================================")
    stop_previous_stack()
    os.makedirs(os.path.dirname(args.map_output), exist_ok=True)

    # Step 1: the firmware header (the compile-time fallback for the env block).
    # `stamped_cmd_vel: auto` is unified stamped on every distro, so build
    # and run agree on one /cmd_vel type (TwistStamped) without any
    # per-distro resolution.
    if sim_mcu:
        print("\n[1/6] [CONFIG] Simulated MCU: no firmware, so no header to generate.")
    res = subprocess.CompletedProcess([], 0, "", "") if sim_mcu else subprocess.run([sys.executable, os.path.join(REPO_ROOT, "scripts", "gen_firmware_header.py"),
                          "--params", params_path, "--controller", controller, "--distro", args.distro],
                         capture_output=True, text=True)
    if res.returncode != 0:
        print(f"❌ Failed to generate firmware header: {res.stderr}")
        return 1
    if not sim_mcu:
        print(f"  ✅ Firmware header generated for '{controller}'.")

    # The PlatformIO env comes from the base_controller block ONLY while that
    # block still describes the controller being run. `pio_env:`/`mcu:` are
    # properties of a named controller, not of the file, so an explicit
    # --controller that differs must not inherit them.
    #
    # It used to inherit them unconditionally, and the result contradicted
    # itself in the log: running `--controller pico` against pico2_mecanum
    # (whose block says `mcu: pico2`) produced
    #
    #   [2/6] [FIRMWARE] Image source for pico2: prebuilt release image .../pico2
    #   ❌ [MCU MISMATCH] 'pico' builds for RP2350, but the board is RP2040
    #
    # -- 'pico' builds for RP2040, of course. The env had quietly stayed pico2,
    # so an RP2350 image was queued for an RP2040 board and only the bus check
    # stopped it. Unreachable from the UI until it began sending the controller
    # the user actually sees; latent, not harmless.
    cfg_controller_name = (controller_cfg.get("name") or "").strip()
    if controller == cfg_controller_name:
        pio_env = controller_cfg.get("pio_env") or controller_cfg.get("mcu") or controller
    else:
        pio_env = controller
    # A BOARD name (gendrv, yb_eet01) is not a PlatformIO env; its silicon is.
    pio_env = mcu_identity.pio_env_for(pio_env, pio_env)
    # The distro variant matters only to what this run builds or flashes. --skip-flash
    # touches neither (it skips the env block too), and a board built outside
    # PlatformIO -- the UNO Q's Zephyr firmware -- has no `<env>_<distro>` to find:
    # its distro is chosen where it is built (build.sh MICROROS_DISTRO).
    if sim_mcu:
        pio_env = SIM_MCU
    elif not args.skip_flash:
        pio_env = resolve_pio_env(pio_env, args.distro)
    no_flash = args.skip_flash or sim_mcu
    # The config may name the board by its udev by-id path, which is the only
    # name that follows it across reboots and plug order -- two Picos on one
    # bench swapped ttyACM numbers overnight and the flash went at the other
    # board. Resolve it once, here, so every step below gets the real node.
    configured_port = controller_cfg.get("serial_port", "/dev/ttyACM0")
    serial_port = mcu_identity.resolve_port(configured_port)
    if serial_port != configured_port:
        print(f"  → {configured_port} -> {serial_port}")
    baudrate = controller_cfg.get("baudrate", 921600)
    # The UPLOAD rate is not the runtime rate, and conflating them means raising
    # one puts the other at risk. `baudrate` is what the firmware talks
    # micro-ROS at and what the agent is given as -b; esptool only has to move
    # the image once, and a flash that fails costs a whole leg. 921600 is the
    # rate every ESP32 leg in the matrix has flashed at to date, so the ceiling
    # keeps that proven path while the GenDrv's runtime rate goes to 1.5 M.
    flash_baud = min(int(baudrate), FLASH_BAUD_CEILING)

    # Step 2: what the board needs, before anything is written to it. Three
    # answers, three costs: up to date -> nothing; config changed -> the 4 KB
    # env block; different build -> the image (auto-update) or a warning.
    source, prebuilt_dir = "build", None
    board = None
    unoq = is_unoq_env(pio_env)
    if not no_flash:
        source, prebuilt_dir = firmware_source(args.firmware, pio_env, args.distro)
        print(f"\n[2/6] [FIRMWARE] Image source for {pio_env}: "
              + ("local build (PlatformIO)" if source == "build" else f"prebuilt release image {prebuilt_dir}"))
        if not os.path.exists(serial_port) and not wireless and not sys.platform.startswith("linux"):
            print(f"  ❌ {serial_port} is not on this machine, and this is not Linux; the robot "
                  f"computer must be a Linux machine with the board plugged in.")
            return 1
        # Does the board plugged in agree with the config we are about to flash?
        # The controller comes from the robot config (AGENTS.md ss3), and nothing
        # downstream ever looked at what is actually on the bus -- so a run with
        # the pico2 robot selected happily tried to write `--family rp2350-arm-s`
        # onto a bare RP2040, having printed "Auto-Detected MCU: Raspberry Pi
        # Pico (RP2040)" in the UI moments earlier. Only decisive evidence stops
        # a run: an RP2 names its own silicon in its vid/pid, but a classic
        # ESP32 answers through a CP2102/CH340/FTDI that says nothing about the
        # chip behind it, so that case must never block. See scripts/mcu_identity.py.
        if not unoq and not wireless and not args.skip_mcu_check:
            expected = mcu_identity.env_family(pio_env)
            family, chip, decisive = mcu_identity.identify_target(serial_port)
            if mcu_identity.mismatch(expected, family, decisive):
                exp_label = mcu_identity.FAMILY_LABEL.get(expected, expected)
                got_label = mcu_identity.FAMILY_LABEL.get(family, family)
                print(f"\n{'=' * 80}")
                print(f"❌ [MCU MISMATCH] '{controller}' builds for {exp_label}, "
                      f"but the board on the bus is {got_label}.")
                print(f"{'=' * 80}")
                print(f"   Detected: {chip}")
                print(f"   Requested: robot config '{os.path.basename(params_path)}' "
                      f"-> base_controller '{controller}' (PlatformIO env '{pio_env}')")
                print("")
                print("   Nothing has been written to the board. Flashing an image built for")
                print(f"   {exp_label} onto {got_label} silicon is never what you meant.")
                print("")
                print("   Fix it either way round:")
                print(f"     * pick the robot whose base_controller matches the board, or")
                print(f"     * set base_controller.name in the config to the {got_label} env,")
                print("       or plug in the board this robot is written for.")
                print("   --skip-mcu-check runs anyway, if you know better than the bus.")
                print(f"{'=' * 80}")
                return 1
            if family and decisive:
                print(f"  ✅ Board on the bus ({chip}) matches '{controller}'.")

        if unoq:
            print("\n[2/6] [PROBE] Asking the UNO Q's STM32 over SWD what its flash holds...")
            board = probe_unoq(prebuilt_dir)
        elif wireless:
            print(f"\n[2/6] [PROBE] Asking '{robot_name}' over Wi-Fi ({wireless['ip']}) what it is running...")
            board = probe_wireless(wireless, pio_env, prebuilt_dir)
        else:
            print(f"\n[2/6] [PROBE] Asking {serial_port} what it is already running...")
            board = probe_board(pio_env, serial_port, flash_baud, params_path, app="base",
                                prebuilt_dir=prebuilt_dir)
        for line in (board.get("_human") or "").splitlines():
            print(f"    {line}")

    # "absent" belongs here with "no_firmware". Both mean the probe cannot
    # account for what is on the board, and the difference between them is only
    # WHY -- no application answered, or nothing was on the bus to answer. In
    # neither case may the run proceed as though the board were already correct:
    # that is how a stale env block survives a release test and the emulator
    # starts the run parked against a wall.
    #
    # If the board really is unplugged the flash fails and the pipeline halts
    # with that as the reason, which is the honest outcome. Silently testing an
    # unknown board is not.
    blank_board = bool(board and board.get("verdict") in ("no_firmware", "absent"))
    stale_board = bool(board and board.get("verdict") in ("stale", "unknown") and not board.get("probe_failed"))
    auto_updating = bool(args.auto_update and stale_board)
    want_firmware = (args.flash or blank_board or auto_updating) and not no_flash
    # Every run writes the env. It used to go only when the probe called it stale,
    # which compares against what THIS host recorded -- so a board carrying an env
    # from an older config, another host, or a --skip-flash run kept it, and the
    # run silently tested a description nobody had chosen. That is exactly how a
    # GenDrv leg "passed" with sim_ld19 off: it inherited an older env with the
    # emulator on. The block is 4 KB and the application image is untouched, so
    # the write is cheaper than the doubt.
    want_env = bool(board) and not no_flash

    if blank_board and not args.flash:
        print("  → No application is running on the board (BOOTSEL / nothing installed), "
              "so this run will install one.")
    if auto_updating:
        what = ("did not identify itself" if board.get("verdict") == "unknown"
                else f"is running {board['installed'].get('git')}"
                     + (f" ({board['installed'].get('distro')})" if board["installed"].get("distro") else ""))
        print(f"  → Auto-update is on and the board {what}; this run will install "
              f"{board['local'].get('git')} ({board['local'].get('distro')}). "
              f"Pass --no-auto-update to run against the board as it is.")
    if args.auto_update and board and board.get("probe_failed"):
        print("  ⚠️  Auto-update is on but the probe did not run, so the board's firmware is "
              "left alone — a failed check is not evidence that the image is stale. "
              "Pass --flash to update it anyway.")
    if board and board.get("firmware_differs") and not want_firmware and not board.get("probe_failed"):
        print(f"  ⚠️  The board is not running this build "
              f"({board['installed'].get('git') or 'unidentified'} vs {board['local'].get('git')}). "
              f"Nothing will be written to the application because auto-update is off. "
              f"Pass --flash to update it.")

    if want_firmware and source == "build" and not args.skip_build:
        print(f"\n[2/6] [BUILD] Compiling firmware for '{controller}' (pio_env: {pio_env})...")
        build_res = run_streamed(["bash", "-c", f"{get_ros_env(args.distro)} && pio run -d "
                                  f"{os.path.join(REPO_ROOT, 'firmware')} -e {pio_env}"],
                                 timeout=args.build_timeout, log_tag="build", prefix="    | ")
        if build_res.returncode != 0:
            if build_res.returncode == 124:
                print(f"❌ Firmware build timed out after {args.build_timeout}s "
                      f"(a first build downloads the toolchain; raise --build-timeout).")
            print(f"❌ Failed to build firmware for '{controller}' ({pio_env}). See logs/build.log.")
            return 1
        print(f"  ✅ Firmware built for {controller} ({pio_env}).")
    elif want_firmware and source == "build":
        print("\n[2/6] [BUILD] Skipped per --skip-build; flashing what is already built.")
    elif want_firmware:
        print(f"\n[2/6] [BUILD] Not needed: flashing the prebuilt release image.")
    elif sim_mcu:
        print("\n[2/6] [BUILD] Simulated MCU: nothing to build.")
    else:
        print("\n[2/6] [BUILD] Not building: the board's firmware is not being updated.")

    bg_processes = []
    # The three that make a running robot. Tracked apart from the short-lived
    # drive step, which is always stopped where it is started.
    stack_processes = []
    failures = []   # steps that must not abort the run but must not read as success either
    try:
        if want_firmware:
            why = ("nothing answered on the bus when the board was probed"
                   if board.get("verdict") == "absent"
                   else "no application was running on the board" if blank_board
                   else "auto-update: the board is not running this build" if auto_updating
                   else "requested with --flash")
            print(f"\n[3/6] [FLASH] Updating the firmware on '{controller}' ({serial_port}) — {why}.")
            release_serial_port(serial_port)
            ok = (flash_unoq(prebuilt_dir, params_path, args.mode, firmware=True, distro=args.distro) if unoq
                  else flash_firmware(pio_env, serial_port, flash_baud, params_path, controller,
                                      source, prebuilt_dir, args))
            if not ok:
                print("\n==================================================================")
                print(f"❌ [FLASH FAILED] Microcontroller firmware flash failed for '{controller}'!")
                print("⛔ HALTING PIPELINE: not proceeding to bringup. See logs/flash.log.")
                print("==================================================================")
                return 1
            print(f"  ✅ Firmware flashed and verified for {controller}.")
        elif want_env:
            why = ("the config or the selected application changed" if board.get("verdict") == "env_stale"
                   else "this machine has no record of the env block on the board"
                   if board.get("needs_env_write")
                   else "every run writes it, so the board cannot be running an env nobody chose")
            print(f"\n[3/6] [ENV] Writing the env block only — {why}. The firmware is not touched.")
            release_serial_port(serial_port)
            ok = (flash_unoq(prebuilt_dir, params_path, args.mode, firmware=False, distro=args.distro) if unoq
                  else write_env_only(pio_env, serial_port, flash_baud, params_path, controller,
                                      timeout=args.flash_timeout, sensors=sensors_for_mode(args.mode)))
            if not ok:
                print("  ⚠️  The env block could not be written; the board keeps the one it has.")
                failures.append("env block write")
            else:
                print("  ✅ env block written.")
        elif sim_mcu:
            print("\n[3/6] [FLASH] Simulated MCU: no board to flash; "
                  + ("the firmware runs on this computer and boots from an env block "
                     "written from this config at bringup." if sim_mcu_fw
                     else "sim_base_node is the base (no host firmware build here)."))
        elif not args.skip_flash:
            print("\n[3/6] [FLASH] The application is current; the env block was rewritten anyway.")
        else:
            print("\n[3/6] [FLASH] Skipping firmware flash per --skip-flash.")
            print("  ⚠️  --skip-flash also skips the env block, so this run tests whatever")
            print("      description the board is already carrying -- possibly written by an")
            print("      older config, another host, or another run. A GenDrv leg passed this")
            print("      way with sim_ld19 off, inheriting an env that had the emulator on.")
            print("      A release leg must not use it.")

        # Step 4: bringup and the topic gate
        print(f"\n[4/6] [BRINGUP] Launching the bringup stack (controller={controller}, distro={args.distro})...")
        bringup_cmd = (f"ros2 launch linorobot2_cockpit bringup.launch.py controller:={controller} "
                       f"distro:={args.distro} robot:={robot_name} config_file:={params_path}"
                       + (" sim_depth:=true" if sim_depth else "")
                       + (" sim_tof:=true" if sim_tof else "")
                       + f" mode:={"real" if is_real else "sim"}"
                       + (f" world:={args.world}" if (args.world and not is_real) else "")
                       + (f" world_map:={args.world_map}" if (args.world_map and not is_real) else "")
                       + (" host_laser:=true" if host_laser else ""))
        bg_processes.append(launch_bg(bringup_cmd, log_tag="bringup", distro=args.distro))
        stack_processes.append(("bringup", bg_processes[-1]))
        # A serial board is already enumerated when the agent starts, so 30 s is
        # generous. A udp4 board has not even joined the network yet: it boots,
        # associates, takes a DHCP lease and only then finds the agent, and the
        # LiDAR UDP client connects later still. Measured on a NodeMCU over
        # Wi-Fi, from the ldlidar server binding 8889 to "ldlidar communication
        # is normal": 31.8 s -- so the audit ran, found /scan with no messages
        # and aborted the run, while /odom and /imu/data were already at 48 Hz
        # and the scan arrived seconds after everything was torn down. Nothing
        # was wrong with the robot; the gate was tuned for a cable.
        transport = str(controller_cfg.get("transport", "serial") or "serial").lower()
        if sim_mcu_fw:
            transport = "udp4"          # bringup.launch.py: the host firmware's only transport
        handshake_wait = 30 if (sim_mcu or transport.startswith("serial")) else 120
        print(f"  Waiting for " + ("sim_base_node" if (sim_mcu and not sim_mcu_fw)
                                   else "the micro-ROS agent handshake")
              + f" and /odom/unfiltered (transport={'none' if (sim_mcu and not sim_mcu_fw) else transport}, "
              f"up to {handshake_wait} s)...")
        if not wait_for_topic("/odom/unfiltered", timeout_sec=handshake_wait,
                              require_publisher=True, distro=args.distro):
            print(f"  ⚠️ /odom/unfiltered publisher not detected within {handshake_wait} s, auditing topics...")
        else:
            print("  ✅ " + ("sim_base_node is up" if (sim_mcu and not sim_mcu_fw) else "micro-ROS connected")
                  + " (/odom/unfiltered has a publisher).")
        time.sleep(2.0)

        # The scan is the LAST thing to arrive, and on udp4 it is not close.
        # /odom and /imu/data come from the micro-ROS session, which is up as
        # soon as the board finds the agent; the LiDAR is a second UDP client
        # that has to connect to the ldlidar server afterwards. Measured on a
        # NodeMCU over Wi-Fi: 31.8 s from the server binding port 8889 to
        # "ldlidar communication is normal".
        #
        # Lengthening the handshake gate did NOT fix this -- /odom came up in
        # seconds, the handshake passed, and the audit still ran into a /scan
        # that had no publisher yet, reporting "NO DATA (0 msgs received in
        # 10.0s)" and aborting a run whose robot was entirely healthy. The scan
        # needs its own wait, because it is not what the handshake measures.
        if has_lidar:
            # WHO publishes /scan decides the wait, not which transport micro-ROS
            # happens to use. This keyed on `transport` and cost the GenDrv's serial
            # leg on both distros: micro-ROS on a cable, but the scan produced by the
            # BOARD's sim_ld19 out GPIO 4 into a second USB bridge, where the real
            # ldlidar driver gives the port ~3 s, dies, and respawns every 2 s while
            # the board is still rebooting from the flash this run just did. 15 s is
            # not enough for that, and the 90 s the udp path gets is not a property of
            # Wi-Fi -- it is a property of the board being the source.
            #
            # The host's virtual room is the only fast case: sim_laser_node publishes
            # as soon as it starts. Mirror bringup.launch.py's own choice of when it
            # stands in, so the two cannot drift apart.
            lidar_cfg = controller_cfg.get("lidar", {}) or {}
            lidar_mode = str(lidar_cfg.get("comm_mode", "serial") or "serial").lower()
            lidar_port_cfg = lidar_cfg.get("serial_port", "/dev/ttyUSB1")
            # Same order as bringup.launch.py: udp/udp_server is the real driver in
            # server mode, whoever produces the frames, and is decided FIRST; only
            # then can the host room stand in for an absent serial port.
            host_room = (sim_mcu and not sim_mcu_fw) or (not sim_mcu_fw and lidar_mode not in ("udp", "udp_server")
                         and controller_cfg.get("sensors", {}).get("use_sim_ld19", False)
                         and (lidar_mode != "serial" or not os.path.exists(lidar_port_cfg)))
            scan_wait = 15 if host_room else 90
            if scan_from == "depth":
                # The simulated camera publishes as soon as it starts; a real
                # one has a driver to load and a USB device to open first.
                scan_wait = 30 if (sim_depth or depth_camera.use_sim_depth(controller_cfg)) else 90
            print(f"  Waiting for the first /scan (up to {scan_wait} s)...")
            if wait_for_topic("/scan", timeout_sec=scan_wait, distro=args.distro,
                              require_message="header.frame_id"):
                print("  ✅ /scan is publishing.")
            else:
                print(f"  ⚠️ no /scan within {scan_wait} s — the audit below will say what is missing.")

        print("  [CHECK TOPICS] Verifying ROS 2 topic payloads and publish rates...")
        verify_flag = "" if has_lidar else " --no-scan"
        if has_lidar:
            # The LiDAR model's own rate, held to the share the motion guard holds a run to:
            # a flat 5 Hz let an LD driver dropping one scan in four pass every gate.
            import lidar_check
            want_hz = lidar_check.expected_hz(params)
            if want_hz:
                verify_flag += f" --scan-min-hz {lidar_check.RATE_FLOOR_SHARE * want_hz:.1f}"
        if not has_imu:
            verify_flag += " --no-imu"
        elif imu_auto:
            # AUTO: the board's probe decides. It creates /imu/data only for an IMU
            # it found, so no publisher at all is a robot without one -- not a fault.
            verify_flag += " --imu-auto"
        if required_aux:
            verify_flag += " --require " + ",".join(required_aux)
        verify_res = run_ros(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'verify_topics.py')}{verify_flag}",
                             timeout=25, distro=args.distro)
        if verify_res.stdout:
            print(verify_res.stdout)
        if verify_res.returncode != 0:
            if verify_res.stderr:
                print(f"  STDERR:\n{verify_res.stderr}")
            print("❌ Topic verification failed! Aborting before SLAM/Nav2. See logs/bringup.log.")
            return 1
        print("  ✅ Topic verification passed.")
        # The pack from here to the end: the rest voltage before anything moves, the sag after.
        if not args.topics_only or args.drive_test:
            battery_start(args.distro, cockpit_paths.robot_namespace(params), bg_processes)

        # Step 4.7: SLAM and Nav2 must start from a known pose.
        #
        # The flash zeroes the simulated pose, so on an ordinary run there is
        # nothing to do -- which is why the drive manoeuvres now run AFTER the goal
        # instead of before it. They used to run here and leave a 0.46-0.48 m
        # residual inside the same micro-ROS session; SLAM then anchored its map
        # wherever the robot stood, and a goal at fixed coordinates was either
        # already under the robot or beyond the wall from a bad start.
        #
        # If something did move the robot (a kept-running stack, --skip-flash, a
        # hand-driven console), the firmware only zeroes a simulated pose on a NEW
        # session, so the whole bringup is restarted to get one. That is a last
        # resort, not the normal path: a udp4 board loses its agent with it, and
        # one GenDrv Wi-Fi leg never got its session back inside 120 s. Real
        # robots keep their odometry and are never touched.
        if not is_real and args.pose_reset:
            start_xy = _odom_xy(args.distro)
            fmt = lambda q: "(%.3f, %.3f)" % q if q else "unknown"
            if start_xy is None:
                print("\n[4.7/6] [POSE] No /odom/unfiltered sample; the start pose is unverified.")
            elif math.hypot(*start_xy) <= POSE_START_TOL:
                print(f"\n[4.7/6] [POSE] Starting from {fmt(start_xy)}: a new run starts the "
                      f"simulated pose at the origin and nothing has moved it.")
            else:
                print(f"\n[4.7/6] [POSE] The robot is at {fmt(start_xy)}, not the origin — "
                      f"restarting the bringup for a new session that zeroes it...")
                bringup_proc = next((proc for tag, proc in stack_processes if tag == "bringup"), None)
                if bringup_proc is None:
                    print("  ⚠️ no bringup process to restart; SLAM will anchor its map here.")
                    failures.append("pose: not at the origin and no bringup to restart")
                else:
                    stop_bg(bringup_proc)
                    stack_processes[:] = [(t, q) for t, q in stack_processes if q is not bringup_proc]
                    bg_processes[:] = [q for q in bg_processes if q is not bringup_proc]
                    t_gone = time.time()
                    while time.time() - t_gone < 20 and wait_for_topic("/odom/unfiltered", timeout_sec=1,
                                                                        require_publisher=True,
                                                                        distro=args.distro):
                        time.sleep(1.0)
                    # ...and past the firmware's new-run threshold, with a second
                    # to spare for the ping that notices the agent is back.
                    time.sleep(max(0.0, SIM_POSE_RESET_AFTER_S + 1.0 - (time.time() - t_gone)))
                    bg_processes.append(launch_bg(bringup_cmd, log_tag="bringup2", distro=args.distro))
                    stack_processes.append(("bringup", bg_processes[-1]))
                    if not wait_for_topic("/odom/unfiltered", timeout_sec=handshake_wait,
                                          require_publisher=True, distro=args.distro):
                        print(f"  ❌ the bringup did not come back within {handshake_wait} s. On udp4 the "
                              f"board notices the old session is gone after 5 s of failed pings, then dials again.")
                        failures.append("pose reset: bringup did not come back")
                    else:
                        after = _odom_xy(args.distro)
                        if after and math.hypot(*after) < POSE_START_TOL:
                            print(f"  ✅ pose {fmt(start_xy)} -> {fmt(after)}: back at the origin.")
                        else:
                            print(f"  ⚠️ pose {fmt(start_xy)} -> {fmt(after)}: still not at the origin. "
                                  f"Is this really a simulated base?")
                            failures.append("pose reset: robot not at the origin")
                        if has_lidar:
                            wait_for_topic("/scan", timeout_sec=scan_wait, require_publisher=True,
                                           distro=args.distro, require_message="header.frame_id")

        # Step 4.8: the room round a real robot, before anything drives it. Nav2's
        # costmaps start empty, SLAM's first spin and test_acc's full-power runs go
        # wherever the robot points, and nothing in the stack has looked yet. The
        # whole circle is read (scan_raw under a lidar.mask) and, when something is
        # nearer than --clearance, the robot is inched in 5 cm steps to where nothing
        # is -- slowly, each step closed on /odom and stopped by the LiDAR. A run that
        # commands no motion (--topics-only) only reports.
        if args.clearance is None:
            args.clearance = clearance_real(params) if real_checks else 0.0
        if scan_from == "lidar" and has_lidar and args.clearance > 0:
            battery_phase("clearance")
            print(f"\n[4.8/6] [CLEARANCE] Nothing within {args.clearance:.2f} m of the robot before it moves"
                  + (" (inching to clear space if needed)" if (args.inch and not args.topics_only) else "") + "...")
            if not clearance_step(args, params, controller_cfg, args.clearance):
                failures.append(f"clearance: the room is short of {args.clearance:.2f} m")
                print(f"❌ The room is short of {args.clearance:.2f} m. Nothing else moves the robot: "
                      f"carry it to a spot with {args.clearance:.2f} m clear all round and start again.")
                return 1

        # Step 5: SLAM. A robot with no scan source has nothing to map, and
        # --topics-only has nothing to map it for.
        slam_ran = False
        if args.topics_only:
            print("\n[5/6] [SLAM] Skipped per --topics-only: this run verifies the topics.")
        elif has_lidar and args.map:
            # A saved map and SLAM together would be two publishers of map->odom.
            print(f"\n[5/6] [MAP] Localising on the saved map {args.map} with AMCL (no SLAM).")
            if not os.path.isfile(args.map):
                failures.append(f"map: {args.map} does not exist")
                print(f"  ❌ {args.map} does not exist.")
        elif has_lidar:
            battery_phase("SLAM and Nav2 start-up (at rest)")
            print(f"\n[5/6] [SLAM] Launching SLAM Toolbox (distro={args.distro})...")
            slam_ran = True
            failures += start_slam(f"ros2 launch linorobot2_cockpit slam.launch.py config_file:={params_path}",
                                   args.distro, bg_processes, stack_processes)
        else:
            print(f"\n[5/6] [SLAM] Skipped — {controller} has no scan source (teleop-only robot).")

        stamped_cmd = wants_stamped_cmd_vel(args.distro, controller_cfg, params)
        if stamped_cmd:
            drive_cmd = ("ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "
                         "'{header: {frame_id: \"base_link\"}, twist: {angular: {z: 0.4}}}'")
        else:
            drive_cmd = "ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist '{angular: {z: 0.4}}'"

        # Step 6: Nav2, or a plain exploration spin
        if args.topics_only:
            print("\n[6/6] [NAV2] Skipped per --topics-only.")
        elif not args.no_nav2 and has_lidar:
            if not args.map and not map_surrounds_origin(args.distro, say=True):
                # A sensor that does not see all round -- a depth camera's 87
                # degrees, a LiDAR with a mask -- maps only what it faces, so
                # SLAM's first map, and the global costmap sized to it, may not
                # contain the robot: "Robot is out of bounds of the costmap",
                # and every plan fails from where it stands (measured
                # 2026-09-26, camera only). A turn on the spot did not grow the
                # map; driving did. So measure, and when the map does not
                # surround the robot, explore the space first -- as a person
                # would -- and start Nav2 once the map shows it.
                print("\n[5.5/6] [SLAM] The map does not surround the robot yet (limited field of "
                      "view): exploring -- out 0.8 m, a turn, back, a turn...")
                import gen_firmware_header
                nudge = run_ros(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'explore_nudge.py')}"
                                + (" --stamped" if stamped_cmd else "")
                                + (f" --guard {clearance_real(params)} --radius "
                                   f"{gen_firmware_header.nav2_robot_radius(params):.3f}" if is_real else ""),
                                timeout=200, distro=args.distro)
                print((nudge.stdout or "").rstrip())
                t_map = time.time()
                while not map_surrounds_origin(args.distro, say=True) and time.time() - t_map < 60:
                    time.sleep(3.0)
                if map_surrounds_origin(args.distro):
                    print(f"  ✅ the map surrounds the robot ({time.time() - t_map:.0f} s after exploring).")
                else:
                    print("  ⚠️ after exploring, the map still does not surround the robot; "
                          "Nav2 may not plan from where it stands.")
            # --test-acc: the initial map on conservative limits, then the drivetrain
            # measured on it and Nav2 restarted on what was measured (test_acc_phase).
            import mcu_env
            # A serial robot too (2026-10-15, user: "serial is more popular than wifi"): its
            # tool is entered on the micro-ROS tty while the agent there is paused (test_acc_run.py
            # --serial), where a Wi-Fi robot's is its TCP terminal.
            do_test_acc = args.test_acc and not args.map and (sim_mcu or is_real)
            if args.test_acc and not do_test_acc:
                print("  ⚠️ --test-acc needs the Sim MCU or a real robot, mapping with SLAM "
                      "(not --map); skipped.")
            nav2_cfg = params_path
            if do_test_acc:
                import drivetrain_report
                cons = json.loads(json.dumps(params))
                cons.setdefault("robot", {}).setdefault("name", robot_name)
                cut = drivetrain_report.conservative_params(cons)
                nav2_cfg = os.path.join(tempfile.gettempdir(), f"{robot_name}_conservative_{os.getpid()}.yaml")
                with open(nav2_cfg, "w", encoding="utf-8") as fh:
                    yaml.safe_dump(cons, fh, sort_keys=False)
                print(f"  Conservative limits for the initial map ({drivetrain_report.CONSERVATIVE_FRAC:.0%} "
                      f"of the config's, {len(cut)} values) until test_acc has measured the drivetrain.")

            def nav2_cmd(cfg):
                return (f"ros2 launch linorobot2_cockpit nav2.launch.py autostart:=true "
                        f"distro:={args.distro} config_file:={cfg}"
                        + (f" map:={os.path.abspath(args.map)}" if args.map else ""))

            # A real robot moves only while its LiDAR and battery hold up, and only inside the
            # room it saw at the start (motion_guard.py): a tracked robot at 8 % charge explored
            # on 6.9 Hz scans toward a frontier beyond a wall, reached the wall, and lost its
            # LiDAR there. The guard starts as soon as Nav2 is up, before test_acc too.
            mg = {"proc": None, "trip": "", "ok": True}

            def guard_start():
                mg["proc"], mg["trip"], why_not = start_motion_guard(
                    params_path, cockpit_paths.robot_namespace(params),
                    not args.explore_beyond_room, args.distro)
                bg_processes.append(mg["proc"])
                if why_not:
                    mg["ok"] = False
                    print(f"  ❌ NOTHING MOVES: {why_not}")
                    print("     A LiDAR short of rate or stopped: check its power and cable (the "
                          "LiDAR step of the bring-up). A low battery: charge it. Then start again.")
                    failures.append(f"Motion guard: {why_not}")

            def guard_stop():
                if mg["proc"] is not None:
                    stop_bg(mg["proc"])
                    bg_processes[:] = [q for q in bg_processes if q is not mg["proc"]]
                    mg["proc"] = None

            def measure_and_restart(nav2_state):
                """Nav2 down, test_acc, Nav2 up again on the measured limits -- unless the motion
                guard has tripped or never let the robot move: full-power runs on a starved
                LiDAR or a flat pack are the last thing to do then. The guard is stopped while
                the board runs test_acc (its scan stops with the reboot, which would latch a
                trip) and started afresh once Nav2 is back."""
                if real_checks:
                    tripped = motion_guard_tripped(mg["trip"])
                    if tripped or not mg["ok"]:
                        why = tripped or "the motion guard did not let the robot move"
                        print(f"  ❌ TEST_ACC NOT RUN: {why}")
                        failures.append(f"test_acc: not run ({why})")
                        mg["ok"] = False
                        return nav2_state
                    guard_stop()
                for tag, proc in [(t, q) for t, q in stack_processes if t == "nav2"]:
                    _stop_group_and_wait(proc)
                    stack_processes[:] = [(t, q) for t, q in stack_processes if q is not proc]
                    bg_processes[:] = [q for q in bg_processes if q is not proc]
                failed, tuned = test_acc_phase(args, params, controller_cfg, params_path, pio_env,
                                               serial_port, flash_baud, controller, robot_name,
                                               sim=sim_mcu)
                if failed:
                    failures.append(failed)
                    print(f"  ❌ {failed}")
                cfg = tuned or params_path
                print(f"\n[6.3/6] [NAV2] Restarting Nav2 on {'the measured' if tuned else 'the configured'} limits...")
                restarted = start_nav2(nav2_cmd(cfg), args.distro, bg_processes, stack_processes,
                                       tag="nav2_measured")
                if real_checks and restarted[0]:
                    guard_start()
                return restarted

            print(f"\n[6/6] [NAV2] Launching Nav2 (distro={args.distro})...")
            nav2_ok, nav2_detail, nav2_log = start_nav2(nav2_cmd(nav2_cfg), args.distro,
                                                        bg_processes, stack_processes)
            # Before any goal, exploration or test_acc: returns inside the robot on the scan the
            # collision monitor reads hold every command at zero, with Nav2 "active".
            nav2_held = ""
            if nav2_ok:
                print("  Checking the collision monitor's scan for returns inside the robot...")
                nav2_held = self_return_step(args, nav2_cfg)
                if nav2_held:
                    failures.append(f"Nav2: held by its collision monitor ({nav2_held})")
                    nav2_ok, nav2_detail = False, f"held by its collision monitor: {nav2_held}"
            if real_checks and nav2_ok:
                guard_start()
            if do_test_acc and nav2_ok and not args.explore:
                # the goals run on the measured limits: the initial map is what SLAM has
                # now (and what the start-up exploration added); measure, then go
                nav2_ok, nav2_detail, nav2_log = measure_and_restart((nav2_ok, nav2_detail, nav2_log))
            if not nav2_ok and not nav2_held:
                print(f"  ❌ Nav2 did not activate: {nav2_detail}\n     See logs/{os.path.basename(nav2_log)}.")
                failures.append(f"Nav2: did not activate ({nav2_detail})")
            motion_ok = mg["ok"]
            if args.explore:
                # Frontier exploration instead of the fixed goal: explore_lite
                # drives Nav2 to the edge of the known map until none is left and
                # then home -- how a robot maps a space it has never seen.
                battery_phase("exploration")
                print(f"  Frontier exploration (explore_lite), up to {args.explore_timeout} s...")
                if nav2_ok and motion_ok:
                    explore = launch_bg(f"ros2 launch linorobot2_cockpit explore.launch.py "
                                        f"config_file:={params_path}", log_tag="explore_lite",
                                        distro=args.distro)
                    bg_processes.append(explore)
                    stall_s = args.explore_stall_s if args.explore_stall_s is not None else (120.0 if is_real else 0.0)
                    try:
                        with open(params_path, encoding="utf-8") as fh:
                            base_frame = ((yaml.safe_load(fh) or {}).get("slam") or {}).get("base_frame", "base_link")
                    except (OSError, yaml.YAMLError):
                        base_frame = "base_link"
                    ex_res = watch_exploration(args, mg["trip"], stall_s=stall_s, base_frame=base_frame)
                    stop_bg(explore)
                    print(ex_res.stdout)
                    ended = ex_res.returncode
                    if ended in (4, 6, 7):
                        # The room is explored and the rest lies beyond its outline (4), the battery
                        # reached the floor (6), or the robot stalled (7): explore_lite would go on
                        # asking, so it is stopped and Nav2 drives the robot home -- what
                        # explore_lite's return_to_init does.
                        why = {4: "The room is explored", 6: "At the battery floor", 7: "Stalled"}[ended]
                        print(f"  {why}: driving home (0, 0) with Nav2...")
                        home_cmd = (f"python3 {os.path.join(REPO_ROOT, 'scripts', 'test_nav2_goal.py')} "
                                    f"--goal-x 0.0 --goal-y 0.0 --timeout {args.goal_timeout} "
                                    f"--cmd-vel-type {'twist_stamped' if stamped_cmd else 'twist'} "
                                    f"--round-trips 0 --require-goal --goal-tolerance {args.goal_tolerance}"
                                    # Home is the goal wherever exploration stopped, and a room
                                    # explored round its start ends near it (MC200 2026-10-16:
                                    # 0.39 m away, refused as "vacuous"): arriving is what counts.
                                    " --min-start-gap 0"
                                    + (" --no-wall" if is_real else ""))
                        home_res = run_ros(home_cmd, timeout=args.goal_timeout + 30 + COSTMAP_READY_BUDGET_S,
                                           distro=args.distro)
                        print(home_res.stdout)
                        home_ok = home_res.returncode == 0 and not motion_guard_tripped(mg["trip"])
                        if ended == 7:
                            # a stall is a failed exploration even when the robot got home
                            print(f"  ❌ EXPLORE: stalled; the drive home {'succeeded' if home_ok else 'failed too'}")
                        elif home_ok:
                            what = "the room explored" if ended == 4 else "stopped at the battery floor"
                            print(f"  ✅ EXPLORE: returned_to_origin ({what}, driven home by Nav2)")
                            ex_res = subprocess.CompletedProcess(ex_res.args, 0, ex_res.stdout, "")
                        else:
                            what = "the room was explored" if ended == 4 else "it stopped at the battery floor"
                            print(f"  ❌ EXPLORE: {what}, but the drive home failed")
                            ex_res = subprocess.CompletedProcess(ex_res.args, 5, ex_res.stdout, "")
                    tripped = motion_guard_tripped(mg["trip"])
                    if tripped:
                        print(f"  ❌ MOTION GUARD STOPPED THE EXPLORATION: {tripped}")
                        failures.append(f"Motion guard: {tripped}")
                        motion_ok = False
                    if ex_res.returncode != 0:
                        print(_nav2_complaints(nav2_log))
                        failures.append(f"Explore: exit {ex_res.returncode}")
                    if do_test_acc and motion_ok:
                        # the explored map is the initial map: measure on it, and leave
                        # Nav2 running on what was measured
                        nav2_ok, nav2_detail, nav2_log = measure_and_restart((nav2_ok, nav2_detail, nav2_log))
                elif nav2_ok:
                    print("  ❌ EXPLORE NOT STARTED: the motion guard refused (above).")
                elif nav2_held:
                    print(f"  ❌ EXPLORE NOT STARTED: Nav2 is {nav2_detail} (above).")
                else:
                    print(f"  ❌ EXPLORE NOT STARTED: Nav2 never activated ({nav2_detail}).")
                    failures.append("Explore: Nav2 never activated")
            else:
                cmd_vel_type = "twist_stamped" if stamped_cmd else "twist"
                n_legs = 2 * args.goal_round_trips if args.goal_round_trips else 1
                behind = ("past the room's own obstacles (judged on /map)" if is_real
                          else "behind the obstacle wall")
                if args.goal_round_trips:
                    print(f"  Nav2 goal {behind} ({args.goal_x}, {args.goal_y}) and back "
                          f"home, {args.goal_round_trips} round trips ({n_legs} legs, "
                          f"{args.goal_timeout} s each)...")
                else:
                    print(f"  Nav2 goal {behind} ({args.goal_x}, {args.goal_y})...")
                goal_args = (f"--goal-x {args.goal_x} --goal-y {args.goal_y} "
                             f"--timeout {args.goal_timeout} --cmd-vel-type {cmd_vel_type} "
                             f"--round-trips {args.goal_round_trips}")
                if args.require_goal or args.goal_round_trips:
                    goal_args += f" --require-goal --goal-tolerance {args.goal_tolerance}"
                if args.goal_round_trips:
                    goal_args += f" --home-yaw-tolerance {args.home_yaw_tolerance}"
                if is_real:
                    goal_args += " --no-wall"     # the room's own obstacles, not the sim's wall
                battery_phase("Nav2 goals")
                if nav2_ok and motion_ok:
                    test_res = run_ros(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'test_nav2_goal.py')} "
                                       + goal_args, timeout=args.goal_timeout * n_legs + 20 * n_legs + 15
                                       + COSTMAP_READY_BUDGET_S,
                                       distro=args.distro)
                    tripped = motion_guard_tripped(mg["trip"])
                    if tripped:
                        test_res.stdout += f"\n  ❌ MOTION GUARD STOPPED THE GOALS: {tripped}"
                        failures.append(f"Motion guard: {tripped}")
                        motion_ok = False
                elif nav2_ok:
                    test_res = subprocess.CompletedProcess(
                        args=[], returncode=3, stderr="",
                        stdout="❌ NAV2 GOAL NOT SENT: the motion guard refused (above).")
                elif nav2_held:
                    test_res = subprocess.CompletedProcess(
                        args=[], returncode=3, stderr="",
                        stdout=f"❌ NAV2 GOAL NOT SENT: Nav2 is {nav2_detail} (above); the robot "
                               f"could not move.")
                else:
                    # A goal sent to a stack that never activated is rejected on
                    # arrival ("Action server is inactive") and the transcript then
                    # reads like a navigation failure. The failure is the lifecycle
                    # one above; say so and let the drive suite below place it.
                    test_res = subprocess.CompletedProcess(
                        args=[], returncode=3, stderr="",
                        stdout=f"❌ NAV2 GOAL NOT SENT: the stack never activated ({nav2_detail}); "
                               f"a goal would only be rejected. See logs/{os.path.basename(nav2_log)}.")
                print(test_res.stdout)
                if test_res.returncode != 0:
                    # A goal that ABORTED says error_code=203 and nothing else, and the
                    # log that explains it dies with the container on a bench. Surface
                    # the reason HERE, where the transcript is kept: measured
                    # 2026-09-22, five legs aborted with TF error codes and there was
                    # nothing left afterwards to say which transform, or how late.
                    print(_nav2_complaints(nav2_log))
                if test_res.returncode == 0:
                    print("  🎉 Nav2 planned around the obstacle wall and executed the motion!")
                else:
                    print(f"  ⚠️ Nav2 goal test returned {test_res.returncode}; continuing to the mapping spin...")
                    if test_res.stderr and test_res.stderr.strip():
                        print("     --- goal test stderr ---")
                        for line in test_res.stderr.strip().splitlines():
                            print(f"     {line}")
                    failures.append(f"Nav2: goal test exit {test_res.returncode}")

                    # Why it failed is the drive suite's job, below: it runs on every
                    # pass now, right after this, and a base that still does 6/6
                    # puts the fault above the base.
        else:
            # Nav2 skipped (--no-nav2, or no scan source) while SLAM runs: a spin on
            # the spot maps what the robot can see. Never spin a real robot open-loop.
            if is_real:
                print("\n[6/6] [EXPLORE] Nav2 skipped: refusing open-loop mapping spin on a real robot.")
            else:
                print("\n[6/6] [EXPLORE] Nav2 skipped (per argument or no LiDAR). Simulating a mapping rotation...")
                drive = launch_bg(drive_cmd, log_tag="drive", distro=args.distro)
                bg_processes.append(drive)
                time.sleep(args.explore_sec)
                stop_bg(drive)
        if args.drive_test:
            # Rates prove the board TALKS; only driving proves it MOVES, and moves
            # the way it was told -- the SimEncoder invert and the PID windup each
            # shipped perfect 50 Hz topics on a base that spun in place or pinned a
            # rail. Every pass runs the drive manoeuvres unless --no-drive-test, and a
            # failure is recorded but not fatal. They run HERE, after the goal,
            # because running them before SLAM left a 0.46-0.48 m residual in the
            # pose that SLAM then anchored its map to. When the goal has just
            # failed they are also the diagnostic: a base that still does 6/6 puts
            # the fault above the base. See docs memory "always flash and drive".
            # The drivetrain decides how many manoeuvres there are and what the
            # strafe pair must answer, so the suite is told which base this is
            # rather than left to assume a differential one.
            base_type = str((params.get("kinematics") or {}).get("base_type", "2wd")).lower()
            n_moves = 8
            # And against the room: with a LiDAR, the suite matches scans through each
            # manoeuvre and judges odometry's distance and turn by them (odom_check.py) --
            # the one check a wrong wheel diameter or a slipping track cannot pass.
            drive_lidar = scan_from == "lidar" and has_lidar
            battery_phase("drive suite")
            print(f"\n[6.5/6] [DRIVE] {n_moves} manoeuvres ({base_type}), checked against "
                  f"odometry" + (" and odometry against the LiDAR" if drive_lidar else "") + "...")
            stamped_now = wants_stamped_cmd_vel(args.distro, controller_cfg, params)
            tname = "geometry_msgs/msg/TwistStamped" if stamped_now else "geometry_msgs/msg/Twist"
            # The config and the world, so the suite knows the walls the simulated base is
            # held by (a --world given here overrides the config's, as it does for bringup).
            drive_world = ("map" if args.world_map else (args.world or "")) if not is_real else ""
            drive_res = run_ros(f"python3 {os.path.join(REPO_ROOT, 'scripts', 'drive_suite.py')} "
                                f"{tname} --config {params_path} --base-type {base_type}"
                                + (f" --world {drive_world}" if drive_world else "")
                                + (" --lidar" if drive_lidar else "")
                                # a real room: no simulated walls, and the scan checked
                                # before every manoeuvre (shortened or skipped, never blind)
                                + (f" --real --guard {clearance_real(params)}" if is_real else ""),
                                timeout=240 if drive_lidar else 140, distro=args.distro)
            if drive_res.stdout:
                print(drive_res.stdout)
            raw_after, ekf_after = _odom_xy(args.distro), _ekf_xy(args.distro)
            if raw_after and ekf_after and math.hypot(*raw_after) > 0.2 \
                    and math.hypot(*ekf_after) < 0.05:
                # The suite reads /odom/unfiltered; Nav2 steers by the EKF's
                # /odom. An EKF that did not follow the base is what a goal
                # reports as "Failed to make progress" with the robot visibly
                # driving -- measured on the GenDrv, EKF pinned at (0, 0) while
                # the base drove 4 m, and the cause was a split TF tree.
                print(f"  ❌ the EKF did not follow the base: /odom/unfiltered is "
                      f"{math.hypot(*raw_after):.2f} m out, /odom reads "
                      f"({ekf_after[0]:.3f}, {ekf_after[1]:.3f}). Nav2 steers by /odom, so every "
                      f"goal fails while the base drives. Check the ekf block and the TF tree.")
                failures.append("EKF does not follow /odom/unfiltered")
            if drive_res.returncode == 0:
                # the suite's own count: a real room skips what it has no space for, and
                # "all 8 correct" over 5 driven and 3 skipped said more than was tested
                v = re.search(r"VERDICT: (\d+)/(\d+) manoeuvres correct.*?(\d+) skipped",
                              drive_res.stdout or "")
                if v and int(v.group(3)):
                    print(f"  ✅ {v.group(1)}/{v.group(2)} manoeuvres driven were correct ({base_type}); "
                          f"{v.group(3)} of {n_moves} skipped: no room for them here.")
                else:
                    print(f"  ✅ All {n_moves} manoeuvres correct ({base_type}).")
            else:
                print(f"  ⚠️ Drive suite returned {drive_res.returncode} — see the verdict above.")
                failures.append(f"Drive suite: exit {drive_res.returncode}")

        if args.topics_only:
            print("\n[MAP] Skipped per --topics-only: no SLAM ran, so there is no map.")
            print("\n==================================================================")
            if failures:
                print("⚠️ 1-Click Pipeline finished with problems:")
                for f in failures:
                    print(f"   • {f}")
                print("==================================================================")
                return 1
            print("✅ Topics verified" + (" and the base drove" if args.drive_test else
                                          ", nothing commanded (--no-drive-test)")
                  + ": the run did what --topics-only asks.")
            print("==================================================================")
            return 0

        if args.map:
            print(f"\n[MAP] Navigated on the saved map {user_map_path(args.map)}; there is no new map to save.")
        elif not slam_ran:
            # A robot with no scan source skipped SLAM: there is no map, and asking the
            # saver for one failed a run that did everything it could.
            print("\n[MAP] Skipped: no SLAM ran (no scan source), so there is no map to save.")
        else:
            battery_phase("map save (at rest)")
            print(f"\n[MAP] Saving the map to '{args.map_output}'...")
            # save_map_timeout=15: /map is transient-local and the saver has to get
            # its subscription matched inside the window; 2 s is a coin toss on a
            # machine that just brought Nav2 up.
            save_res = run_ros(f"ros2 run nav2_map_server map_saver_cli -f {args.map_output} "
                               f"--ros-args -p save_map_timeout:=15.0", timeout=30, distro=args.distro)
            if save_res.returncode == 0:
                print(f"🎉 MAP SAVED: {user_map_path(args.map_output)}.yaml / .pgm")
            else:
                print(f"⚠️ Map saver returned {save_res.returncode}: {save_res.stdout} {save_res.stderr}")
                failures.append(f"Map saver: exit {save_res.returncode}")

        print("\n==================================================================")
        if failures:
            print(f"❌ 1-Click Pipeline finished WITH {len(failures)} FAILED STEP(S):")
            for item in failures:
                print(f"   - {item}")
            print("==================================================================")
            return 1
        print("✅ 1-Click Pipeline Finished Successfully!")
        print("==================================================================")
        return 0
    finally:
        battery_report()
        keep = getattr(args, "keep_running", False)
        kept = {id(p) for _, p in stack_processes} if keep else set()
        if keep and stack_processes:
            for tag, proc in stack_processes:
                try:
                    robot_stack.record(tag, proc.pid)
                except Exception as exc:
                    print(f"  (could not record {tag} for the Stop buttons: {exc})")
            print("\nLeaving the robot running:")
            for tag, proc in stack_processes:
                print(f"   {tag:<8} pid {proc.pid}   logs/{tag}.log")
            print("   Stop it from the cockpit (Bringup / SLAM / Nav2 Stop), or:")
            print("   python3 scripts/robot_stack.py --stop")
            print("   Re-run with --shutdown-when-done to tear it down here instead.")
        else:
            print("\nCleaning up background ROS 2 launch processes...")
        stop_all_bg(bg_processes, kept)
        for f in open_log_files:
            try:
                f.close()
            except Exception:
                pass


if __name__ == "__main__":
    _progress = start_progress_log()
    try:
        _rc = main()
    except SystemExit as _e:
        _progress.end(f"exit {_e.code}")
        raise
    except KeyboardInterrupt:
        _progress.end("interrupted")
        # Stop (the cockpit's button, or Ctrl-C). main()'s finally has already
        # stopped what this run started; a traceback here only read as a crash.
        print("\n⏹ 1-Click run stopped (interrupted).", flush=True)
        sys.exit(130)
    except Exception as _e:
        _progress.end(f"crashed: {type(_e).__name__}: {_e}")
        raise
    _progress.end(f"exit {_rc}")
    sys.exit(_rc)
