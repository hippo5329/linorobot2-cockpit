#!/usr/bin/env python3
# ==============================================================================
# Linorobot2 Cockpit — Process Runners, Gamepad & Port Safety Manager
#
# Adheres strictly to AGENTS.md:
# 1. Targeted PID signaling only (kill / killpg). NEVER use pkill or killall.
# 2. Port immunity for 8000, 5173, and 9090.
# ==============================================================================

import collections
import glob
import json
import os
import queue
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tempfile
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

IMMUNE_PORTS = {8000, 5173, 9090}
BRINGUP_HEALTH_TOPICS = [
    ("odom", "/odom", "EKF fused odometry", 10.0),
    ("odom_raw", "/odom/unfiltered", "micro-ROS raw odometry", 10.0),
    ("imu", "/imu/data", "IMU orientation & angular velocity", 20.0),
    ("scan", "/scan", "Laser scan", 5.0),
]
# Message type per health topic, for the direct subscription in
# check_bringup_health(). Keyed like BRINGUP_HEALTH_TOPICS; a topic missing
# here is still listed as advertised, just never rated.
BRINGUP_HEALTH_TYPES = {
    "odom": "nav_msgs/msg/Odometry",
    "odom_raw": "nav_msgs/msg/Odometry",
    "imu": "sensor_msgs/msg/Imu",
    "scan": "sensor_msgs/msg/LaserScan",
    "camera_scan": "sensor_msgs/msg/LaserScan",
    "depth_image": "sensor_msgs/msg/Image",
}
BRINGUP_TF_CHAIN = [
    ("odom", "base_link"),
    ("base_link", "laser"),
]


# The active robot's DDS domain, as a callable returning an int (core.py installs
# cockpit_paths.robot_domain_id over the active config). Read per command, so a
# domain saved in the UI applies to the next process started -- a running stack
# stays where it started until it is restarted.
DOMAIN_RESOLVER: Optional[Callable[[], int]] = None


def domain_export() -> str:
    """`export ROS_DOMAIN_ID=<n>` for the active robot, or "" with no resolver."""
    if DOMAIN_RESOLVER is None:
        return ""
    try:
        n = int(DOMAIN_RESOLVER())
    except Exception as e:  # a broken config must not stop every ROS command
        print(f"[cockpit] could not resolve the robot's ROS domain, keeping the inherited one: {e}")
        return ""
    return f"export ROS_DOMAIN_ID={n}"


_ALLOWED_DISTROS = {"", "auto", "humble", "jazzy", "kilted", "lyrical", "rolling"}
_SSH_HOST_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._:-]{0,252}$")
_SSH_USER_RE = re.compile(r"^[A-Za-z_][A-Za-z0-9._-]{0,63}$")


def ros_setup_shell(distro: str = "auto") -> str:
    """Shell prefix that sources whichever ROS 2 is installed here.

    Explicit distro first, then whatever /opt/ros holds, then the workspace
    built from this repo. Every ROS command the supervisor runs goes through
    this, so there is exactly one place that knows where ROS lives.
    """
    distro = str(distro or "auto").strip()
    if distro not in _ALLOWED_DISTROS:
        raise ValueError(f"Unsupported ROS distro: {distro!r}")
    repo_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    ros = (f"if [ -n \"{distro}\" ] && [ \"{distro}\" != \"auto\" ] && [ -f /opt/ros/{distro}/setup.bash ]; "
           f"then source /opt/ros/{distro}/setup.bash; "
           "elif [ -f /opt/ros/lyrical/setup.bash ]; then source /opt/ros/lyrical/setup.bash; "
           "elif [ -f /opt/ros/jazzy/setup.bash ]; then source /opt/ros/jazzy/setup.bash; "
           "elif [ -f /opt/ros/rolling/setup.bash ]; then source /opt/ros/rolling/setup.bash; fi")
    uros = ("if [ -f /uros_ws/install/setup.bash ]; then source /uros_ws/install/setup.bash; "
            "elif [ -f /opt/uros_ws/install/setup.bash ]; then source /opt/uros_ws/install/setup.bash; "
            "elif [ -f $HOME/uros_ws/install/setup.bash ]; then source $HOME/uros_ws/install/setup.bash; fi")
    # See one_click_pipeline._ros_env: Nav2 from source on distros with no
    # nav2_bringup binary.
    nav2 = ("if [ -f /opt/nav2_ws/install/setup.bash ]; then "
            "source /opt/nav2_ws/install/setup.bash; fi")
    ws = (f"if [ -f /opt/lino_ws/setup.bash ]; then source /opt/lino_ws/setup.bash; "
          f"elif [ -f {repo_root}/install/setup.bash ]; then source {repo_root}/install/setup.bash; "
          f"elif [ -f {repo_root}/../../install/setup.bash ]; then source {repo_root}/../../install/setup.bash; "
          "elif [ -f $HOME/cockpit_ws/install/setup.bash ]; then source $HOME/cockpit_ws/install/setup.bash; fi")
    # The Fast DDS profiles (config/fastdds_service_qos.xml: type matching by
    # name, and the 10 s service-reply ceiling). The robot image sets this for
    # the whole container; this is for the supervisor running natively, and it
    # never overrides a value the environment already carries.
    qos = os.path.join(repo_root, "config", "fastdds_service_qos.xml")
    qos_export = (f'if [ -z "$FASTDDS_DEFAULT_PROFILES_FILE" ] && [ -f "{qos}" ]; '
                  f'then export FASTDDS_DEFAULT_PROFILES_FILE="{qos}"; fi')
    # The robot's domain last: every node, the pipeline and rosbridge alike join
    # the domain its board is flashed for (cockpit_paths.robot_domain_id).
    dom = domain_export()
    return f"{ros}; {uros}; {nav2}; {ws}; {qos_export}; {dom + '; ' if dom else ''}true"


class ProcessRunner:
    """Manages long-running streaming shell processes for a named slot."""

    def __init__(self, name: str):
        self.name = name
        self.process: Optional[subprocess.Popen] = None
        self.lock: threading.Lock = threading.Lock()
        self.history: collections.deque = collections.deque(maxlen=1000)
        self.subscribers: List[queue.Queue] = []
        self.command_str: str = ""

    def subscribe(self, q: queue.Queue):
        with self.lock:
            self.subscribers.append(q)

    def unsubscribe(self, q: queue.Queue):
        with self.lock:
            if q in self.subscribers:
                self.subscribers.remove(q)

    def _broadcast(self, event_type: str, payload: Dict[str, Any]):
        with self.lock:
            if event_type == "output":
                self.history.append(payload.get("line", ""))
            subs = list(self.subscribers)
        for q in subs:
            try:
                q.put_nowait((event_type, payload))
            except Exception:
                pass

    def is_busy(self) -> bool:
        with self.lock:
            return self.process is not None and self.process.poll() is None

    def get_history(self) -> List[str]:
        with self.lock:
            return list(self.history)

    def start_streaming(
        self,
        command: str,
        cwd: str,
        send_event: Optional[Callable[[str, Dict[str, Any]], None]] = None,
    ) -> bool:
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                return False
            self.history.clear()
            self.command_str = command
            env = os.environ.copy()
            env["PYTHONUNBUFFERED"] = "1"

            full_cmd = ["bash", "-lc", command]

            try:
                self.process = subprocess.Popen(
                    full_cmd,
                    cwd=cwd,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.STDOUT,
                    text=True,
                    env=env,
                    preexec_fn=os.setsid,
                )
            except Exception as e:
                if send_event:
                    send_event("output", {"line": f"[runner error] failed to start: {e}"})
                return False

        proc = self.process
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                stripped = line.rstrip("\n")
                if send_event:
                    send_event("output", {"line": stripped})
                self._broadcast("output", {"line": stripped})
        finally:
            proc.wait()
            exit_code = proc.returncode
            with self.lock:
                if self.process is proc:
                    self.process = None
            if send_event:
                send_event("done", {"exit_code": exit_code})
            self._broadcast("done", {"exit_code": exit_code})
        return True

    def kill(self) -> bool:
        with self.lock:
            proc = self.process
            if proc is None or proc.poll() is not None:
                return False
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                proc.wait(timeout=3)
            except Exception:
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
            self.process = None
            return True


GAMEPAD_READY_LINE = "GAMEPAD_READY"   # scripts/gamepad_publisher.py READY_LINE
GAMEPAD_READY_TIMEOUT_S = 40.0        # a slow robot computer starts Python and rclpy in ~5-15 s


class GamepadRunner:
    """Virtual gamepad cmd_vel publisher."""

    def __init__(self, repo_root: str):
        self.repo_root = repo_root
        self.process: Optional[subprocess.Popen] = None
        self.lock: threading.Lock = threading.Lock()
        self.target: Tuple[float, float, float] = (0.0, 0.0, 0.0)
        self.topic: Optional[str] = None
        # Where the publisher writes its stall verdict (scripts/stall_check.py): one file
        # per backend process, so two cockpits on one machine cannot read each other's.
        self.status_file = os.path.join(tempfile.gettempdir(), f"cockpit_gamepad_{os.getpid()}.json")

    def is_running(self) -> bool:
        with self.lock:
            return self.process is not None and self.process.poll() is None

    def start(self, topic: str = "/cmd_vel") -> bool:
        with self.lock:
            running = self.process is not None and self.process.poll() is None
            if running and self.topic == topic:
                return True
        if running:
            self.kill()   # asked for another topic: one publisher, on the topic asked for
        with self.lock:
            if self.process is not None and self.process.poll() is None:
                return self.topic == topic   # another request started one meanwhile
            script = os.path.join(self.repo_root, "scripts", "gamepad_publisher.py")
            if not os.path.isfile(script):
                return False
            try:
                os.remove(self.status_file)      # no verdict from a previous publisher
            except OSError:
                pass
            cmd = (f"python3 {shlex.quote(script)} --topic {shlex.quote(topic)} "
                   f"--status-file {shlex.quote(self.status_file)}")
            env = os.environ.copy()
            env["PYTHONUNBUFFERED"] = "1"
            try:
                full_cmd = ["bash", "-lc", f"{ros_setup_shell()} && {cmd}"]

                self.process = subprocess.Popen(
                    full_cmd,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                    text=True,
                    env=env,
                    preexec_fn=os.setsid,
                )
                self.topic = topic
            except Exception:
                return False
            proc, ready = self.process, threading.Event()

            def pump(out):
                # READY_LINE, then keep draining so the publisher never blocks on a full pipe
                for line in out:
                    if line.strip() == GAMEPAD_READY_LINE:
                        ready.set()
            threading.Thread(target=pump, args=(proc.stdout,), daemon=True).start()
        # "started" only once the node exists (outside the lock: send() and kill() still run).
        # Before, the page said "publishing" while a slow robot computer was still starting
        # Python and rclpy, its commands queued in the pipe, and the robot got only the last
        # one -- the release, zeros (an Arduino UNO Q, 2026-10-15).
        deadline = time.time() + GAMEPAD_READY_TIMEOUT_S
        while not ready.wait(0.2):
            if proc.poll() is not None or time.time() > deadline:
                with self.lock:
                    if self.process is proc:
                        self.process = None
                try:
                    os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
                except Exception:
                    pass
                return False
        return True

    def send(self, linear_x: float, linear_y: float, angular_z: float) -> bool:
        with self.lock:
            proc = self.process
            if proc is None or proc.poll() is not None:
                return False
            try:
                proc.stdin.write(f"{linear_x} {linear_y} {angular_z}\n")
                proc.stdin.flush()
                self.target = (linear_x, linear_y, angular_z)
                return True
            except (BrokenPipeError, ValueError):
                self.process = None
                return False

    def status(self) -> dict:
        """The publisher's last stall verdict: commanded vs measured, and whether it is stuck.

        A verdict older than 2 s (the publisher writes every 0.25 s) or no verdict at all is
        reported as unknown, never as moving freely."""
        running = self.is_running()
        try:
            with open(self.status_file) as fh:
                st = json.load(fh)
        except (OSError, ValueError):
            return {"stalled": None, "running": running, "reason": "no stall verdict yet"}
        if time.time() - float(st.get("t", 0)) > 2.0:
            return {"stalled": None, "running": running, "reason": "stall verdict is stale",
                    "commanded": st.get("commanded"), "measured": st.get("measured")}
        st["running"] = running
        return st

    def kill(self) -> bool:
        with self.lock:
            proc = self.process
            self.process = None
        if proc is None or proc.poll() is not None:
            return False
        try:
            try:
                proc.stdin.close()
            except Exception:
                pass
            os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
            proc.wait(timeout=2)
        except Exception:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
            except Exception:
                pass
        return True


def check_agent_port_status(
    port: str = "/dev/ttyUSB0",
    mode: str = "serial",
    udp_port: int = 8888,
    host: Optional[str] = None,
    user: Optional[str] = None,
) -> Dict[str, Any]:
    res: Dict[str, Any] = {
        "status": "ok",
        "in_use": False,
        "mode": mode,
        "target": port if mode in ["serial", "multiserial"] else f"UDP:{udp_port}",
        "holder_type": "none",
        "pids": [],
        "process_names": [],
        "container_id": "",
        "container_name": "",
        "is_microros": False,
        "details": "",
        "summary": "Port is available",
    }

    udp_port = int(udp_port)
    if not (1 <= udp_port <= 65535):
        res["status"] = "error"
        res["details"] = f"Invalid UDP port: {udp_port}"
        return res

    if host:
        host_s = str(host).strip()
        user_s = str(user).strip() if user else ""
        if not _SSH_HOST_RE.match(host_s):
            res["status"] = "error"
            res["details"] = f"Invalid SSH host: {host!r}"
            return res
        if user_s and not _SSH_USER_RE.match(user_s):
            res["status"] = "error"
            res["details"] = f"Invalid SSH user: {user!r}"
            return res
        ssh_cmd = [
            "ssh", "-o", "BatchMode=yes", "-o", "ConnectTimeout=3",
            "-o", "StrictHostKeyChecking=no", "-o", "UserKnownHostsFile=/dev/null",
            "--",
            f"{user_s}@{host_s}" if user_s else host_s
        ]
        if mode in ["serial", "multiserial"]:
            qport = shlex.quote(str(port))
            script = (
                f"echo '---FUSER---'; fuser {qport} 2>/dev/null || true; "
                f"echo '---CONTAINERS---'; "
                f"docker ps --no-trunc --format '{{{{.ID}}}}|{{{{.Names}}}}|{{{{.Image}}}}|{{{{.Command}}}}' 2>/dev/null || true; "
                f"podman ps --no-trunc --format '{{{{.ID}}}}|{{{{.Names}}}}|{{{{.Image}}}}|{{{{.Command}}}}' 2>/dev/null || true; "
                f"echo '---PROCESSES---'; "
                f"pgrep -fa 'MicroXRCEAgent|micro_ros_agent' 2>/dev/null || true"
            )
        else:
            script = (
                f"echo '---FUSER---'; fuser '{udp_port}/udp' 2>/dev/null || true; "
                f"echo '---CONTAINERS---'; "
                f"docker ps --no-trunc --format '{{{{.ID}}}}|{{{{.Names}}}}|{{{{.Image}}}}|{{{{.Command}}}}' 2>/dev/null || true; "
                f"podman ps --no-trunc --format '{{{{.ID}}}}|{{{{.Names}}}}|{{{{.Image}}}}|{{{{.Command}}}}' 2>/dev/null || true; "
                f"echo '---PROCESSES---'; "
                f"ss -ulnp 'sport = :{udp_port}' 2>/dev/null || true"
            )
        try:
            r = subprocess.run(ssh_cmd + [script], capture_output=True, text=True, timeout=5)
            output = r.stdout
        except Exception as e:
            res["status"] = "error"
            res["details"] = f"SSH error: {e}"
            return res
        return _parse_port_check_output(output, port, mode, udp_port, res)

    # Local port checks
    output_parts = ["---FUSER---"]
    if mode in ["serial", "multiserial"]:
        if os.path.exists(port):
            try:
                f = subprocess.run(["fuser", port], capture_output=True, text=True, timeout=2)
                output_parts.append(f.stdout)
            except Exception:
                pass
        output_parts.append("---CONTAINERS---")
        for engine in ["docker", "podman"]:
            try:
                d = subprocess.run([engine, "ps", "--no-trunc", "--format", "{{.ID}}|{{.Names}}|{{.Image}}|{{.Command}}"], capture_output=True, text=True, timeout=2)
                output_parts.append(d.stdout)
            except Exception:
                pass
        output_parts.append("---PROCESSES---")
        try:
            pr = subprocess.run(["pgrep", "-fa", "MicroXRCEAgent|micro_ros_agent"], capture_output=True, text=True, timeout=2)
            output_parts.append(pr.stdout)
        except Exception:
            pass
    else:
        try:
            f = subprocess.run(["fuser", f"{udp_port}/udp"], capture_output=True, text=True, timeout=2)
            output_parts.append(f.stdout)
        except Exception:
            pass
        output_parts.append("---CONTAINERS---")
        for engine in ["docker", "podman"]:
            try:
                d = subprocess.run([engine, "ps", "--no-trunc", "--format", "{{.ID}}|{{.Names}}|{{.Image}}|{{.Command}}"], capture_output=True, text=True, timeout=2)
                output_parts.append(d.stdout)
            except Exception:
                pass
        output_parts.append("---PROCESSES---")
        try:
            pr = subprocess.run(["ss", "-ulnp", f"sport = :{udp_port}"], capture_output=True, text=True, timeout=2)
            output_parts.append(pr.stdout)
        except Exception:
            pass

    return _parse_port_check_output("\n".join(output_parts), port, mode, udp_port, res)


def _parse_port_check_output(output: str, port: str, mode: str, udp_port: int, res: Dict[str, Any]) -> Dict[str, Any]:
    fuser_pids = []
    containers = []
    processes = []
    current_sec = None

    for line in output.splitlines():
        line_s = line.strip()
        if line_s == "---FUSER---":
            current_sec = "fuser"
            continue
        elif line_s == "---CONTAINERS---":
            current_sec = "containers"
            continue
        elif line_s == "---PROCESSES---":
            current_sec = "processes"
            continue

        if current_sec == "fuser" and line_s:
            for p in line_s.split():
                clean_p = p.rstrip("m").rstrip("e")
                if clean_p.isdigit():
                    fuser_pids.append(int(clean_p))
        elif current_sec == "containers" and line_s:
            containers.append(line_s)
        elif current_sec == "processes" and line_s:
            processes.append(line_s)

    # Check matching containers
    target_match = os.path.basename(port) if mode in ["serial", "multiserial"] else str(udp_port)
    for c_line in containers:
        parts = c_line.split("|")
        cid = parts[0]
        cname = parts[1] if len(parts) > 1 else ""
        cimg = parts[2] if len(parts) > 2 else ""
        ccmd = parts[3] if len(parts) > 3 else ""
        if target_match in ccmd or "micro-ros-agent" in cimg or "micro_ros_agent" in ccmd:
            res["in_use"] = True
            res["holder_type"] = "container"
            res["container_id"] = cid[:12]
            res["container_name"] = cname
            res["is_microros"] = "micro-ros-agent" in cimg or "micro_ros_agent" in ccmd
            res["summary"] = f"Held by container '{cname}' ({cid[:12]})"
            return res

    # Check matching host pids
    if fuser_pids:
        res["in_use"] = True
        res["holder_type"] = "process"
        res["pids"] = fuser_pids
        for pid in fuser_pids:
            try:
                cmdline = subprocess.check_output(["ps", "-p", str(pid), "-o", "args="], text=True).strip()
                res["process_names"].append(cmdline)
                if "micro_ros_agent" in cmdline:
                    res["is_microros"] = True
            except Exception:
                pass
        p_names = ", ".join(res["process_names"]) or f"PID {fuser_pids}"
        res["summary"] = f"Held by process: {p_names}"
        return res

    # Check background micro_ros_agent processes
    for pr_line in processes:
        if "micro_ros_agent" in pr_line:
            parts = pr_line.split(None, 1)
            if parts and parts[0].isdigit():
                pid = int(parts[0])
                res["in_use"] = True
                res["holder_type"] = "process"
                res["pids"].append(pid)
                res["process_names"].append(parts[1] if len(parts) > 1 else "micro_ros_agent")
                res["is_microros"] = True
                res["summary"] = f"Held by micro_ros_agent (PID {pid})"
                return res

    return res


def release_agent_port(
    port: str = "/dev/ttyUSB0",
    mode: str = "serial",
    udp_port: int = 8888,
    host: Optional[str] = None,
    user: Optional[str] = None,
) -> Dict[str, Any]:
    """
    Safely releases the port by terminating the holding processes using targeted PID kill.
    NEVER uses pkill or killall. Enforces port immunity for 8000, 5173, and 9090.
    """
    status = check_agent_port_status(port, mode, udp_port, host=host, user=user)
    res = {
        "status": "ok",
        "released": True,
        "actions": [],
        "errors": [],
    }

    if not status["in_use"]:
        res["actions"].append("Port was already free.")
        return res

    # Container release
    if status.get("container_id"):
        cid = status["container_id"]
        for eng in ["docker", "podman"]:
            try:
                subprocess.run([eng, "stop", cid], capture_output=True, timeout=5)
                res["actions"].append(f"Stopped container {cid} via {eng}")
            except Exception:
                pass

    # Process release by targeted PID
    for pid in status.get("pids", []):
        try:
            # Check if PID is holding an immune port
            holders = subprocess.check_output(["lsof", "-i", "-P", "-n"], text=True).splitlines()
            is_immune = False
            for h in holders:
                if str(pid) in h:
                    for immune_p in IMMUNE_PORTS:
                        if f":{immune_p}" in h:
                            is_immune = True
                            break
            if is_immune:
                res["errors"].append(f"Refusing to terminate PID {pid}: bound to protected port.")
                continue

            os.kill(pid, signal.SIGINT)
            time.sleep(0.5)
            # If still alive, SIGTERM
            try:
                os.kill(pid, 0)
                os.kill(pid, signal.SIGTERM)
            except OSError:
                pass
            res["actions"].append(f"Sent targeted signal to PID {pid}")
        except Exception as e:
            res["errors"].append(f"Error terminating PID {pid}: {e}")

    time.sleep(0.5)
    # Re-verify
    recheck = check_agent_port_status(port, mode, udp_port, host=host, user=user)
    res["released"] = not recheck["in_use"]
    return res


def rate_from_stamps(stamps: List[float]) -> Optional[float]:
    """Messages per second over the span actually observed, or None for < 2."""
    if len(stamps) < 2:
        return None
    span = stamps[-1] - stamps[0]
    return (len(stamps) - 1) / span if span > 0 else None


_HEALTH_PROBE_PY = r"""
import sys, time, json, importlib
import rclpy
from rclpy.qos import qos_profile_sensor_data
spec = json.loads(sys.argv[1]); window = float(sys.argv[2]); settle = float(sys.argv[3])
rclpy.init(); node = rclpy.create_node("cockpit_bringup_health")
stamps = {t: [] for t in spec}
def sub(topic, typ):
    mod, cls = typ.rsplit("/", 1)
    msg_type = getattr(importlib.import_module(mod.replace("/", ".")), cls)
    node.create_subscription(msg_type, topic, lambda m, t=topic: stamps[t].append(time.monotonic()),
                             qos_profile_sensor_data)
for t, typ in spec.items():
    sub(t, typ)
# The graph is read here, by this node, rather than by a `ros2 topic list` before
# it: that CLI's start-up alone took 5-14 s on a small robot computer, and the two
# in series ran past 30 s. Every topic is subscribed before discovery, so none
# waits on the listing.
#
# The micro-ROS agent's endpoints can take several seconds to match a new
# participant under the cockpit's Fast DDS profile, where host nodes match at
# once: a fixed 3 s window rated /odom and /scan and showed /odom/unfiltered
# as silent while a 6 s reader beside it saw 50 Hz. So spin up to `window`, and
# leave as soon as every topic has rated -- or, after `settle` s of discovery,
# as soon as every topic still unrated is one nobody advertises.
#
# Advertised means a PUBLISHER: the graph's topic list also names topics that only
# have subscribers -- this probe's own, for one.
start = time.monotonic(); deadline = start + window
graph = set(); present = set(); listed = 0.0
while True:
    now = time.monotonic()
    if now - listed >= 0.5 or now >= deadline:
        graph = {n for n, _ in node.get_topic_names_and_types()}
        present = {t for t in spec if t in graph and node.count_publishers(t) > 0}; listed = now
    if now >= deadline:
        break
    waiting = [t for t in spec if len(stamps[t]) < 8 and (t in present or now - start < settle)]
    if not waiting:
        break
    rclpy.spin_once(node, timeout_sec=0.05)
print(json.dumps({"graph": sorted(graph), "present": sorted(present), "stamps": stamps}))
"""


# The probe's start-up allowance on top of its measuring window: a login shell, the ROS setup
# files and rclpy's import take 5-14 s on an Arduino UNO Q (2026-10-15), seconds on a PC.
LIST_TIMEOUT_S = 20.0
HEALTH_SETTLE_S = 3.0   # discovery time before an unadvertised topic stops being waited for


def expected_scan(controller: Dict[str, Any]) -> tuple:
    """(has_scan, why): whether bringup health must see /scan on this robot, and, when not, why.

    The rule bringup and the 1-Click pipeline apply (depth_camera): no LiDAR and no depth
    camera, no /scan; and a SIMULATED serial LD19 whose port is absent reaches nothing -- a
    bare ESP32 has no LIDAR_RXD bridge and its 921600 link cannot carry raw_scan, so in Sim
    mode it has no /scan, and the pipeline says "topics and drive only". The health card
    demanded one anyway and called every bare ESP32 bringup unhealthy (web UI gate, 2026-10-19:
    "/scan not advertised after 248 s"). Real mode keeps the demand: use_sim_ld19 is off there,
    so an unplugged LiDAR stays a failure. Unreadable means expected, as before."""
    try:
        import depth_camera
        if depth_camera.scan_source(controller) is None:
            return False, "no LiDAR or depth camera on this robot: not expected"
        port = str((controller.get("lidar") or {}).get("serial_port") or "/dev/ttyUSB1")
        why = depth_camera.sim_scan_unreachable(controller, port)
        if why:
            return False, f"no simulated scan in Sim mode: {why}"
    except Exception:
        pass
    return True, ""


def depth_health_rows(controller: Dict[str, Any]) -> List[tuple]:
    """The depth camera's rows for the health card, beside the fixed ones: its depth image
    (a real camera; the simulated one renders only a scan) and, beside a LiDAR, its scan on
    camera/scan. Without these the card had no way to show a camera working: with a LiDAR
    fitted the camera's scan is not /scan, and nothing else on the card read it (review
    2026-10-26). Informational -- readiness stays the board's odometry and /scan."""
    rows: List[tuple] = []
    try:
        import depth_camera
        if not depth_camera.camera_fitted(controller):
            return rows
        model = depth_camera.depth_model(controller)
        label = depth_camera.DEPTH_MODELS[model][1] if model in depth_camera.DEPTH_MODELS else "depth camera"
        if model in depth_camera.DEPTH_MODELS and not depth_camera.use_sim_depth(controller):
            rows.append(("depth_image", depth_camera.DEPTH_MODELS[model][3], f"{label} depth image", 10.0))
        if depth_camera.camera_role(controller) == "obstacles":
            rows.append(("camera_scan", "/" + depth_camera.CAMERA_SCAN_TOPIC,
                         f"{label} scan (Nav2 obstacles)", 5.0))
    except Exception:
        pass
    return rows


def check_bringup_health(timeout: float = 4.0, has_imu: bool = True,
                         has_scan: bool = True, scan_why: str = "",
                         extra_rows: Optional[List[tuple]] = None) -> Dict[str, Any]:
    """Queries the active ROS 2 graph on this machine.

    Rates come from a direct rclpy subscription with the sensor-data QoS, NOT
    from shelling out to `ros2 topic hz`. That CLI first looks the publisher
    up in the graph to copy its QoS, and under the cockpit's Fast DDS profile
    (config/fastdds_service_qos.xml, type_propagation=registration_only) that
    lookup does not find the micro-ROS agent's publishers: `ros2 topic list`
    shows /odom/unfiltered and /imu/data, `ros2 topic hz` on either says
    "does not appear to be published yet", and a 3 s `timeout` then killed it
    with nothing parsed. The card showed two red rows on a robot whose own
    1-Click gate had just measured both topics at 50 Hz -- through exactly the
    subscription used here, which matches best-effort and reliable alike and
    needs no graph lookup at all. Measured 2026-09-22 on a bare Pico 2.

    Ready means the board publishes /odom/unfiltered AND, on a robot with a
    LiDAR, /scan arrives: a check that passed with /scan not advertised at all
    sent SLAM and Nav2 onto a robot that could see nothing (walkthrough
    2026-10-16). One process lists and measures, so the whole check is bounded
    by its window plus one start-up.
    """
    res: Dict[str, Any] = {
        "ready": False,
        "ros_available": False,
        "status": "ok",
        "topics": {},
        "tf": [],
        "advertised_but_silent": [],
        "summary": "Checking bringup health...",
    }

    for key, topic, what, min_hz in list(BRINGUP_HEALTH_TOPICS) + list(extra_rows or []):
        if (key == "imu" and not has_imu) or (key == "scan" and not has_scan):
            # imu: NONE -- the board publishes no /imu/data, and that is correct; the same
            # for /scan on a robot with no LiDAR and no depth camera.
            why = ("no IMU on this robot (imu: NONE): not expected" if key == "imu"
                   else scan_why or "no LiDAR or depth camera on this robot: not expected")
            res["topics"][key] = {
                "topic": topic, "what": why,
                "min_hz": 0.0, "advertised": False, "hz": None, "ok": True, "fitted": False,
            }
            continue
        res["topics"][key] = {
            "topic": topic, "what": what, "min_hz": min_hz,
            "advertised": False, "hz": None, "ok": False,
        }

    # One process, every topic at once, one window: cheaper than a CLI per topic
    # and immune to the graph-lookup failure described above.
    spec = {e["topic"]: BRINGUP_HEALTH_TYPES[k]
            for k, e in res["topics"].items()
            if k in BRINGUP_HEALTH_TYPES and e.get("fitted", True)}
    # Ceiling, not a duration: the probe returns the moment every topic has rated.
    # 8 s covers the slow micro-ROS match.
    window = max(4.0, min(8.0, timeout + 4.0))
    cmd = ["bash", "-lc",
           f"{ros_setup_shell()} && python3 -c {shlex.quote(_HEALTH_PROBE_PY)} "
           f"{shlex.quote(json.dumps(spec))} {window} {HEALTH_SETTLE_S}"]
    try:
        out = subprocess.run(cmd, capture_output=True, text=True, timeout=window + LIST_TIMEOUT_S)
    except subprocess.TimeoutExpired:
        res["status"] = "error"
        res["summary"] = (f"Could not query ROS 2 graph: the probe did not answer within "
                          f"{window + LIST_TIMEOUT_S:.0f} s")
        return res
    except Exception as e:
        res["status"] = "error"
        res["summary"] = f"Could not query ROS 2 graph: {e}"
        return res
    lines = [l for l in (out.stdout or "").splitlines() if l.startswith("{")]
    try:
        probe = json.loads(lines[-1]) if lines else None
    except ValueError:
        probe = None
    if not isinstance(probe, dict) or not probe.get("graph"):
        res["status"] = "no_graph"
        tail = ((out.stderr or "").strip().splitlines() or [""])[-1][:200]
        res["summary"] = ("No ROS 2 graph reachable. Ensure micro-ROS agent and bringup are running."
                          + (f" ({tail})" if tail else ""))
        return res
    res["ros_available"] = True
    present = set(probe.get("present") or [])
    stamps = probe.get("stamps") or {}

    for key, entry in res["topics"].items():
        if not entry.get("fitted", True):
            continue
        entry["advertised"] = entry["topic"] in present
        hz = rate_from_stamps(stamps.get(entry["topic"], []))
        if hz is not None:
            entry["hz"] = round(hz, 1)
            entry["ok"] = hz >= entry["min_hz"]
        elif entry["advertised"]:
            res["advertised_but_silent"].append(entry["topic"])

    # Ready means the BOARD is publishing: /odom/unfiltered. The EKF publishes /odom at its own
    # rate with no input at all (prediction only), so "fused OR raw" read a stack whose board
    # had no agent session as ready -- /odom 33.5 Hz, /odom/unfiltered, /imu/data and /scan
    # silent (walkthrough 2026-10-06). And a robot with a LiDAR is not ready without its scan.
    topics = res["topics"]
    odom_ok = topics.get("odom_raw", {}).get("ok")
    scan = topics.get("scan", {})
    scan_ok = scan.get("ok") or not scan.get("fitted", True)
    res["ready"] = bool(odom_ok and scan_ok)
    if res["ready"]:
        res["summary"] = (f"Bringup healthy: odom fused={topics.get('odom', {}).get('ok')}, "
                          f"raw={odom_ok}, scan={'not fitted' if not scan.get('fitted', True) else scan_ok}")
    else:
        why = []
        for key in ("odom_raw", "scan"):
            e = topics.get(key, {})
            if e.get("ok") or not e.get("fitted", True):
                continue
            state = ("not advertised" if not e.get("advertised")
                     else "no messages" if e.get("hz") is None
                     else f"{e['hz']} Hz < {e['min_hz']} Hz")
            why.append(f"{e.get('topic')} {state}")
        res["summary"] = "Bringup NOT healthy: " + "; ".join(why)
    return res
