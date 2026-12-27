"""Linorobot2 Cockpit routes -- hardware tests, firmware, presets, one-click workflow, ROS 2 probes, maps.

Part of the main.py split: route handlers registered on the shared `app`
as an import side effect (main.py imports this module). Shared state and
helpers come from core.py. See core.py for the split's contract.
"""
import json
import math
import os
import queue
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
from typing import Optional
from fastapi import HTTPException, Query, Request
from fastapi.responses import FileResponse, Response, StreamingResponse
from core import (
    REPO_ROOT,
    actions,
    agent_runner,
    app,
    bringup_runner,
    build_base_install_cmd,
    build_ros2_install_cmd,
    build_sensor_install_cmd,
    expected_scan,
    fetch_prebuilt,
    get_active_params_path,
    get_controller,
    get_controller_name,
    get_ros_exec_cmd,
    hw_detect,
    hw_flash,
    hw_list_serial_ports,
    hw_resolve_artifact,
    hw_tool_status,
    json_body,
    load_params,
    mcu_identity,
    patcher,
    pio_present,
    regenerate_firmware_headers,
    refuse_sim_flash,
    release_agent_port,
    require_header,
    ros_setup_shell,
    text_field,
)
import robot_stack  # noqa: E402  (scripts/, via core's sys.path)
import map_preview  # noqa: E402


def _wifi_robot(params_path: str) -> bool:
    """Does the active robot put micro-ROS on Wi-Fi (an ESP32/ESP32-S3 on udp4)?"""
    try:
        import mcu_env
        tgt = mcu_env.load_yaml(params_path).get("base_controller") or {}
        return mcu_env.transport_is_wifi(tgt.get("transport"))
    except Exception:
        return False


@app.post("/api/hardware/test")
async def api_hardware_test(request: Request):
    data = await json_body(request)
    # The image boots base only (user, 2026-10-16): the tests are the tool's commands, opened
    # by the boot escape (routes_tool.py), never an env write that boots a test.
    firmware = str(data.get("firmware") or data.get("target") or "base")
    if firmware != "base":
        raise HTTPException(status_code=400, detail=(
            f"'{firmware}' is not an application: the firmware boots base, and the tests are the "
            "tool's commands -- open the tool on Hardware Tests (it restarts the board and "
            "catches its boot escape)."))
    port = data.get("port", "/dev/ttyACM0")
    baud = int(data.get("baud", 921600))
    action = data.get("action", "upload")
    # The Sensors tab fills cfg-mcu from the USB probe, which answers with a
    # BOARD ("gendrv" for a CP2102N). Flashing needs a PlatformIO env, and
    # asking for "gendrv" sent fetch_prebuilt after a release artifact that
    # does not exist -- firmware upload 404ed on the one ESP32 board this
    # project ships a reference design for.
    # Build and monitor too: the Sim MCU has no firmware to compile and no
    # serial port, and a build fell through to "pio run -e pico2".
    refuse_sim_flash(data.get("mcu_env"))
    mcu_env = mcu_identity.pio_env_for(data.get("mcu_env"), "pico2")

    if action in ("upload", "monitor"):
        try:
            if agent_runner.is_busy():
                agent_runner.kill()
        except Exception as e:
            print(f"[api_hardware_test] agent stop notice: {e}")
        try:
            release_agent_port(port=port)
        except Exception as e:
            print(f"[api_hardware_test] release_agent_port notice: {e}")

    # One image carries base and the tool, so there is no per-tool directory to point
    # at: `firmware` is always the project.
    firmware_dir = "firmware"
    require_header(regenerate_firmware_headers(mcu_env))
    params_path = get_active_params_path()

    if action == "build":
        # The published robot image deliberately ships no PlatformIO -- it
        # flashes the release artifact instead -- so Build on a stock install
        # ended in a bare `bash: line 1: pio: command not found` and exit 127,
        # which says nothing about why or what to do. Answer the question the
        # user is actually asking.
        if not pio_present():
            raise HTTPException(
                status_code=400,
                detail=("PlatformIO is not installed here, and this image does not ship "
                        "it: Build compiles from source, which a robot does not need. "
                        "Use Flash MCU — it fetches the release image for this board — "
                        "or run the build in the pio container: "
                        "`docker compose run --rm pio pio run -e %s`." % mcu_env))
        cmd = f"pio run -d {firmware_dir} -e {mcu_env}"
    elif action == "upload":
        # Build and flash stay separate: pio only compiles, esptool/picotool
        # writes. With PlatformIO on this machine the image is built first;
        # without it the release image for this env is fetched and flashed.
        # One image carries base and the tool (firmware tools.h): the tests are the
        # tool's commands, so there is no per-tool binary, and no toolchain needed on the
        # robot.
        flash_script = os.path.join(REPO_ROOT, "scripts", "flash_mcu.py")
        # The image must speak this stack's distro: micro-ROS is fixed at link time,
        # and `pico2` alone is the jazzy image -- on a lyrical stack the board
        # enumerated and never held a session. The pipeline always resolved this;
        # this button did not.
        try:
            flash_env = mcu_identity.env_for_distro(mcu_env, mcu_identity.image_distro())
        except ValueError as e:
            raise HTTPException(status_code=400, detail=str(e))
        if mcu_identity.env_family(flash_env) == "unoq" or not pio_present():
            # The UNO Q's image is Zephyr-built: never PlatformIO, always the release's.
            image = f"--prebuilt {fetch_prebuilt.profile_for_env(flash_env)}"
            fetch = f"python3 {os.path.join(REPO_ROOT, 'scripts', 'fetch_prebuilt.py')} {flash_env} && "
        else:
            image = f"--firmware-dir {firmware_dir} --env {flash_env} --build"
            fetch = ""
        if not re.match(r"^/dev/[A-Za-z0-9_.:/-]+$", str(port)) or ".." in str(port):
            raise HTTPException(status_code=400, detail=f"Invalid serial port: {port!r}")
        cmd = (
            f"{fetch}python3 {flash_script} {image} "
            f"--port {shlex.quote(str(port))} "
            f"--params {shlex.quote(params_path)} "
            "--firmware-name base --app base "
            f"--baud {int(baud)}"
        )
    elif action == "monitor" and not os.path.exists(port) and _wifi_robot(params_path):
        # A Wi-Fi robot off the USB cable: its console is syslog. The firmware tees a
        # tool's every line there, so this streams the board's syslog -- found by the
        # robot's name, not an address -- instead of a tty that is not here.
        cmd = (f"python3 -u {os.path.join(REPO_ROOT, 'scripts', 'wifi_boards.py')} monitor "
               f"{shlex.quote(params_path)}")
    elif action == "monitor":
        # NOT miniterm. It builds a Console() in its constructor, which calls
        # termios.tcgetattr() on stdin, and every command here runs on a PIPE --
        # so Monitor failed with `termios.error: (25, 'Inappropriate ioctl for
        # device')` every single time, and the diagnostic applications had no
        # way to show their output at all. scripts/serial_monitor.py reads the
        # port and writes lines to stdout, which is what the SSE runner
        # forwards.
        # The port is released by flash_mcu's /proc scan, not lsof: lsof did not return
        # inside the UNO Q's container, and Monitor hung before it read a byte.
        if not re.match(r"^/dev/[A-Za-z0-9_.:/-]+$", str(port)) or ".." in str(port):
            raise HTTPException(status_code=400, detail=f"Invalid serial port: {port!r}")
        release = ("import sys; sys.path.insert(0, %r); import flash_mcu; flash_mcu.release_serial_port(%r)"
                   % (os.path.join(REPO_ROOT, "scripts"), port))
        cmd = (
            f"echo {shlex.quote(f'=== [1/2] Releasing serial port {port} ===')} && "
            f"python3 -c {shlex.quote(release)} || true; "
            f"sleep 0.5; "
            f"echo {shlex.quote(f'=== [2/2] Streaming {port} @ {int(baud)} ===')} && "
            f"python3 -u {os.path.join(REPO_ROOT, 'scripts', 'serial_monitor.py')} "
            f"{shlex.quote(port)} {int(baud)}"
        )
    else:
        raise HTTPException(status_code=400, detail=f"Unknown action: {action}")

    return {"command": cmd, "handle": actions.prepare(cmd), "firmware": firmware, "port": port, "mcu_env": mcu_env}


# ==============================================================================
# Nav2 / EKF / SLAM Configuration & Presets (Single Source of Truth)
# ==============================================================================
@app.get("/api/presets")
def api_presets():
    return {"presets": patcher.PRESETS}


@app.post("/api/presets/apply")
async def api_presets_apply(request: Request):
    data = await json_body(request)
    preset_name = data.get("preset", "")
    if preset_name not in patcher.PRESETS:
        raise HTTPException(status_code=400, detail=f"Unknown preset '{preset_name}'")
    pinfo = patcher.PRESETS[preset_name]

    with open(get_active_params_path(), "r") as f:
        text = f.read()

    # 1. Nav2 patch
    nav2_out = patcher.patch_nav2_text(text, **patcher.nav2_kwargs(pinfo))
    # 2. EKF patch
    ekf_out = patcher.patch_ekf_text(
        nav2_out,
        base_type=pinfo["base"],
        frequency=pinfo["ekf_frequency"],
        fuse_vy=pinfo["fuse_vy"],
        fuse_imu_yaw=pinfo["fuse_imu_yaw"],
    )
    # 3. SLAM patch
    slam_out = patcher.patch_slam_text(
        ekf_out,
        resolution=pinfo["slam_resolution"],
        max_laser_range=pinfo["slam_max_range"],
    )

    with open(get_active_params_path(), "w") as f:
        f.write(slam_out)

    return {
        "status": "applied",
        "preset": preset_name,
        "label": pinfo["label"],
        "base": pinfo["base"],
    }


@app.get("/api/sensor_install_cmd")
@app.post("/api/sensor_install_cmd")
async def api_sensor_install_cmd(request: Request, sensor: str = "", distro: str = "lyrical", ws: str = ""):
    # The page POSTs {kind, key, skip_udev, udev_only}; a GET may name the sensor in the
    # query. No ROS sourcing or cd needed, so the handle is the command as-is. The browser
    # runs the handle instead of re-composing it.
    body = {}
    if request.method == "POST":
        try:
            body = await request.json()
        except Exception:
            body = {}
        if not isinstance(body, dict):
            body = {}
    key = str(body.get("key") or sensor or "")
    eff_distro = str(body.get("distro") or distro).strip()
    if eff_distro not in ("auto", "jazzy", "lyrical", "rolling"):
        raise HTTPException(status_code=400, detail=f"Unsupported ROS distro: {eff_distro!r}")
    result = build_sensor_install_cmd(key, distro=eff_distro, ws=ws,
                                      skip_udev=bool(body.get("skip_udev")),
                                      udev_only=bool(body.get("udev_only")))
    if result.get("command"):
        result["handle"] = actions.prepare(result["command"])
    return result


@app.get("/api/workspace/build_cmd")
def api_workspace_build_cmd(ws: str = REPO_ROOT, distro: str = "lyrical"):
    # colcon needs a sourced ROS, so the handle carries the sourcing the browser
    # used to prepend -- the page runs the handle verbatim, adding nothing.
    try:
        setup = ros_setup_shell(distro)
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=str(exc))
    base_cmd = build_base_install_cmd(ws, distro=distro)
    full = f"{setup}; {base_cmd}"
    return {"command": base_cmd, "handle": actions.prepare(full), "workspace": ws}


@app.get("/api/ros2/install_cmd")
def api_ros2_install_cmd(distro: str = "lyrical"):
    if distro not in ("jazzy", "lyrical", "rolling"):
        raise HTTPException(status_code=400, detail=f"Unsupported ROS distro: {distro!r}")
    ros2_cmd = build_ros2_install_cmd(distro)
    return {
        "distro": distro,
        "installed": True,
        "command": ros2_cmd,
        "handle": actions.prepare(ros2_cmd),
    }


# ==============================================================================
# Topic Monitor & LiDAR SSE APIs
# ==============================================================================
@app.get("/api/ros2/topics")
def api_ros2_topics(distro: str = "lyrical"):
    cmd = get_ros_exec_cmd("ros2 topic list -t", distro=distro)
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=10)
        lines = res.stdout.strip().splitlines()
        topics = []
        for line in lines:
            parts = line.split()
            if len(parts) >= 2:
                topics.append({"topic": parts[0], "type": parts[1].strip("[]")})
        return {"success": True, "topics": topics}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


_MSG_TYPE_RE = re.compile(r"^[A-Za-z0-9_]+/msg/[A-Za-z0-9_]+$")


def _type_arg(msg_type: str) -> str:
    """`--type` when the caller knows it: the Monitor's rows carry the type from the MCU's own
    list, and a helper that need not look the topic up cannot miss it. Eight helpers started at
    once (Measure all) each discover the graph afresh, and one reported /battery "gone" while
    echo showed it publishing (walkthrough, 2026-10-06)."""
    if not msg_type:
        return ""
    if not _MSG_TYPE_RE.match(msg_type):
        raise HTTPException(status_code=400, detail="type must look like pkg/msg/Name")
    return f" --type {msg_type}"


def _topic_stream_cmd(topic: str, mode: str, distro: str, extra: str = "") -> list:
    script = os.path.join(REPO_ROOT, "scripts", "topic_stream.py")
    return get_ros_exec_cmd(
        f"python3 -u {shlex.quote(script)} --topic {shlex.quote(topic)} --mode {mode} {extra}"
        if topic else f"python3 -u {shlex.quote(script)} --mode {mode} {extra}",
        distro=distro)


@app.get("/api/ros2/mcu_topics")
def api_ros2_mcu_topics(distro: str = "lyrical"):
    """The MCU's view: the topics its node (`<robot>_base_node`) publishes or subscribes to.
    The Topic monitor shows only these (user, 2026-10-06); an absent device has none."""
    cmd = _topic_stream_cmd("", "mcu", distro, "--wait 4")
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=25)
    except subprocess.TimeoutExpired:
        raise HTTPException(status_code=504, detail="the ROS graph did not answer in 25 s")
    for line in reversed(res.stdout.splitlines()):
        try:
            out = json.loads(line)
        except ValueError:
            continue
        if out.get("event") == "topics":
            return {"success": True, "topics": out["topics"]}
    raise HTTPException(status_code=500, detail=(res.stdout + res.stderr).strip()[-400:] or "no answer")


@app.get("/api/ros2/hz_single")
def api_ros2_hz_single(topic: str, distro: str = "lyrical", secs: float = 6.0, type: str = ""):
    """One topic's rate over `secs` (3-20 s: a 1 Hz topic needs several to average).

    Measured by scripts/topic_stream.py's rclpy subscription, not `ros2 topic hz`,
    which cannot see the micro-ROS publishers under the cockpit's Fast DDS profile
    (runners.check_bringup_health). `hz` is 0.0 for a silent topic; `advertised`
    says whether it was in the graph at all."""
    secs = max(3.0, min(float(secs), 20.0))
    cmd = _topic_stream_cmd(topic, "once", distro, f"--secs {secs} --wait 3" + _type_arg(type))
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=secs + 20)
    except subprocess.TimeoutExpired:
        raise HTTPException(status_code=504, detail=f"{topic}: no answer in {secs + 20:.0f} s")
    for line in reversed(res.stdout.splitlines()):
        try:
            out = json.loads(line)
        except ValueError:
            continue
        if out.get("event") == "result":
            return {"success": True, **out}
    raise HTTPException(status_code=500, detail=(res.stdout + res.stderr).strip()[-400:] or "no result")


@app.get("/api/ros2/stream")
def api_ros2_stream(topic: str, mode: str = "hz", distro: str = "lyrical", max_hz: float = 5.0,
                    type: str = ""):
    """SSE: a topic's live rate (`hz`, once a second) or its messages (`echo`).

    Imported from the Robot Config Engine's topic viewer, on scripts/topic_stream.py
    rather than the ros2 CLI (see api_ros2_hz_single). Each JSON line is relayed as
    the event it names; the process ends with the stream."""
    if mode not in ("hz", "echo"):
        raise HTTPException(status_code=400, detail="mode must be hz or echo")
    cmd = _topic_stream_cmd(topic, mode, distro, f"--max-hz {max(0.2, min(float(max_hz), 50.0))}" + _type_arg(type))

    def event_generator():
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        try:
            for line in iter(proc.stdout.readline, ""):
                line = line.strip()
                if not line:
                    continue
                try:
                    payload = json.loads(line)
                    evt = payload.get("event", "status")
                except (ValueError, AttributeError):
                    payload = {"event": "status", "level": "info", "message": line}
                    evt = "status"
                yield f"event: {evt}\ndata: {json.dumps(payload)}\n\n"
            rc = proc.wait()
            yield f"event: status\ndata: {json.dumps({'level': 'error' if rc else 'info', 'message': f'{topic}: stream ended (exit {rc})'})}\n\n"
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()

    return StreamingResponse(event_generator(), media_type="text/event-stream")


@app.get("/api/lidar_stream")
def api_lidar_stream(distro: str = "lyrical", topic: str = "/scan", max_points: int = 360):
    """
    SSE feed of LaserScan messages for the canvas viewer.

    scripts/scan_stream.py emits one JSON object per line; each is relayed as a
    named `scan` event (plus `status` events for "no publisher yet"), which is
    what the browser listens for. Echoing `--csv` here produced unnamed events
    carrying field-less CSV, so the viewer never drew anything.
    """
    script = os.path.join(REPO_ROOT, "scripts", "scan_stream.py")
    cmd = get_ros_exec_cmd(
        f"python3 -u {shlex.quote(script)} --topic {shlex.quote(topic)} --max-points {int(max_points)}",
        distro=distro,
    )

    def event_generator():
        proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
        try:
            for line in iter(proc.stdout.readline, ""):
                line = line.strip()
                if not line:
                    continue
                try:
                    payload = json.loads(line)
                    evt = payload.get("event", "scan")
                except (ValueError, AttributeError):
                    # Anything the ROS setup shell prints on the way up is not
                    # JSON; surface it as status rather than dropping it.
                    payload = {"event": "status", "level": "info", "message": line}
                    evt = "status"
                yield f"event: {evt}\ndata: {json.dumps(payload)}\n\n"
            rc = proc.wait()
            yield f"event: status\ndata: {json.dumps({'level': 'error' if rc else 'info', 'message': f'scan stream ended (exit {rc})'})}\n\n"
        finally:
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()

    return StreamingResponse(event_generator(), media_type="text/event-stream")


# ------------------------------------------------------------------------------
# Firmware Detection & Native Flashing Engine (robot-computer side)
#
# The host workstation compiles the binary (pio run) and never opens /dev; this
# machine owns the serial bus and writes it with esptool / picotool. Build and
# flash are always separate steps -- no PlatformIO uploader is ever invoked.
# Flashing is never routed through the browser: WebSerial is the debug monitor only.
# ------------------------------------------------------------------------------
@app.get("/api/firmware/tools")
def api_firmware_tools():
    """Which flashing tools this machine can actually run, and what is plugged in."""
    return {"status": "ok", "tools": hw_tool_status(), "ports": hw_list_serial_ports()}


@app.get("/api/firmware/detect")
@app.post("/api/firmware/detect")
async def api_firmware_detect(request: Request):
    """
    Identify the attached MCU via `esptool chip_id` / `picotool info`.

    micro_ros_agent is stopped for the probe and resumed afterwards, because it
    holds the tty open for as long as it runs.
    """
    if request.method == "POST":
        try:
            data = await json_body(request)
        except Exception:
            data = {}
    else:
        data = dict(request.query_params)

    params = load_params()
    ctrl = get_controller(params)
    port = text_field(data, "port") or None
    family = data.get("family", "auto")
    baud = int(data.get("baud") or 115200)
    force = str(data.get("force", "")).lower() in ("1", "true", "yes")
    mode = data.get("mode") or ctrl.get("transport", "serial")
    udp_port = int(data.get("udp_port") or ctrl.get("udp_port", 8888))

    return hw_detect(
        port=port, family=family, baud=baud, force=force,
        agent_runner=agent_runner, mode=mode, udp_port=udp_port,
    )


def _flash_target(name: str, distro: Optional[str] = None):
    """(env, distro) a flash writes: the board's env for the stack's ROS 2 distro.

    micro-ROS is fixed at link time, so `pico2` (or `unoq`) alone is the jazzy image -- on a
    lyrical stack the board enumerated and never held a session. The same rule as Flash on
    Hardware Tests (/api/hardware/test) and the pipeline."""
    distro = distro if distro in ("jazzy", "lyrical", "rolling") else mcu_identity.image_distro()
    env = mcu_identity.pio_env_for(name, "pico2")
    try:
        return mcu_identity.env_for_distro(env, distro), distro
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.get("/api/firmware/artifact")
def api_firmware_artifact(firmware_dir: str = "firmware", env: Optional[str] = None,
                          distro: Optional[str] = None):
    """Locate the binary for this environment: a local build, else the prebuilt release image."""
    params = load_params()
    flash_env, d = _flash_target(env or get_controller_name(params, "pico2"), distro)
    return hw_resolve_artifact(firmware_dir, flash_env, d)


@app.post("/api/firmware/flash")
async def api_firmware_flash(request: Request):
    """
    Flash the firmware natively, streaming tool output as SSE.

    Stops micro_ros_agent before touching the bus and restarts it afterwards in
    the same execution mode it was running in.
    """
    try:
        data = await json_body(request)
    except Exception:
        data = {}

    params = load_params()
    ctrl = get_controller(params)
    firmware_dir = data.get("firmware_dir") or "firmware"
    refuse_sim_flash(text_field(data, "env") or get_controller_name(params, "pico2"))
    # Wi-Fi transport selected: the Wi-Fi keys come before any flash (the first flash is
    # what gives the board its network). The same refusal as the pipeline and flash_mcu.
    import mcu_env
    if mcu_env.wifi_keys_missing(get_active_params_path()):
        raise HTTPException(status_code=400, detail=mcu_env.WIFI_KEYS_MISSING)
    env, distro = _flash_target(text_field(data, "env") or get_controller_name(params, "pico2"),
                                text_field(data, "distro"))
    params_path = get_active_params_path()
    port = text_field(data, "port") or ctrl.get("serial_port", "/dev/ttyUSB0")
    baud = int(data.get("baud") or ctrl.get("upload_baudrate") or 921600)
    chip = data.get("chip") or "auto"
    erase = bool(data.get("erase"))
    resume_agent = data.get("resume_agent", True)
    mode = data.get("mode") or ctrl.get("transport", "serial")
    udp_port = int(data.get("udp_port") or ctrl.get("udp_port", 8888))
    timeout = int(data.get("timeout") or 300)

    def event_generator():
        q = queue.Queue(maxsize=2000)
        done = {}

        def emit(line):
            try:
                q.put_nowait(line)
            except queue.Full:
                pass

        def worker():
            try:
                done["result"] = hw_flash(
                    firmware_dir=firmware_dir, env=env, port=port, baud=baud,
                    chip=chip, erase=erase, agent_runner=agent_runner, mode=mode,
                    udp_port=udp_port, resume_agent=resume_agent, emit=emit,
                    timeout=timeout, distro=distro, params_path=params_path,
                )
            except Exception as exc:
                done["result"] = {"status": "error", "ok": False,
                                  "error": f"{type(exc).__name__}: {exc}"}
                emit(f"[error] {type(exc).__name__}: {exc}")
            finally:
                done["finished"] = True

        threading.Thread(target=worker, daemon=True).start()

        while not done.get("finished") or not q.empty():
            try:
                line = q.get(timeout=1.0)
                yield f"event: output\ndata: {json.dumps({'line': line})}\n\n"
            except queue.Empty:
                yield ": ping\n\n"

        result = done.get("result") or {"status": "error", "ok": False,
                                        "error": "flash worker produced no result"}
        # The log was already streamed line by line; resending it would double it.
        summary = {k: v for k, v in result.items() if k != "log"}
        yield f"event: done\ndata: {json.dumps(summary)}\n\n"

    return StreamingResponse(event_generator(), media_type="text/event-stream")


@app.post("/api/firmware/generate")
def trigger_firmware_generation(controller: Optional[str] = None):
    gen_script = os.path.join(REPO_ROOT, "scripts", "gen_firmware_header.py")
    cmd = [sys.executable, gen_script]
    if controller:
        cmd.extend(["--controller", controller])
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise HTTPException(status_code=500, detail=res.stderr)
    return {"success": True, "output": res.stdout}


@app.post("/api/workflow/one-click")
def trigger_one_click_workflow(controller: Optional[str] = None, explore_sec: int = 15, no_nav2: bool = False, distro: Optional[str] = None, mode: Optional[str] = None, flash_firmware: bool = False, auto_update: bool = True, firmware: str = "auto", explore: bool = True, world: Optional[str] = None, world_map: Optional[str] = None):
    params = load_params()
    selected_controller = controller or get_controller_name(params, "gendrv")
    pipeline_script = os.path.join(REPO_ROOT, "scripts", "one_click_pipeline.py")

    d_str = distro
    if not d_str:
        if os.path.exists("/opt/ros/lyrical"):
            d_str = "lyrical"
        elif os.path.exists("/opt/ros/rolling"):
            d_str = "rolling"
        elif os.path.exists("/opt/ros/jazzy"):
            d_str = "jazzy"
        else:
            d_str = os.environ.get("ROS_DISTRO", "lyrical")

    cmd = [
        sys.executable, pipeline_script,
        "--controller", selected_controller,
        "--explore-sec", str(explore_sec),
        "--distro", d_str,
    ]
    if (mode or "").lower() == "real":
        world = None
        world_map = None
    if not explore:
        cmd.append("--no-explore")
    if world:
        cmd.extend(["--world", world])
    if world_map:
        cmd.extend(["--world-map", world_map])
    if no_nav2:
        cmd.append("--no-nav2")
    if firmware in ("build", "prebuilt"):
        cmd.extend(["--firmware", firmware])
    # Two different questions, and the UI asks both.
    #   flash_firmware  force a write even over an up_to_date board.
    #   auto_update     (default on) write when the probe says the board is stale.
    # Only the negative is passed: the pipeline's own default is on, so a caller
    # that predates this parameter keeps the pipeline default rather than
    # silently pinning the old protective behaviour.
    if flash_firmware:
        cmd.append("--flash")
    if not auto_update:
        cmd.append("--no-auto-update")
    if mode:
        cmd.extend(["--mode", mode])
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0:
        raise HTTPException(status_code=500, detail=res.stderr or res.stdout)
    return {
        "success": True,
        "controller": selected_controller,
        "output": res.stdout,
    }


def maps_dir() -> str:
    """Where saved maps live: cockpit_paths.maps_dir(), the one place every saver writes."""
    import cockpit_paths
    return cockpit_paths.maps_dir()


# A saved map's name: the file stem under maps/, never a path.
MAP_NAME_RE = r"^[A-Za-z0-9_-]{1,64}$"


def saved_map_names():
    d = maps_dir()
    if not os.path.isdir(d):
        return []
    return sorted(f[:-5] for f in os.listdir(d)
                  if f.endswith(".yaml") and re.match(MAP_NAME_RE, f[:-5]))



@app.get("/api/workflow/one-click/stream")
def stream_one_click_workflow(
        controller: Optional[str] = None,
        # The mapping spin's length, used only when Nav2 is skipped; the pipeline sleeps for
        # it, so a negative value crashed the run half-way (time.sleep(-1)).
        explore_sec: int = Query(15, ge=5, le=120),
        no_nav2: bool = False, distro: Optional[str] = None, mode: Optional[str] = "sim",
        flash_firmware: bool = False, auto_update: bool = True, firmware: str = "auto",
        robot: Optional[str] = None, explore: bool = True, world: Optional[str] = None,
        world_map: Optional[str] = None, skip_bringup_check: bool = False, test_acc: bool = False,
        goal_x: Optional[float] = Query(None, ge=-50.0, le=50.0),
        goal_y: Optional[float] = Query(None, ge=-50.0, le=50.0),
        # The Run options (Operations > Run options): each one a pipeline flag, sent only
        # when the page has a value, so an empty field keeps the pipeline's own default.
        topics_only: bool = False, no_drive_test: bool = False,
        saved_map: Optional[str] = Query(None, pattern=MAP_NAME_RE),
        map_output: Optional[str] = Query(None, pattern=MAP_NAME_RE),
        explore_timeout: Optional[int] = Query(None, ge=60, le=3600),
        explore_min_area: Optional[float] = Query(None, ge=0.0, le=2000.0),
        explore_beyond_room: bool = False,
        goal_round_trips: Optional[int] = Query(None, ge=0, le=50),
        require_goal: bool = False,
        goal_tolerance: Optional[float] = Query(None, ge=0.05, le=1.0),
        home_yaw_tolerance_deg: Optional[float] = Query(None, ge=1.0, le=180.0),
        clearance: Optional[float] = Query(None, ge=0.0, le=2.0),
        inch: bool = True,
        inch_max: Optional[float] = Query(None, ge=0.1, le=2.0),
        test_acc_clearance: Optional[float] = Query(None, ge=0.6, le=3.0),
        # Attach instead of start: a page that reloaded (or a second tab) watches the
        # run that is going or went, replayed from its first line. Nothing is started.
        attach: bool = False):
    if attach:
        with _ONE_CLICK_LOCK:
            state = _ONE_CLICK.get("state")
            if state not in ("running", "finished"):
                raise HTTPException(status_code=409, detail="No 1-Click run to attach to.")
            meta = {"robot": _ONE_CLICK.get("robot"), "controller": _ONE_CLICK.get("controller"),
                    "state": state, "exit_code": _ONE_CLICK.get("exit_code"),
                    "verdict": _ONE_CLICK.get("verdict")}
        return StreamingResponse(_one_click_attach_sse(meta), media_type="text/event-stream")

    params = load_params()
    selected_controller = controller or get_controller_name(params, "pico2")
    pipeline_script = os.path.join(REPO_ROOT, "scripts", "one_click_pipeline.py")
    m_str = mode or "sim"
    if m_str.lower() == "real":
        world = None
        world_map = None

    d_str = distro
    if not d_str:
        if os.path.exists("/opt/ros/lyrical"):
            d_str = "lyrical"
        elif os.path.exists("/opt/ros/rolling"):
            d_str = "rolling"
        elif os.path.exists("/opt/ros/jazzy"):
            d_str = "jazzy"
        else:
            d_str = os.environ.get("ROS_DISTRO", "lyrical")

    cmd = [
        sys.executable, "-u", pipeline_script,
        "--controller", selected_controller,
        "--explore-sec", str(explore_sec),
        "--mode", m_str,
        "--distro", d_str,
    ]
    map_path = None
    if saved_map:
        # Only a map this cockpit lists: a name, never a path (the pattern forbids slashes).
        if saved_map not in saved_map_names():
            raise HTTPException(status_code=400, detail=f"saved_map: no map named '{saved_map}' in maps/")
        map_path = os.path.join(maps_dir(), saved_map + ".yaml")
        # On a saved map the robot localises with AMCL from the map's origin: frontier
        # exploration would map again, and test_acc needs the SLAM map it runs on.
        explore = False
        test_acc = False
    if robot:
        cmd.extend(["--robot", robot])
    # Always said: the pipeline's own default turns exploration off when --require-goal is
    # given, and the page's tick box is what the user sees.
    cmd.append("--explore" if explore else "--no-explore")
    if world:
        cmd.extend(["--world", world])
    if world_map:
        cmd.extend(["--world-map", world_map])
    if no_nav2:
        cmd.append("--no-nav2")
    if firmware in ("build", "prebuilt"):
        cmd.extend(["--firmware", firmware])
    if flash_firmware:
        cmd.append("--flash")
    if not auto_update:
        cmd.append("--no-auto-update")
    # A real robot: its bench bring-up gates the run (one_click_pipeline refuses until the
    # Bring-up checklist is complete); the page asks before it passes the override.
    if skip_bringup_check:
        cmd.append("--skip-bringup-check")
    if test_acc:
        cmd.append("--test-acc")
    # The sim world's goal is (3.0, 0.0) behind its wall; a real room has its own.
    for flag, v in (("--goal-x", goal_x), ("--goal-y", goal_y)):
        if v is not None:
            cmd.extend([flag, f"{float(v):.3f}"])
    if topics_only:
        cmd.append("--topics-only")
    if no_drive_test:
        cmd.append("--no-drive-test")
    if map_path:
        cmd.extend(["--map", map_path])
    if map_output:
        cmd.extend(["--map-output", os.path.join(maps_dir(), map_output)])
    if explore_timeout is not None:
        cmd.extend(["--explore-timeout", str(int(explore_timeout))])
    if explore_min_area is not None:
        cmd.extend(["--explore-min-area", f"{float(explore_min_area):g}"])
    if explore_beyond_room:
        cmd.append("--explore-beyond-room")
    if goal_round_trips is not None:
        cmd.extend(["--goal-round-trips", str(int(goal_round_trips))])
    if require_goal:
        cmd.append("--require-goal")
    if goal_tolerance is not None:
        cmd.extend(["--goal-tolerance", f"{float(goal_tolerance):g}"])
    if home_yaw_tolerance_deg is not None:
        # The page asks in degrees; the pipeline takes radians.
        cmd.extend(["--home-yaw-tolerance", f"{math.radians(float(home_yaw_tolerance_deg)):.4f}"])
    if clearance is not None:
        cmd.extend(["--clearance", f"{float(clearance):g}"])
    if not inch:
        cmd.append("--no-inch")
    if inch_max is not None:
        cmd.extend(["--inch-max", f"{float(inch_max):g}"])
    if test_acc_clearance is not None:
        cmd.extend(["--test-acc-clearance", f"{float(test_acc_clearance):g}"])

    # Reserve the run NOW, before the response streams: two requests a moment apart (a
    # double click, the header's Start and the card's) both found nothing running while
    # the first one's pipeline was still being started, and two pipelines drove one robot.
    refusal = one_click_refusal()
    if refusal:
        raise HTTPException(status_code=409, detail=refusal)
    scope = "topics_only" if (topics_only and no_drive_test) else ("topics_drive" if topics_only else "full")
    with _ONE_CLICK_LOCK:
        if _one_click_busy():
            raise HTTPException(status_code=409, detail="A 1-Click run is already in progress: Abort it first.")
        _ONE_CLICK["reserved_at"] = time.monotonic()
        # The new run's record replaces the last one's: its own log and its own verdict,
        # so a page attaching late replays THIS run and rebuilds ITS verdict.
        _ONE_CLICK.update(state="starting", exit_code=None, lines=[], seq=0, dropped=0,
                          started_at=time.time(), finished_at=None,
                          robot=robot, controller=selected_controller,
                          verdict={"scope": scope, "savedMap": saved_map or "",
                                   "noNav2": bool(no_nav2), "explore": bool(explore),
                                   "requireGoal": bool(require_goal),
                                   "noDriveTest": bool(no_drive_test)})

    def event_generator():
        # The run belongs to the server from here on, not to this stream: these lines
        # open its log, the pipeline starts in its own session, and a reader thread
        # drains it into the run's buffer whether or not a browser is reading. A tab
        # that closes, refreshes or drops its link takes only its copy of the output
        # with it -- the mission goes on, and Stopping is explicit
        # (POST /api/workflow/one-click/stop). (pi5 walkthrough, 2026-12-21: killing
        # the orphaned browser that started a run stopped a real robot mid-mission,
        # exit 130 -- the old design stopped the run on disconnect because a client
        # that stops reading would block it on a full pipe.)
        # A bringup started from the Bringup tab is this backend's own child, and
        # the pipeline cannot see it (robot_stack records only what a 1-Click run
        # left). Started over one, the run brought up a second stack beside it:
        # two micro-ROS agents fighting for the serial port, two rosbridges for
        # 9090, and the run gone within a minute (browser, 2026-10-04). 1-Click
        # replaces what is running, so it replaces this too -- and says so.
        if bringup_runner.is_busy():
            bringup_runner.kill()
            _one_click_append("> Stopped the bringup started from the Bringup tab: 1-Click starts its own, "
                              "and two would fight over the board and the rosbridge port.")
        start_line = (f">>> Starting One-Click Pipeline on robot: {robot or '<resolved from controller>'}, "
                      f"controller: {selected_controller} "
                      f"(distro: {d_str}, mode: {m_str}, explore: {'on' if explore else 'off'}"
                      + (f", world: {world}" if world else "")
                      + f", auto-update: {'on' if auto_update else 'off'})")
        _one_click_append(start_line)
        # Every option the run was given, as the pipeline receives it.
        _one_click_append(">>> Options: " + " ".join(shlex.quote(x) for x in cmd[3:]))
        _one_click_spawn(cmd)
        yield from _one_click_sse(0)

    return StreamingResponse(event_generator(), media_type="text/event-stream")


# The 1-Click run the SERVER owns. The stream that started it only watches: the
# pipeline is a child of this process in its own session, its output is drained
# into the buffer below whether or not a browser is reading, and nothing about a
# client's departure touches the run (pi5 walkthrough, 2026-12-21: the orphaned
# browser of a previous session died and took a moving robot's mission with it,
# exit 130). Stopping is explicit -- POST /api/workflow/one-click/stop -- and a
# reloaded page re-attaches with ?attach=true, replaying the run from its first
# line. The record outlives the run until the next start, so a page that reloads
# after a mission still sees how it ended.
_ONE_CLICK = {
    "proc": None,             # the pipeline process (its own session), while it lives
    "reserved_at": None,      # a start accepted but not yet spawned (time.monotonic)
    "state": "idle",          # idle | starting | running | finished
    "exit_code": None,        # the finished run's exit code (130: interrupted)
    "lines": [],              # the run's output, oldest first (capped at _ONE_CLICK_BUFFER)
    "seq": 0,                 # lines appended in total; a tailer sends from its position on
    "dropped": 0,             # lines the cap dropped from the front
    "started_at": None,
    "finished_at": None,
    "robot": None,
    "controller": None,
    "verdict": None,          # the run's options, for a late page to rebuild the verdict
}
_ONE_CLICK_LOCK = threading.Lock()
# Notified on every appended line and on the run's end, so a tailer waits on the run
# itself instead of polling it.
_ONE_CLICK_COND = threading.Condition(_ONE_CLICK_LOCK)
# A reservation whose stream never began (the client went away before the first byte) must
# not hold the slot for ever; a real start replaces it with the process within a second.
_RESERVE_S = 30.0
# The buffer's cap: a chatty flash log must not grow the server's memory without end.
# A tailer that falls this far behind joins from the oldest line it can get.
_ONE_CLICK_BUFFER = 20000


def _one_click_append(line: str):
    """One line of the run's log, for every tailer that has not read it yet."""
    with _ONE_CLICK_COND:
        _ONE_CLICK["lines"].append(line)
        _ONE_CLICK["seq"] += 1
        if len(_ONE_CLICK["lines"]) > _ONE_CLICK_BUFFER:
            del _ONE_CLICK["lines"][0]
            _ONE_CLICK["dropped"] += 1
        _ONE_CLICK_COND.notify_all()


def _one_click_spawn(cmd):
    """Start the pipeline and drain it in the background: its output lands in the run's
    buffer whether or not a browser is watching, so a disconnect can never block the run
    on a full pipe -- the old design's reason to stop a run whose stream went away."""
    # Its own process group, so Stop can signal the run and everything it
    # started in that group -- and nothing else.
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            bufsize=1, start_new_session=True)
    with _ONE_CLICK_LOCK:
        _ONE_CLICK["proc"] = proc
        _ONE_CLICK["state"] = "running"
        _ONE_CLICK["reserved_at"] = None
        _ONE_CLICK_COND.notify_all()

    def drain():
        try:
            for line in iter(proc.stdout.readline, ""):
                if not line:
                    break
                _one_click_append(line.rstrip("\n"))
        finally:
            rc = proc.wait()
            with _ONE_CLICK_COND:
                # Only this run's drain ends the record: a start that replaced this
                # process owns the record now.
                if _ONE_CLICK.get("proc") is proc:
                    _ONE_CLICK["exit_code"] = rc
                    _ONE_CLICK["state"] = "finished"
                    _ONE_CLICK["finished_at"] = time.time()
                _ONE_CLICK_COND.notify_all()

    threading.Thread(target=drain, daemon=True, name="one-click-drain").start()
    return proc


def _one_click_sse(from_seq: int = 0):
    """The run's output as SSE frames from line `from_seq` on, then its verdict.

    A client that goes away here takes its copy of the stream with it and nothing
    else: the run and its buffer are the server's. `done` carries the exit code,
    so a reloaded page rebuilds the badge and the verdict from the replay."""
    pos = from_seq
    while True:
        with _ONE_CLICK_LOCK:
            base = _ONE_CLICK["dropped"]
            chunk = list(_ONE_CLICK["lines"][max(pos - base, 0):])
            if chunk:
                pos += len(chunk)
            finished = _ONE_CLICK["state"] == "finished"
            exit_code = _ONE_CLICK["exit_code"]
        for line in chunk:
            yield f"event: output\ndata: {json.dumps({'line': line})}\n\n"
        if chunk:
            continue
        if finished:
            yield f"event: done\ndata: {json.dumps({'exit_code': exit_code})}\n\n"
            return
        with _ONE_CLICK_COND:
            # A short wait: a line or the end wakes it at once; the timeout only keeps
            # a silent run's stream alive for a proxy that watches for bytes.
            _ONE_CLICK_COND.wait(timeout=0.5)
        yield ": ping\n\n"


def _one_click_attach_sse(meta: dict):
    """Where the run stands for a page attaching late, then its whole log: the meta
    event names the run's robot and options, so the page can decide whether this is
    its run and rebuild the verdict when the replay ends."""
    yield f"event: meta\ndata: {json.dumps(meta)}\n\n"
    yield from _one_click_sse(0)


def _one_click_running() -> bool:
    proc = _ONE_CLICK.get("proc")
    return proc is not None and proc.poll() is None


def _one_click_busy() -> bool:
    """A run is going, or one has been accepted and is starting. Call under _ONE_CLICK_LOCK."""
    if _one_click_running():
        return True
    at = _ONE_CLICK.get("reserved_at")
    return at is not None and time.monotonic() - at < _RESERVE_S


def one_click_busy() -> bool:
    """For the other routes (the tool): is a 1-Click run going or starting?"""
    with _ONE_CLICK_LOCK:
        return _one_click_busy()


@app.get("/api/workflow/one-click/status")
def one_click_status():
    """Where the 1-Click run stands -- for a page that reloaded: the run is the server's,
    so its state outlives the tab that started it. `lines` is how much of its log the
    server still holds for a re-attaching page."""
    with _ONE_CLICK_LOCK:
        proc = _ONE_CLICK.get("proc")
        running = proc is not None and proc.poll() is None
        at = _ONE_CLICK.get("reserved_at")
        return {
            "busy": running or (at is not None and time.monotonic() - at < _RESERVE_S),
            "running": running,
            "state": _ONE_CLICK.get("state", "idle"),
            "exit_code": _ONE_CLICK.get("exit_code"),
            "started_at": _ONE_CLICK.get("started_at"),
            "finished_at": _ONE_CLICK.get("finished_at"),
            "lines": _ONE_CLICK.get("seq", 0),
            "robot": _ONE_CLICK.get("robot"),
            "controller": _ONE_CLICK.get("controller"),
        }


def one_click_refusal():
    """Why a 1-Click cannot start now, in words for the page; None when it can. The tool holds
    the board out of micro-ROS (and may be driving a wheel): a run started over it would flash
    or bring up a board that is not listening."""
    import tool_session
    held = tool_session.REGISTRY.open_robots()
    if held:
        return (f"The tool is open ({', '.join(held)}): press Back to robot first "
                "(the 1-Click needs the robot running).")
    return None


def _stop_one_click(grace_s: float = 20.0) -> dict:
    """Interrupt the run, then stop whatever stack it left recorded.

    SIGINT first: the pipeline's try/finally then stops the launches it started
    (they run in their own sessions, so a signal to this group alone would miss
    them). SIGTERM would skip that cleanup, so it is only the fallback."""
    proc, signalled = _ONE_CLICK.get("proc"), False
    if proc is not None and proc.poll() is None:
        signalled = True
        for sig, wait_s in ((signal.SIGINT, grace_s), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(proc.pid, sig)
            except ProcessLookupError:
                break
            try:
                proc.wait(timeout=wait_s)
                break
            except subprocess.TimeoutExpired:
                continue
    try:
        stack = robot_stack.stop(None)
    except Exception as exc:
        stack = [f"error: {exc}"]
    return {"pipeline_stopped": signalled, "stack_stopped": stack}


@app.post("/api/workflow/one-click/stop")
def stop_one_click_workflow():
    return {"status": "ok", **_stop_one_click()}


# The audit's budget. verify_topics.py collects for --timeout, then measures a short topic
# once more (--retries) for as long again, after ~2 s of rclpy start-up: 10 + 10 + 2 is past
# the 20 s this route used to allow, so every audit with a topic to report died as a 500
# and the page said "no topics" (mc200-yahboom, 2026-10-18). The deadline sits past it.
VERIFY_TIMEOUT_S = 10.0
VERIFY_RETRIES = 1
VERIFY_DEADLINE_S = VERIFY_TIMEOUT_S * (1 + VERIFY_RETRIES) + 15.0


@app.get("/api/topics/verify")
def api_verify_topics(no_scan: bool = False, distro: str = ""):
    distro = (distro or "").strip() or os.environ.get("ROS_DISTRO", "lyrical")
    verify_script = os.path.join(REPO_ROOT, "scripts", "verify_topics.py")
    # /scan only where bringup health expects one (runners.expected_scan): a bare ESP32 in Sim
    # mode has no scan source, and the audit drew a red /scan beside a healthy bringup (2026-10-19).
    if not no_scan:
        no_scan = not expected_scan(get_controller(load_params() or {}))[0]
    flag = " --no-scan" if no_scan else ""
    cmd = get_ros_exec_cmd(f"python3 {verify_script} --json --timeout {VERIFY_TIMEOUT_S:g} "
                           f"--retries {VERIFY_RETRIES}{flag}", distro=distro)
    try:
        res = subprocess.run(cmd, capture_output=True, text=True, timeout=VERIFY_DEADLINE_S)
        parsed = None
        for line in reversed(res.stdout.splitlines()):
            line = line.strip()
            if line.startswith("{") and line.endswith("}"):
                try:
                    parsed = json.loads(line)
                    break
                except Exception:
                    pass
        return {
            "success": res.returncode == 0,
            "exit_code": res.returncode,
            "data": parsed,
            "raw": res.stdout or res.stderr,
        }
    except subprocess.TimeoutExpired:
        # Said as a result, not a 500: the page read a 500 as "no topics -- is the stack
        # running?" while the stack ran and one topic was merely short.
        return {"success": False, "exit_code": None, "data": None,
                "raw": f"[audit] verify_topics.py did not finish in {VERIFY_DEADLINE_S:g} s"}
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/api/maps")
def list_maps():
    d = maps_dir()
    if not os.path.isdir(d):
        return {"maps": [], "maps_dir": d}
    files = os.listdir(d)
    map_list = []
    for f in files:
        if f.endswith(".yaml"):
            base = f[:-5]
            map_list.append({
                "name": base,
                "yaml": f,
                "image": f"{base}.pgm" if f"{base}.pgm" in files else None,
            })
    # maps_dir is part of the contract: Nav2's map_server takes a filesystem
    # path (map:=/abs/path.yaml), not a URL, so the caller cannot build the
    # argument from the file names alone.
    return {"maps": map_list, "maps_dir": d}


def _map_path(filename: str) -> str:
    if os.path.basename(filename) != filename or filename in ("", ".", ".."):
        raise HTTPException(status_code=400, detail="Bad map file name")
    return os.path.join(maps_dir(), filename)


@app.get("/api/maps/{filename}/preview")
def get_map_preview(filename: str, size: int = Query(512, ge=16, le=4096)):
    """The map's .pgm as a PNG thumbnail: no browser decodes PGM, so the gallery's
    <img> pointed at the .pgm was a broken image on every saved map."""
    file_path = _map_path(filename)
    if not filename.endswith(".pgm") or not os.path.isfile(file_path):
        raise HTTPException(status_code=404, detail="Map image not found")
    try:
        with open(file_path, "rb") as fh:
            png = map_preview.pgm_to_png(fh.read(), max_side=size)
    except map_preview.PgmError as exc:
        raise HTTPException(status_code=422, detail=f"Cannot read {filename}: {exc}")
    return Response(content=png, media_type="image/png", headers={"Cache-Control": "no-cache"})


@app.get("/api/maps/{filename}")
def get_map_file(filename: str):
    file_path = _map_path(filename)
    if not os.path.isfile(file_path):
        raise HTTPException(status_code=404, detail="Map file not found")
    media_type = "application/x-yaml" if filename.endswith(".yaml") else "application/octet-stream"
    return FileResponse(file_path, media_type=media_type)
