"""Linorobot2 Cockpit routes -- robot config, params, hardware config, robot selection & import.

Part of the main.py split: route handlers registered on the shared `app`
as an import side effect (main.py imports this module). Shared state and
helpers come from core.py. See core.py for the split's contract.
"""
import copy
import ipaddress
import math
import os
import re
import shutil
import yaml
from typing import Any, Dict
from fastapi import HTTPException, Request
from fastapi.responses import PlainTextResponse
from core import (
    active_robot_name,
    CONFIG_DIR,
    REPO_ROOT,
    access,
    app,
    cockpit_paths,
    display_path,
    gen_robot_description,
    get_active_params_path,
    get_controller,
    get_controller_name,
    get_robots_list,
    shipped_designs,
    json_body,
    load_params,
    pin_catalog,
    regenerate_firmware_headers,
    regenerate_robot_description,
    save_params,
    set_active_params_path,
    SIM_MCU,
    text_field,
    yaml_merge,
)
import one_click_pipeline  # noqa: E402  (scripts/, via core's sys.path)

import gen_bare_config  # scripts/ is on sys.path via core
import robot_templates  # noqa: E402
import mcu_identity  # noqa: E402  (scripts/, the controller -> silicon table)

# A board's base_controller.mcu is its silicon; every other controller name is one.
_BOARD_SILICON = {"gendrv": "esp32", "yb_eet01": "esp32s3"}


def write_bare_robot(name: str):
    """(Re)generate `bare_<mcu>` from the bare rule and return its path, or None.

    A bare module is a rule, not a file: selecting one writes it fresh, so it
    never carries an older release's pins or template (the pipeline does the same
    on every run). `bare_sim` is the Sim MCU robot: no board, every simulated
    device on, every pin -1."""
    m = re.fullmatch(r"bare_([a-z0-9]+)", name or "")
    if not m or m.group(1) not in gen_bare_config.KNOWN:
        return None
    path = os.path.join(CONFIG_DIR, f"{name}_config.yaml")
    with open(path, "w") as fh:
        yaml.safe_dump(gen_bare_config.bare_config(m.group(1)), fh, sort_keys=False)
    return path


# The Sim MCU robot is always offered in the Robot selector.
try:
    if os.path.isdir(CONFIG_DIR) and not os.path.isfile(os.path.join(CONFIG_DIR, "bare_sim_config.yaml")):
        write_bare_robot("bare_sim")
except Exception as exc:  # a read-only config dir must not stop the cockpit
    print(f"[routes_config] bare_sim not written: {exc}")


@app.get("/api/config")
def api_config():
    return load_params()


@app.post("/api/config")
async def api_save_config(request: Request):
    data = await json_body(request)
    params = load_params()
    if isinstance(data, dict):
        for k, v in data.items():
            params[k] = v
        save_params(params)
    return {"success": True, "config": params}


@app.get("/api/hardware/config")
def api_get_hardware_config():
    params = load_params()
    controller = get_controller(params)
    return {
        "robot_name": params.get("robot", {}).get("name", "linorobot2"),
        "controller": controller.get("name", "pico2"),
        "kinematics": params.get("kinematics", {}),
        # The body, with every gap filled from the kinematics, so the form is
        # never blank; what the user saves is what the URDF is built from.
        "geometry": gen_robot_description.effective_geometry(params),
        "geometry_warnings": gen_robot_description.geometry_warnings(params),
        "base_controller": controller,
        # A Wi-Fi robot's default network name and where this computer last heard it.
        "mdns_default": _mdns_default(params),
        "wifi_board": _wifi_board(params),
        # The DDS domain the stack and the board use (cockpit_paths.robot_domain_id),
        # and the container's own, which applies while the robot names none.
        "domain": {"effective": cockpit_paths.robot_domain_id(params),
                   "inherited": cockpit_paths.robot_domain_id({}),
                   "max": cockpit_paths.DOMAIN_ID_MAX},
        # What the pin catalogue thinks of this config (scripts/pin_catalog.py):
        # the Pin Matrix shows these next to the fields they concern.
        "pin_findings": [{"level": l, "message": m} for l, m in pin_catalog.check_config(params)],
        # How the LiDAR may reach the robot computer on this robot (scripts/lidar_link.py).
        "lidar_link": _lidar_link(controller),
    }


def _lidar_link(controller: dict) -> dict:
    import lidar_link
    return {"options": lidar_link.options(controller), "problems": lidar_link.problems(controller)}


@app.post("/api/hardware/lidar_link")
async def api_lidar_link(request: Request):
    """The LiDAR link choices for the robot as the form has it now: the saved base_controller
    with the posted fields over it (transport, mcu, console, baudrate, serial_port, lidar) --
    so the choices follow an unsaved change of port or baud."""
    data = await json_body(request)
    controller = dict(get_controller(load_params()))
    if isinstance(data, dict):
        for k in ("transport", "mcu", "console", "baudrate", "serial_port"):
            if k in data:
                controller[k] = data[k]
        if isinstance(data.get("lidar"), dict):
            controller["lidar"] = dict(controller.get("lidar") or {}, **data["lidar"])
    return _lidar_link(controller)


def _mdns_default(params: dict) -> str:
    import mcu_env
    return mcu_env.mdns_hostname(mcu_env.robot_name_of(params))


def _wifi_board(params: dict) -> dict:
    """{uid, ip, age_s} for this robot's board as this computer last heard it; {} if never."""
    try:
        import time as _time
        import mcu_env
        import wifi_boards
        name = mcu_env.robot_name_of(params)
        uid = wifi_boards.robot_uid(name)
        if not uid:
            return {}
        seen = float(wifi_boards.board(uid).get("seen") or 0)
        return {"uid": uid, "ip": wifi_boards.robot_ip(name),
                "age_s": int(_time.time() - seen) if seen else None}
    except Exception:
        return {}


@app.post("/api/hardware/config")
async def api_save_hardware_config(request: Request):
    data = await json_body(request)
    params = load_params()

    ctrl = params.setdefault("base_controller", {})
    # The robot file names exactly one controller; a posted name renames it
    # (e.g. switching this robot from pico2 to esp32), it does not add a second.
    previous_name = ctrl.get("name")
    controller_name = data.get("controller") or previous_name or "pico2"
    ctrl["name"] = controller_name

    if "kinematics" in data and isinstance(data["kinematics"], dict):
        params.setdefault("kinematics", {}).update(data["kinematics"])
    if "geometry" in data and isinstance(data["geometry"], dict):
        geo = params.setdefault("geometry", {})
        for section, values in data["geometry"].items():
            if isinstance(values, dict):
                geo.setdefault(section, {}).update(values)
            else:
                geo[section] = values

    if "driver_type" in data:
        ctrl["driver_type"] = data["driver_type"]
    if "baudrate" in data:
        baud = int(data["baudrate"])
        if not (1200 <= baud <= 6000000):
            raise HTTPException(status_code=400, detail=f"baudrate out of range: {baud}")
        ctrl["baudrate"] = baud
    if "serial_port" in data:
        sp = str(data["serial_port"]).strip()
        if sp and (not re.match(r"^/dev/[A-Za-z0-9_.:/-]+$", sp) or ".." in sp):
            raise HTTPException(status_code=400, detail=f"Invalid serial_port: {sp!r}")
        ctrl["serial_port"] = sp
    # Which port is the console on an ESP32-S3 (env key `console`): the native
    # USB or UART0 through a bridge. Only the two spellings the firmware knows.
    if "console" in data:
        console = str(data["console"] or "usb").strip().lower()
        if console not in ("usb", "uart0"):
            raise HTTPException(status_code=400, detail=f"console must be 'usb' or 'uart0', not {console!r}")
        ctrl["console"] = console
    # The robot computer's address, entered by the user like `host`/`host_ip`.
    # Stored even when blank, because blank is a meaningful value: it means
    # "this is the rig, resolve the box". Written through str() and stripped so
    # a pasted address with stray whitespace cannot become an unreachable URL.
    # A Wi-Fi robot's name and address on the network, once it is off the USB cable:
    # telemetry.hostname (its mDNS name) and robot_ip (beside agent_ip; what OTA,
    # ping and Monitor reach it at). Blank removes the key: the robot's name and the
    # address detected at its first boot after the USB flash apply then.
    if isinstance(data.get("network"), dict):
        host = str(data["network"].get("hostname") or "").strip()
        ip = str(data["network"].get("robot_ip") or "").strip()
        if ip:
            try:
                ipaddress.IPv4Address(ip)
            except ValueError:
                raise HTTPException(status_code=400, detail=f"Robot IP must be an IPv4 address, not {ip!r}")
            ctrl["robot_ip"] = ip
        else:
            ctrl.pop("robot_ip", None)
        # The robot's DDS domain (base_controller.domain_id): the board is flashed
        # for it and every stack process joins it. Blank removes the key, and the
        # container's ROS_DOMAIN_ID applies (cockpit_paths.set_domain_id).
        if "domain_id" in data["network"]:
            try:
                cockpit_paths.set_domain_id(ctrl, data["network"].get("domain_id"))
            except ValueError as e:
                raise HTTPException(status_code=400, detail=str(e))
        tel = ctrl.setdefault("telemetry", {})
        if host:
            tel["hostname"] = host
        else:
            tel.pop("hostname", None)
        if not tel:
            ctrl.pop("telemetry", None)
    if "mcu" in data:
        ctrl["mcu"] = data["mcu"]
    elif controller_name != previous_name and mcu_identity.env_family(controller_name):
        # Renamed to another controller without naming the chip: the chip follows
        # the controller. Keeping the old one is how applying the GenDrv design
        # to bare_pico2 saved name=gendrv, mcu=pico2 -- the GenDrv's pins were then
        # checked against the RP2350, refused, and the header was never built.
        ctrl["mcu"] = _BOARD_SILICON.get(controller_name, controller_name)
    if "sensors" in data and isinstance(data["sensors"], dict):
        ctrl.setdefault("sensors", {}).update(data["sensors"])
    # The depth camera's model (scripts/depth_camera.py): one of upstream's
    # cameras or none. Refused rather than stored when unknown, because bringup
    # would otherwise find out at launch, on the robot, with no /scan.
    if "depth_camera" in data and isinstance(data["depth_camera"], dict):
        import depth_camera
        model = str(data["depth_camera"].get("model") or "none").strip().lower()
        if model not in depth_camera.NOT_FITTED and model not in depth_camera.DEPTH_MODELS:
            raise HTTPException(status_code=400, detail=(
                f"depth_camera.model must be none or one of {', '.join(depth_camera.DEPTH_MODELS)}, not {model!r}"))
        ctrl.setdefault("depth_camera", {})["model"] = "none" if model in depth_camera.NOT_FITTED else model
    # How the LiDAR reaches the robot computer (scripts/lidar_link.py): comm_mode, the robot
    # computer's port for a `serial` LiDAR, the MCU pin for a `topic`/`udp` one. A mode this
    # robot's link cannot carry is refused -- topic over Wi-Fi floods micro-ROS, a cable robot
    # has no udp scan; a missing port or pin is reported with the pin findings below.
    if "lidar" in data and isinstance(data["lidar"], dict):
        import lidar_link
        lid = ctrl.setdefault("lidar", {})
        for key in ("comm_mode", "serial_port", "rx_pin"):
            if key in data["lidar"]:
                lid[key] = data["lidar"][key]
        if "rx_pin" in lid:
            try:
                lid["rx_pin"] = int(lid["rx_pin"])
            except (TypeError, ValueError):
                raise HTTPException(status_code=400, detail=f"lidar.rx_pin must be a GPIO number, not {lid['rx_pin']!r}")
        mode = str(lid.get("comm_mode", "serial") or "serial").strip().lower()
        lid["comm_mode"] = mode
        reason = lidar_link.why_not(ctrl, mode)
        if reason:
            raise HTTPException(status_code=400, detail=f"LiDAR link {mode}: {reason}")
    if "pins" in data and isinstance(data["pins"], dict):
        # One level deep: a pin group the form edits (i2c: sda/scl) keeps the keys it does
        # not show -- the UNO Q design's `i2c.bus` was lost on every save otherwise.
        pins = ctrl.setdefault("pins", {})
        for group, value in data["pins"].items():
            if isinstance(value, dict) and isinstance(pins.get(group), dict):
                pins[group].update(value)
            else:
                pins[group] = value
    # The simulated robot's load and drivetrain losses. Merged rather than
    # replaced: the form carries the mass and the four loss terms, and the room
    # (map_width, the obstacle wall) is set elsewhere -- a whole-block assignment
    # would drop it.
    if "simulation" in data and isinstance(data["simulation"], dict):
        # The simulated world by name (depth_camera.WORLDS). Refused rather than
        # stored when unknown: the board would otherwise find out at flash time.
        if "world" in data["simulation"]:
            import depth_camera
            world = str(data["simulation"]["world"] or "wall").strip().lower()
            if world not in depth_camera.WORLDS:
                raise HTTPException(status_code=400, detail=(
                    f"simulation.world must be one of {', '.join(depth_camera.WORLDS)}, not {world!r}"))
            data["simulation"]["world"] = world
        ctrl.setdefault("simulation", {}).update(data["simulation"])
    if "base_controller" in data and isinstance(data["base_controller"], dict):
        ctrl.update(data["base_controller"])
    # The 8x8 ToF (scripts/tof_matrix.py): merged, then checked against the robot as it
    # now stands -- after the LiDAR above, because the two cannot share a robot (both are
    # infrared time-of-flight) and a half-configured ToF is a Nav2 source that never
    # publishes. Refused with the same words bringup would print.
    if "tof" in data and isinstance(data["tof"], dict):
        import tof_matrix
        merged = dict(ctrl.get("tof") or {})
        merged.update(data["tof"])
        trial = dict(ctrl)
        trial["tof"] = merged
        try:
            tof_matrix.tof_settings(trial)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc))
        ctrl["tof"] = merged

    # Re-derive the Nav2 limits from the motors this robot now has.
    #
    # ON by default, because the alternative is what shipped: limits asking 103%
    # of a differential base's motors, 171% at the smoother's ceiling and 129%
    # on mecanum, with nothing checking. Changing the wheel diameter or the mass
    # silently invalidates hand-tuned limits, and this is the one place that
    # knows the change happened. `kinematics.auto_nav2_limits: false` hands
    # control back to whoever wants to tune by hand -- and then nothing here
    # touches their values.
    import drivetrain_report as dr

    try:
        nav2_changes = dr.apply_nav2_limits(params)
    except (ValueError, TypeError, SystemExit) as exc:
        # A half-entered chassis must not block saving the chassis.
        nav2_changes, nav2_error = {}, str(exc)
    else:
        nav2_error = None

    # The first pin assigned makes a bare module a real robot, and a real robot simulates
    # nothing: its simulated devices go off in the saved config, not only in Real mode.
    sim_turned_off = one_click_pipeline.simulate_nothing_if_real(params)
    # ... and the last pin unassigned makes it a bare module again, which simulates its devices.
    sim_turned_on = one_click_pipeline.simulate_everything_if_bare(params)

    save_params(params)
    findings = [{"level": l, "message": m} for l, m in pin_catalog.check_config(params)]
    import lidar_link
    findings += [{"level": "error", "message": f"LiDAR link: {m}"} for m in lidar_link.problems(ctrl)]
    # Re-checked after the simulation switches above: a bare module turns its simulated
    # LD19 back on, and a ToF beside a LiDAR -- simulated or not -- is refused at launch.
    import tof_matrix
    try:
        tof_matrix.tof_settings(ctrl)
    except ValueError as exc:
        findings.append({"level": "error", "message": f"8x8 ToF: {exc}"})
    res = regenerate_firmware_headers(controller_name)
    header_ok = res.returncode == 0
    description = regenerate_robot_description(params)
    errors = sum(1 for f in findings if f["level"] == "error")
    if header_ok:
        message = f"Hardware config saved and header regenerated for [{controller_name}]."
    elif errors:
        message = (f"Hardware config saved, but the header was NOT regenerated: {errors} pin "
                   f"error(s) for [{controller_name}]. Fix them below and save again.")
    else:
        message = f"Hardware config saved, but the header generator failed for [{controller_name}]."
    if sim_turned_off:
        message += (" A pin is assigned, so this is a real robot: simulation turned off ("
                    + ", ".join(k[len("use_sim_"):] for k in sim_turned_off) + ").")
    if sim_turned_on:
        message += (" No pin is assigned any more, so this is a bare module again: simulation "
                    "turned on (" + ", ".join(k[len("use_sim_"):] for k in sim_turned_on) + ").")
    if nav2_changes:
        message += (f" Nav2 limits re-derived from the motors "
                    f"({len(nav2_changes)} value(s) changed).")
    elif nav2_error:
        message += f" Nav2 limits NOT re-derived: {nav2_error}"

    return {
        "success": True,
        "controller": controller_name,
        "header_ok": header_ok,
        "message": message,
        "nav2_auto": dr.auto_limits_enabled(params),
        "nav2_changes": {k: v for k, v in nav2_changes.items()},
        "header_stdout": res.stdout,
        "header_stderr": res.stderr,
        "pin_findings": findings,
        "sim_turned_off": sim_turned_off,
        "sim_turned_on": sim_turned_on,
        **description,
    }


@app.get("/api/robot/urdf")
def api_robot_urdf():
    """The description the next bringup will publish, as text."""
    params = load_params()
    return PlainTextResponse(gen_robot_description.build_urdf(params), media_type="application/xml")


@app.post("/api/hardware/sim_mode")
async def api_toggle_sim_mode(request: Request):
    data = await json_body(request)
    enabled = bool(data.get("enabled", False))
    params = load_params()
    ctrl = params.setdefault("base_controller", {})
    controller_name = data.get("controller") or ctrl.get("name") or "pico2"
    # The Sim MCU has no real device to switch to: turning its simulation off
    # left bare_sim with no IMU, wheels, LiDAR, sonar or battery at all.
    if not enabled and str(ctrl.get("name") or "").lower() == SIM_MCU:
        raise HTTPException(status_code=400, detail=(
            "The Sim MCU is simulation only. To design real hardware, pick your board "
            "on the MCU & Sim tab."))
    if enabled and one_click_pipeline.is_real_robot(params):
        raise HTTPException(status_code=400, detail=(
            "This robot is real (it has pins assigned, or was built from a design), and a real "
            "robot simulates nothing. Clear its pins, or pick No design, to simulate it."))

    sensors = ctrl.setdefault("sensors", {})
    sensors["use_sim_wheel"] = enabled
    sensors["use_sim_imu"] = enabled
    sensors["use_sim_ld19"] = enabled
    sensors["use_sim_mag"] = enabled
    if "use_sim_env" in sensors or not enabled:
        sensors["use_sim_env"] = enabled
    if "use_sim_sonar" in sensors or not enabled:
        sensors["use_sim_sonar"] = enabled
    sensors["use_sim_battery"] = enabled

    save_params(params)
    res = regenerate_firmware_headers(controller_name)
    return {
        "success": True,
        "enabled": enabled,
        "controller": controller_name,
        "message": f"Sim simulation mode {'enabled' if enabled else 'disabled'} for [{controller_name}].",
        "header_stdout": res.stdout,
    }


@app.get("/api/params")
def api_params():
    return load_params()


@app.get("/api/params/raw", response_class=PlainTextResponse)
def get_params_raw():
    active_path = get_active_params_path()
    if not os.path.isfile(active_path):
        return ""
    with open(active_path, "r") as f:
        return f.read()


@app.post("/api/params/raw")
async def update_params_raw(request: Request):
    body = await request.body()
    text = body.decode("utf-8")
    try:
        yaml.safe_load(text)
        active_path = get_active_params_path()
        with open(active_path, "w") as f:
            f.write(text)
        res = regenerate_firmware_headers(params_path=active_path)
        return {
            "success": True,
            "message": f"Parameters saved to {os.path.basename(active_path)} and firmware header generated.",
            "generator_stdout": res.stdout if res else "",
            "header_ok": bool(res and res.returncode == 0),
            "generator_stderr": (res.stderr if res else "") or "",
            "active_path": display_path(active_path),
        }
    except Exception as e:
        raise HTTPException(status_code=400, detail=str(e))


@app.post("/api/params")
def update_params(data: Dict[str, Any]):
    try:
        save_params(data)
        res = regenerate_firmware_headers()
        return {
            "success": True,
            "message": "Parameters saved and firmware header generated.",
            "generator_stdout": res.stdout,
        }
    except Exception as e:
        raise HTTPException(status_code=500, detail=str(e))


@app.get("/api/robot_config")
def get_robot_config(distro: str = "lyrical"):
    active_path = get_active_params_path()
    raw_yaml = ""
    if os.path.isfile(active_path):
        with open(active_path, "r") as f:
            raw_yaml = f.read()
    params = load_params(active_path)
    kine = params.get("kinematics", {})
    robot = params.get("robot", {})
    controller = get_controller(params)
    rel_path = display_path(active_path)
    return {
        "success": True,
        "path": rel_path,
        "yaml": raw_yaml,
        "robot": robot,
        "kinematics": kine,
        "base_controller": controller,
        "base": kine.get("base_type", "2wd"),
        "linorobot2": {
            "base": kine.get("base_type", "2wd"),
            "laser_sensor": str((controller.get("lidar") or {}).get("model") or "none"),
            "micro_ros_port": controller.get("serial_port", ""),
            "micro_ros_baudrate": str(controller.get("baudrate", "")),
        }
    }


def _validate_robot_config_dict(parsed: Any) -> None:
    """Reject malformed YAML structures or non-positive kinematics before writing."""
    if not isinstance(parsed, dict):
        raise HTTPException(status_code=400, detail="robot_config.yaml must be a YAML mapping")
    kine = parsed.get("kinematics")
    if isinstance(kine, dict):
        for key in ("wheel_diameter", "lr_wheels_distance", "max_rpm", "counts_per_rev"):
            if key in kine and kine[key] is not None:
                val = kine[key]
                if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val) or val <= 0:
                    raise HTTPException(status_code=400, detail=f"kinematics.{key} must be a positive number, not {val!r}")
        if "max_rpm_ratio" in kine and kine["max_rpm_ratio"] is not None:
            val = kine["max_rpm_ratio"]
            if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(val) or not (0 < val <= 1):
                raise HTTPException(status_code=400, detail=f"kinematics.max_rpm_ratio must be in (0, 1], not {val!r}")
        if "pwm_bits" in kine and kine["pwm_bits"] is not None:
            val = kine["pwm_bits"]
            if isinstance(val, bool) or not isinstance(val, int) or not (1 <= val <= 16):
                raise HTTPException(status_code=400, detail=f"kinematics.pwm_bits must be an integer 1..16, not {val!r}")


@app.post("/api/robot_config")
async def save_robot_config(request: Request):
    content_type = request.headers.get("content-type", "")
    if "application/json" in content_type:
        data = await json_body(request)
        raw_yaml = data.get("yaml", "")
    else:
        body = await request.body()
        raw_yaml = body.decode("utf-8")
    if raw_yaml:
        try:
            parsed = yaml.safe_load(raw_yaml)
        except yaml.YAMLError as exc:
            raise HTTPException(status_code=400, detail=f"Invalid YAML: {exc}")
        _validate_robot_config_dict(parsed)
        active_path = get_active_params_path()
        with open(active_path, "w") as f:
            f.write(raw_yaml)
        res = regenerate_firmware_headers(params_path=active_path)
        rel_path = display_path(active_path)
        return {"success": True, "status": "saved", "path": rel_path, "message": f"Saved {rel_path}",
                "generator_stdout": res.stdout if res else "",
                "header_ok": bool(res and res.returncode == 0),
                "generator_stderr": (res.stderr if res else "") or ""}
    raise HTTPException(status_code=400, detail="Empty YAML")


@app.get("/api/config/git")
def api_config_git():
    """The config directory's git state, for the Config Studio header.

    Deliberately not folded into /api/status: the browser polls that every couple
    of seconds, and `git status` on a bind-mounted directory is not free. The UI
    asks for this when the tab opens and after a save.
    """
    return {"status": "ok", **cockpit_paths.git_state(CONFIG_DIR),
            "path": display_path(CONFIG_DIR)}


@app.post("/api/config/commit")
async def api_config_commit(request: Request):
    """Commit the user's robot configs. Their repository, their history."""
    try:
        data = await json_body(request)
    except Exception:
        data = {}
    message = text_field(data, "message")
    if not message:
        message = f"Update {active_robot_name()} from the Cockpit"
    res = cockpit_paths.git_commit(message, CONFIG_DIR)
    if res.get("state"):
        res["state"]["path"] = display_path(CONFIG_DIR)
    return res


@app.get("/api/robots")
def get_robots():
    active_path = get_active_params_path()
    params = load_params(active_path)
    robot = params.get("robot", {})
    robot_name = robot.get("name", active_robot_name())
    return {
        "status": "ok",
        "robots": get_robots_list(params),
        "designs": shipped_designs(),
        "active": robot_name,
        # The shipped reference designs: real robots, never run in Sim mode or on the Sim
        # MCU (one_click_pipeline refuses; the UI disables the Sim choice for them).
        "reference": sorted(one_click_pipeline.reference_design_names()),
        "path": display_path(active_path),
    }


@app.post("/api/robot/select")
async def select_robot(request: Request):
    data = await json_body(request)
    name = text_field(data, "name", "robot")
    if not cockpit_paths.valid_robot_name(name):
        raise HTTPException(
            status_code=400,
            detail=f"Invalid robot name: '{name}'. Use letters, digits, _, - or . "
                   "(starting with a letter or digit, at most 64).",
        )

    config_dir = CONFIG_DIR
    target_yaml = write_bare_robot(name)

    # 1. Match by exact config filename e.g. pico2_mecanum_config.yaml or rover_pico2.yaml
    for candidate in ([] if target_yaml else [f"{name}_config.yaml", f"{name}.yaml", f"{name}_config.yml", f"{name}.yml"]):
        p = os.path.join(config_dir, candidate)
        if os.path.isfile(p):
            target_yaml = p
            break

    # 2. Match by robot.name declared inside any YAML in the config dir
    if not target_yaml:
        for fname in os.listdir(config_dir):
            if not (fname.endswith(".yaml") or fname.endswith(".yml")) or fname.startswith("secrets"):
                continue
            fpath = os.path.join(config_dir, fname)
            try:
                with open(fpath, "r") as f:
                    yd = yaml.safe_load(f) or {}
                if yd.get("robot", {}).get("name") == name:
                    target_yaml = fpath
                    break
            except Exception:
                pass

    # 3. If new robot requested, create a dedicated <config dir>/{name}_config.yaml.
    #    The new file is seeded from the robot currently open and keeps exactly
    #    one base controller -- a robot is one controller, by definition.
    if not target_yaml:
        target_yaml = os.path.join(config_dir, f"{name}_config.yaml")
        base_params = load_params()
        new_params = copy.deepcopy(base_params)
        new_params.setdefault("robot", {})["name"] = name
        requested = data.get("controller") or data.get("mcu")
        ctrl = new_params.setdefault("base_controller", {})
        if requested:
            ctrl["name"] = requested
        ctrl.setdefault("name", "pico2")
        save_params(new_params, path=target_yaml)

    set_active_params_path(target_yaml)
    params = load_params(target_yaml)

    controller_name = get_controller_name(params)
    res = regenerate_firmware_headers(controller=controller_name, params_path=target_yaml)
    rel_path = display_path(target_yaml)

    return {
        "status": "ok",
        "active": name,
        "robot_name": name,
        "robot_config_path": rel_path,
        "robots": get_robots_list(params),
        "config": params,
        "message": f"Active robot set to '{name}' ({rel_path})",
        "generator_stdout": res.stdout if res else "",
    }


def _named_robot_or_400(expected: str = ""):
    """(path, params, name) of the active robot when it is the user's own; 400 otherwise.

    A design is a template and a generated robot is rewritten on every run, so neither is
    a robot to apply anything to: name your robot first (user, 2026-10-06).

    `expected`: the robot the page meant (the request's `robot`), 409 when another is active
    now. These calls rebuild WHICHEVER robot is active, and a page's two robot switches race:
    the board's default robot (lino_<mcu>) was being made a bare module while the user picked
    a Wi-Fi robot, and the bare module landed on the Wi-Fi robot -- serial, domain 0
    (web UI gate, 2026-10-19)."""
    path = get_active_params_path()
    params = load_params(path)
    name = (params.get("robot") or {}).get("name") or ""
    if expected and expected != name:
        raise HTTPException(status_code=409, detail=(
            f"the active robot is now '{name}', not '{expected}': nothing applied"))
    # A design is a template and a generated robot is rewritten on every run. (Named robots of
    # either kind -- real or bare -- take a design or a board.)
    kind = one_click_pipeline.robot_kind(name, (params.get("robot") or {}).get("reference"),
                                         one_click_pipeline.is_bare_config(params))
    if kind == "design" or one_click_pipeline.is_generated_robot(name):
        raise HTTPException(status_code=400, detail=(
            f"'{name}' is {'a reference design' if kind == 'design' else 'generated'}: name your "
            f"robot first (the Robot field), then apply a design or a board to it."))
    return path, params, name


def _robot_reply(path, params, message):
    res = regenerate_firmware_headers(controller=get_controller_name(params), params_path=path)
    return {"status": "ok", "active": params["robot"]["name"], "config": params,
            "robots": get_robots_list(params), "message": message,
            "generator_stdout": res.stdout if res else ""}


@app.post("/api/robot/apply_reference")
async def apply_reference(request: Request):
    """Make the user's robot the reference design: the design's whole config, under the
    robot's own name, recording where it came from (robot.reference). The robot is real from
    then on -- no simulated devices -- and every later tuning is the user's (autosaved)."""
    data = await json_body(request)
    design = text_field(data, "design")
    if design not in one_click_pipeline.reference_design_names():
        raise HTTPException(status_code=400, detail=f"no reference design '{design}'")
    path, old, name = _named_robot_or_400(text_field(data, "robot"))
    with open(os.path.join(REPO_ROOT, "config", "reference", f"{design}_config.yaml")) as fh:
        design_params = yaml.safe_load(fh) or {}
    # The controller from the design; the chassis stays the user's unless it is still the
    # untouched default or the design is a kit (scripts/robot_templates.py has the rules).
    params, kept, is_kit = robot_templates.apply_design(old, design_params, design)
    save_params(params, path=path)
    return _robot_reply(path, params,
                        f"'{name}' now uses the reference design '{design}' (a real robot)"
                        + ("; your chassis and tuning are kept" if kept
                           else "; with the kit's motors, wheels and chassis (override them as you like)" if is_kit
                           else "; with the design's chassis"))


@app.post("/api/robot/apply_bare")
async def apply_bare(request: Request):
    """Make the user's robot a bare module of `mcu`: every pin unconnected, every device
    simulated, no design. What a named robot with no design is -- it follows the board."""
    data = await json_body(request)
    mcu = text_field(data, "mcu")
    if mcu not in gen_bare_config.KNOWN:
        raise HTTPException(status_code=400, detail=f"no bare module for '{mcu}'")
    path, old, name = _named_robot_or_400(text_field(data, "robot"))
    params = robot_templates.apply_bare(name, mcu)
    save_params(params, path=path)
    return _robot_reply(path, params, f"'{name}' is now a bare {mcu} module (every device simulated)")


@app.post("/api/robot/revert_bare")
async def revert_bare(request: Request):
    """A real robot back to a bare module of its own board: every pin unassigned, every device
    simulated, no design. Its name, chassis and Nav2 tuning stay (robot_templates.revert_to_bare)."""
    path, old, name = _named_robot_or_400(text_field(await json_body(request), "robot"))
    try:
        params = robot_templates.revert_to_bare(old)
    except ValueError as e:
        raise HTTPException(status_code=400, detail=str(e))
    save_params(params, path=path)
    mcu = params["base_controller"]["mcu"]
    return _robot_reply(path, params, f"'{name}' is a bare {mcu} module again: every pin "
                        f"unassigned, every device simulated; its chassis and tuning kept")


@app.post("/api/import_config")
async def import_config(request: Request):
    data = await json_body(request)
    raw_text = data.get("text", "")
    file_path = data.get("path", "")
    if file_path and not raw_text:
        if not access.path_allowed(file_path, REPO_ROOT, CONFIG_DIR):
            raise HTTPException(status_code=403, detail=f"Path not allowed: {file_path!r}")
        if os.path.isfile(file_path):
            with open(file_path, "r") as f:
                raw_text = f.read()

    if not raw_text:
        raise HTTPException(status_code=400, detail="No config text or valid path provided")

    # If full YAML provided
    if "robot:" in raw_text or "kinematics:" in raw_text or "linorobot2:" in raw_text:
        parsed = yaml.safe_load(raw_text)
        params = load_params()
        for k in ["robot", "kinematics", "base_controller", "ekf", "slam", "nav2"]:
            if k in parsed:
                params[k] = parsed[k]
        save_params(params)
        res = regenerate_firmware_headers()
        return {"status": "ok", "type": "yaml", "message": "Imported configuration YAML",
                "generator_stdout": res.stdout, "header_ok": res.returncode == 0,
                "generator_stderr": res.stderr or ""}

    return {"status": "ok", "message": "Imported config successfully"}


# ==============================================================================
# Parameter Export & Merge (yaml_merge.py)
# ==============================================================================
@app.post("/api/params/export")
async def api_params_export(request: Request):
    data = await json_body(request)
    dest = text_field(data, "dest_dir")
    if not dest:
        raise HTTPException(status_code=400, detail="dest_dir required")
    if not access.path_allowed(dest, CONFIG_DIR, REPO_ROOT, for_write=True):
        raise HTTPException(status_code=403, detail=f"Not an export location: {dest}")
    os.makedirs(dest, exist_ok=True)
    out_file = os.path.join(dest, f"{active_robot_name()}_config_export.yaml")
    shutil.copyfile(get_active_params_path(), out_file)
    return {"status": "exported", "path": out_file}


@app.post("/api/params/merge")
async def api_params_merge(request: Request):
    data = await json_body(request)
    source_text = data.get("source_text", "")
    with open(get_active_params_path(), "r") as f:
        target_text = f.read()

    merged, report = yaml_merge.merge_yaml(target_text, source_text)
    if not data.get("dry_run"):
        with open(get_active_params_path(), "w") as f:
            f.write(merged)
    return {
        "status": "dry-run" if data.get("dry_run") else "merged",
        "report": report,
        "config": merged,
    }


@app.post("/api/params/promote")
async def api_params_promote(request: Request):
    return {"status": "promoted", "message": f"Single source of truth ({os.path.relpath(get_active_params_path(), REPO_ROOT)}) is active"}


@app.get("/api/configs")
def api_configs():
    custom_dir = os.path.join(REPO_ROOT, "firmware", "include", "custom")
    configs = []
    if os.path.isdir(custom_dir):
        for f in sorted(os.listdir(custom_dir)):
            if f.endswith(".h"):
                configs.append({
                    "filename": f,
                    "path": os.path.relpath(os.path.join(custom_dir, f), REPO_ROOT),
                })
    return {"status": "ok", "configs": configs}


# ---------------------------------------------------------------------------
# The drivetrain HUD.
#
# The Kinematics HUD on the Hardware tab has always shown circumference, ticks
# per metre and a top speed from `pi*d*rpm/60`. Those are arithmetic. What a
# person actually needs before they order parts -- how fast does it accelerate,
# how long to reach speed, how far to stop, and is the Nav2 tuning in this same
# config asking for more than the motors can give -- needs the motor model, and
# until now the only way to see it was to flash test_acc and drive the board.
#
# It is computed HERE rather than in the browser on purpose. scripts/
# drivetrain_report.py parses the model's constants out of sim_wheel.h, so the
# HUD moves when the firmware moves; a JavaScript reimplementation would be a
# second opinion about the robot that drifts silently from the first. Same rule
# as the report itself, one layer up.
@app.post("/api/drivetrain/performance")
async def api_drivetrain_performance(request: Request):
    """Speed, acceleration and the Nav2 budget check for a config.

    The body is a partial config -- `kinematics`, optionally `base_controller.
    simulation` and `nav2`. Absent blocks fall back to the saved params, so the
    HUD can post just the kinematics fields the user is editing and still be
    judged against the robot's real Nav2 tuning.
    """
    import drivetrain_report as dr

    data = await json_body(request)
    if not isinstance(data, dict):
        raise HTTPException(status_code=400, detail="expected a JSON object")

    def _overlay(base, over):
        # A shallow overlay per block is right here: the HUD sends whole scalar
        # fields, and a deep merge into the Nav2 tree would let a half-typed
        # value from one node reach another.
        out = dict(base or {})
        out.update({k: v for k, v in (over or {}).items() if v is not None})
        return out

    params = copy.deepcopy(load_params()) or {}
    for key in ("kinematics", "nav2"):
        if isinstance(data.get(key), dict):
            params[key] = _overlay(params.get(key), data[key])
    sim = (data.get("base_controller") or {}).get("simulation")
    if isinstance(sim, dict):
        bc = params.setdefault("base_controller", {})
        bc["simulation"] = _overlay(bc.get("simulation"), sim)

    try:
        d = dr.drivetrain(params)
    except (TypeError, ValueError) as exc:
        raise HTTPException(status_code=400, detail=f"kinematics: {exc}")
    if d["max_rpm"] <= 0 or d["circ"] <= 0:
        # Not an error: the HUD asks on every keystroke, and a half-typed
        # wheel_diameter is a normal state of an input box.
        return {"ready": False,
                "reason": "kinematics.max_rpm and wheel_diameter must be positive"}
    p = dr.performance(d)

    # The same demands report() judges, in the same order, so the HUD and the
    # command line cannot disagree about whether a config is over budget.
    nav = params.get("nav2") or {}
    smoother_v = dr._dig(nav, "max_velocity")
    smoother_a = dr._dig(nav, "max_accel")
    checks, over = [], False
    for label, v, w in (
            ("Controller target", dr._dig(nav, "desired_linear_vel"),
             dr._dig(nav, "rotate_to_heading_angular_vel")),
            ("Smoother envelope",
             smoother_v[0] if isinstance(smoother_v, list) else None,
             smoother_v[2] if isinstance(smoother_v, list) and len(smoother_v) > 2 else None)):
        if v is None or w is None:
            checks.append({"label": label, "set": False})
            continue
        need = dr.demand_rpm(d, float(v), float(w))
        pct = need / d["command_rpm"] * 100.0 if d["command_rpm"] > 0 else 0.0
        over = over or need > d["command_rpm"]
        checks.append({"label": label, "set": True, "linear": float(v), "angular": float(w),
                       "need_rpm": need, "budget_rpm": d["command_rpm"], "percent": pct,
                       "over": need > d["command_rpm"]})
    if isinstance(smoother_a, list) and smoother_a:
        # Against the SETTLED acceleration: a rate limit the base meets only
        # while the pack is still stiff is one it misses for the rest of the move.
        asked, have = float(smoother_a[0]), p["lin_acc_held"]
        over = over or asked > have
        checks.append({"label": "Smoother accel", "set": True, "asked": asked, "have": have,
                       "percent": (asked / have * 100.0) if have > 0 else 0.0,
                       "over": asked > have})

    # What test_acc itself would print, simulated on its own 20 ms / 1 s profile.
    # This is the block a velocity smoother should be tuned from: it is what the
    # robot does in the second a manoeuvre lasts, where the closed form above is
    # the asymptote it converges on given longer.
    lin_run = dr.run_test_acc(d, rotate=False)
    rot_run = dr.run_test_acc(d, rotate=True)

    return {
        "ready": True,
        "base": d["base"], "wheels": d["wheels"],
        "measured": {
            "max_vel": lin_run["max_vel"], "max_acc": lin_run["max_acc"],
            "t_to_90": lin_run["t_to_90"], "stop": lin_run["stop"],
            "max_vel_ang": rot_run["max_vel"], "max_acc_ang": rot_run["max_acc"],
            "stop_ang": rot_run["stop"],
        },
        "motor_rpm": d["motor_rpm"], "command_rpm": d["command_rpm"],
        "volt_ratio": d["volt_ratio"], "radius": d["radius"],
        "circumference": d["circ"], "mass": d["mass"],
        "ticks_per_m": (float(params.get("kinematics", {}).get("counts_per_rev", 0) or 0)
                        / d["circ"]) if d["circ"] > 0 else 0.0,
        "model": {"gear_efficiency": d["gear_eff"], "gear_drag_rpm": d["coulomb"],
                  "battery_sag": d["sag"], "battery_sag_tau_ms": d["sag_tau_ms"],
                  "driver_drop": d["drv_drop"], "driver_resistance": d["drv_r"],
                  "motor_stall_amps": d["stall_a"],
                  "driver_current_limit": d["ilimit_a"]},
        "max_linear": p["lin_vel"], "max_angular": p["ang_vel"],
        "accel_first": p["lin_acc"], "accel_held": p["lin_acc_held"],
        "ang_accel_first": p["ang_acc"], "ang_accel_held": p["ang_acc_held"],
        "t_to_90": p["t_to_90"], "tau_ms": p["tau"] * 1000.0,
        "stop_distance": p["stop_dist"],
        "checks": checks,
        "over_budget": over,
        # What the limits WOULD become, so the HUD can show them before the user
        # saves -- and so a manual tuner can see what the motors suggest without
        # having their own values overwritten to find out.
        "auto_limits": dr.auto_limits_enabled(params),
        "suggested": {k.split("ros__parameters.")[-1]: v
                      for k, v in dr.suggest_nav2_limits(d, p).items()},
        # The radius rule is the thing people get wrong, so it is stated rather
        # than left to be inferred from a number.
        "radius_note": ("mecanum turns on (lr + fr)/2 -- the rollers put the "
                        "wheelbase into the yaw term"
                        if d["base"] == "mecanum" else
                        "skid steer: lr/2 scaled by angular_scale (scrub)"
                        if d["base"] in ("4wd", "skid_steer") else
                        "differential: lr/2"),
    }
