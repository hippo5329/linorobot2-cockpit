"""Linorobot2 Cockpit routes -- the board's tool, for the Hardware Tests tab.

/api/tool/open      enter the tool (the board restarts and catches its boot window; no env
                    write) and hold one session for the active robot
/api/tool/stream    its output, to every open tab (server-sent events)
/api/tool/beat      a tab says it is still watching (once a second)
/api/tool/cmd       one command line, validated against the shell's grammar, and the board's
                    answer to it (ok / fail and why, or none in 2 s)
/api/tool/stop      `stop`, and on Wi-Fi the ping port's lino-stop as well
/api/tool/close     `base`, then close; and, when the board's env still names a tool, the
                    handle of the env-only write that makes it boot the robot again
/api/tool/env_base  that write on its own, for an older firmware an older cockpit left in a tool
/api/tool/state     what the session is doing

The OTA password is read here from the robot's secrets and used here; it is in no response.
See tool_session.py for the rules.
"""
import json
import os
import re
import shlex
import subprocess
import sys
import time

from fastapi import HTTPException, Request
from fastapi.responses import StreamingResponse

from core import (
    REPO_ROOT,
    actions,
    agent_runner,
    app,
    get_active_params_path,
    json_body,
    mcu_identity,
    release_agent_port,
)
import cockpit_paths  # noqa: E402  (scripts/, via core's sys.path)
import tool_session  # noqa: E402

WINDOW_S = 15.0          # to catch the 3 s boot window (an RP2 takes ~2 s to come back)


class Unavailable(Exception):
    """The tool cannot be opened for this robot; the message is for the page."""


def _robot():
    """The active robot's facts the tool needs, from its config and secrets. The password
    stays in the returned dict, which never leaves this module."""
    import mcu_env
    params_path = get_active_params_path()
    params = mcu_env.load_yaml(params_path)
    tgt = params.get("base_controller") or {}
    robot = mcu_env.robot_name_of(params, params_path)
    env_vals = mcu_env.env_from_config(params_path, cockpit_paths.secrets_path())
    pio_env = str(tgt.get("pio_env") or tgt.get("mcu") or "")
    return {
        "params_path": params_path, "params": params, "tgt": tgt, "robot": robot,
        "env": env_vals, "pio_env": pio_env,
        "wifi": mcu_env.transport_is_wifi(tgt.get("transport")),
        "sim": (str(tgt.get("name") or "").lower() == "sim"
                or str(tgt.get("mcu") or "").lower() in ("host", "sim") or robot == "bare_sim"),
    }


class SimLink:
    """The Sim MCU, started for the tool (lino_tool.SimLink: the host firmware restarted
    straight into the tool, its console as the link). Kept as this module's name for its callers."""

    def __new__(cls, params_path: str):
        import lino_tool
        try:
            return lino_tool.SimLink(params_path)
        except lino_tool.SimUnavailable as e:
            raise Unavailable(str(e))


def _open_sim(r: dict):
    link = SimLink(r["params_path"])
    session = tool_session.ToolSession(r["robot"], link, "sim")
    if _until_ready(session, 10):
        return session
    link.close()
    raise Unavailable("The Sim MCU did not start its tool (see the server log).")


def _refusal(r: dict):
    """Why the tool cannot be opened here, in words for the page; None when it can. The Sim
    MCU can: its tool refuses what it simulates, in its own words."""
    if mcu_identity.env_family(r["pio_env"]) == "unoq" and not os.path.exists("/dev/ttyHS1"):
        return ("An Arduino UNO Q's tool is reached on the board itself (its STM32 on "
                "/dev/ttyHS1): open this cockpit on the UNO Q, or run "
                "scripts/lino_tool.py --port /dev/ttyHS1 --env unoq there.")
    return None


# ':' for the stable names the Hardware Tests page offers first (/dev/serial/by-path/...-usb-0:2:1.0-port0),
# and room for a by-id name: this port is opened here, never spliced into a docker --device or compose
# host:container string (actions._DEVICE_RE refuses ':' for those).
_DEVICE = re.compile(r"^/dev/[A-Za-z0-9_./:-]{1,160}$")


def _serial_port(r: dict, requested: str) -> str:
    port = requested or str(r["tgt"].get("serial_port") or "")
    if mcu_identity.env_family(r["pio_env"]) == "unoq":
        port = "/dev/ttyHS1"
    if not port or not _DEVICE.match(port) or ".." in port:
        raise Unavailable("No serial port: pick the board's port on Hardware Tests.")
    if not os.path.exists(port):
        raise Unavailable(f"{port} is not here: is the board plugged in, and is this its port?")
    return port


def _until_ready(session, seconds: float, knock: bool = False) -> bool:
    """Pump the board's lines into the session (the page shows the boot as it happens) until
    the tool reads lines: "[tool] ready" or its prompt (tool_session.READY says why "[app] tool"
    is not enough). knock: type `tool` every 0.25 s to catch the boot window, and stop typing
    once the board has entered the tool -- every later `tool` would reach its shell. A firmware
    that enters but never says it is ready is let in after READY_GRACE_S."""
    end = time.monotonic() + seconds
    nxt = 0.0
    seen = 0
    entered_at = None
    while time.monotonic() < (end if entered_at is None else entered_at + tool_session.READY_GRACE_S):
        if knock and entered_at is None and time.monotonic() >= nxt:
            session.link.write(b"tool\r\n")
            nxt = time.monotonic() + 0.25
        session.pump()
        lines = list(session._lines)[seen:]
        seen += len(lines)
        if any(tool_session.is_ready_line(ln) for ln in lines):
            return True
        if entered_at is None and any(any(e in ln for e in tool_session.ENTERED) for ln in lines):
            entered_at = time.monotonic()
    return entered_at is not None


def _catch_window(session, seconds: float = WINDOW_S) -> bool:
    """Type `tool` until the board is in the tool and reads lines."""
    return _until_ready(session, seconds, knock=True)


def _board_git_from_lines(lines) -> str:
    """Return the `git=<hash>` reported in the board's [fw] boot banner, or ''."""
    import mcu_probe
    for ln in lines:
        m = mcu_probe.BANNER_RE.search(str(ln))
        if m:
            return (m.group("git") or "").strip()
    return ""


def _expected_firmware_git(pio_env: str) -> str:
    """The firmware git commit this cockpit expects on the board, or '' if unknown."""
    if not pio_env:
        return ""
    try:
        import mcu_probe
        local = mcu_probe.local_build(pio_env)
        git = str((local or {}).get("git") or "").strip()
        if not git or git.lower() == "unknown":
            return ""
        return git
    except Exception:
        return ""


def _git_matches(board_git: str, expected_git: str) -> bool:
    """True when board_git matches expected_git (handles 7- vs 8-char short hashes)."""
    b = (board_git or "").strip().lower()
    e = (expected_git or "").strip().lower()
    if not b or not e or b == "unknown" or e == "unknown":
        return False
    if b == e:
        return True
    # Match when one is a prefix of the other (min 7 hex chars) and neither is dirty ('+').
    if "+" not in b and "+" not in e and len(b) >= 7 and len(e) >= 7:
        return b.startswith(e) or e.startswith(b)
    return False


def _reflash_board(r: dict, port: str, wifi: bool = False) -> None:
    """Fetch and flash this cockpit's prebuilt base firmware onto a stale board."""
    import fetch_prebuilt
    flash_env = mcu_identity.pio_env_for(r["pio_env"], "pico2")
    profile = fetch_prebuilt.profile_for_env(flash_env)
    baud = int(r["env"].get("baud") or 921600)
    fetch_cmd = [sys.executable, os.path.join(REPO_ROOT, "scripts", "fetch_prebuilt.py"), flash_env]
    res = subprocess.run(fetch_cmd, capture_output=True, text=True, timeout=180)
    if res.returncode != 0:
        tail = ((res.stderr or "") + "\n" + (res.stdout or "")).strip().splitlines()[-3:]
        raise Unavailable(f"Board firmware is outdated and prebuilt fetch failed: {' | '.join(tail)}")
    flash_cmd = [
        sys.executable, os.path.join(REPO_ROOT, "scripts", "flash_mcu.py"),
        "--prebuilt", profile,
        "--port", str(port),
        "--params", r["params_path"],
        "--firmware-name", "base",
        "--app", "base",
        "--baud", str(baud),
    ]
    if wifi and not os.path.exists(str(port)):
        flash_cmd.append("--ota")
    res = subprocess.run(flash_cmd, capture_output=True, text=True, timeout=300)
    if res.returncode != 0:
        tail = ((res.stderr or "") + "\n" + (res.stdout or "")).strip().splitlines()[-3:]
        raise Unavailable(f"Automatic firmware reflash failed: {' | '.join(tail)}")


def _open_serial(r: dict, port: str, allow_reflash: bool = True):
    import lino_tool
    baud = int(r["env"].get("baud") or 921600)
    env = r["pio_env"] or ""
    try:
        if agent_runner.is_busy():
            agent_runner.kill()
    except Exception as e:
        print(f"[tool] agent stop notice: {e}")
    try:
        release_agent_port(port=port)
    except Exception as e:
        print(f"[tool] release_agent_port notice: {e}")
    link = lino_tool.SerialLink(port, baud, env)
    if not link.reboot():
        raise Unavailable("The board did not restart (see the server log): is it plugged in, "
                          "and is the port right?")
    session = tool_session.ToolSession(r["robot"], link, "serial")
    if not _catch_window(session):
        link.close()
        raise Unavailable("The board did not enter the tool: its firmware may predate the tool "
                          "(flash the MCU first), or its tool_wait is 0.")
    expected_git = _expected_firmware_git(env)
    board_git = _board_git_from_lines(session._lines)
    if expected_git and not _git_matches(board_git, expected_git):
        if allow_reflash:
            link.close()
            print(f"[tool] firmware mismatch on {port}: board git={board_git or 'unknown'} "
                  f"!= expected {expected_git}; reflashing...")
            _reflash_board(r, port, wifi=False)
            return _open_serial(r, port, allow_reflash=False)
        if board_git:
            link.close()
            raise Unavailable(f"Board firmware still reports git={board_git} after "
                              f"reflash (expected {expected_git}).")
        print(f"[tool] post-reflash banner not captured on {port}; continuing into tool.")
    return session


def _open_wifi(r: dict, allow_reflash: bool = True):
    import lino_tool
    import mcu_env
    import wifi_boards
    env = r["env"]
    password = str(env.get("ota_password") or "")
    if not password:
        raise Unavailable("This Wi-Fi robot has no OTA password, so the board refuses the tool "
                          "over the network. Flash it once over USB (that sets one), or open "
                          "the tool on USB.")
    params, params_path = r["params"], r["params_path"]
    _, entry = wifi_boards.find_robot_board(
        r["robot"], port=int(env.get("syslog_port") or wifi_boards.syslog_port()),
        ping_port=int(env.get("ping_port") or wifi_boards.PING_PORT),
        mdns_name=mcu_env.robot_mdns_name(params, params_path),
        pinned_ip=mcu_env.robot_ip_for(params))
    ip = entry and entry.get("ip")
    if not ip:
        raise Unavailable(f"{r['robot']} is not on the network (no answer to a ping): is it "
                          "powered, and on the Wi-Fi its env names?")
    expected_git = _expected_firmware_git(r["pio_env"])
    board_git = str((entry or {}).get("git") or "").strip()
    if expected_git and not _git_matches(board_git, expected_git):
        if allow_reflash:
            print(f"[tool] Wi-Fi firmware mismatch on {ip}: board git={board_git or 'unknown'} "
                  f"!= expected {expected_git}; reflashing via OTA...")
            _reflash_board(r, str(r["tgt"].get("serial_port") or "/dev/ttyUSB0"), wifi=True)
            return _open_wifi(r, allow_reflash=False)
        raise Unavailable(f"Wi-Fi board firmware still reports git={board_git or 'unknown'} "
                          f"after OTA reflash (expected {expected_git}).")
    ping_port = int(env.get("ping_port") or 3233)
    if not lino_tool.request_tool_udp(ip, ping_port, password):
        raise Unavailable("The board refused or did not answer lino-tool (see the server log).")
    link = lino_tool.TcpLink(ip, int(env.get("term_port") or 2323), password)
    if not link.open():
        raise Unavailable("The board's tool terminal did not log in (busy, locked, or not up).")
    return tool_session.ToolSession(r["robot"], link, "wifi", ip=ip, ping_port=ping_port)




def _session_or_404(robot: str = ""):
    """The session the page holds. The page names its robot (the one the tool was opened
    for): resolving by the ACTIVE robot made STOP answer 404 once the header showed another
    robot, while the first one's wheel still turned."""
    if robot:
        if not cockpit_paths.valid_robot_name(robot):
            raise HTTPException(status_code=400, detail="robot: a robot's name")
        name = robot
    else:
        name = _robot()["robot"]
    s = tool_session.REGISTRY.get(name)
    if not s:
        raise HTTPException(status_code=404, detail=f"No tool session is open for {name}.")
    return s


def _env_base_command(r: dict, port: str = "") -> str:
    """The env-only write of app=base: 4 KB, no reflash. Over USB when the port is here,
    else over the air (flash_mcu decides; a Wi-Fi robot's OTA needs its password, which
    flash_mcu reads from the secrets itself)."""
    flash_script = os.path.join(REPO_ROOT, "scripts", "flash_mcu.py")
    env = mcu_identity.pio_env_for(r["pio_env"], "pico2")
    port = port or str(r["tgt"].get("serial_port") or "/dev/ttyACM0")
    baud = int(r["env"].get("baud") or 921600)
    return (f"python3 {flash_script} --env {shlex.quote(env)} --env-only "
            f"--port {shlex.quote(port)} --params {shlex.quote(r['params_path'])} "
            f"--app base --baud {baud}")


@app.get("/api/tool/state")
def api_tool_state():
    r = _robot()
    s = tool_session.REGISTRY.get(r["robot"])
    out = {"robot": r["robot"], "open": bool(s), "wifi": r["wifi"], "refusal": _refusal(r),
           "pio_env": r["pio_env"]}
    if s:
        out.update(s.describe())
    return out


@app.post("/api/tool/open")
async def api_tool_open(request: Request):
    data = await json_body(request)
    r = _robot()
    why = _refusal(r)
    if why:
        raise HTTPException(status_code=409, detail=why)
    # The tool restarts the board out of micro-ROS: under a running 1-Click that is a robot
    # losing its base mid-mission (and the pipeline then fights the tool for the port).
    import routes_hardware
    if routes_hardware.one_click_busy():
        raise HTTPException(status_code=409, detail="A 1-Click run is in progress: Abort it first "
                                                    "(the tool takes the board out of micro-ROS).")
    existing = tool_session.REGISTRY.get(r["robot"])
    if existing:
        return {"ok": True, "already": True, **existing.describe()}
    try:
        if r["sim"]:
            session = await _run_blocking(_open_sim, r)
        # A Wi-Fi robot goes over the air unless the page names a port that is really there
        # (a robot plugged in by USB on purpose). The page sends the flash card's port
        # selector whatever the link: /dev/ttyUSB0, absent on the tracked robot, refused its tool
        # with "is the board plugged in" (2026-10-16).
        elif r["wifi"] and not (data.get("port") and os.path.exists(str(data.get("port")))):
            session = await _run_blocking(_open_wifi, r)
        else:
            port = _serial_port(r, str(data.get("port") or ""))
            session = await _run_blocking(_open_serial, r, port)
    except Unavailable as e:
        raise HTTPException(status_code=409, detail=str(e))
    try:
        tool_session.REGISTRY.add(session)
    except RuntimeError as e:
        session.close()
        raise HTTPException(status_code=409, detail=str(e))
    return {"ok": True, **session.describe()}


async def _run_blocking(fn, *args):
    import asyncio
    return await asyncio.get_running_loop().run_in_executor(None, fn, *args)


@app.get("/api/tool/stream")
def api_tool_stream(robot: str = ""):
    s = _session_or_404(robot)
    wid = s.watch()

    def gen():
        try:
            yield "data: " + json.dumps({"watch": wid, **s.describe()}) + "\n\n"
            last = time.monotonic()
            while not s.closed:
                lines = s.drain(wid)
                for ln in lines:
                    yield "data: " + json.dumps({"line": ln}) + "\n\n"
                if time.monotonic() - last >= 1.0:
                    last = time.monotonic()
                    yield "data: " + json.dumps({"state": s.describe()}) + "\n\n"
                if not lines:
                    time.sleep(0.05)
            yield "data: " + json.dumps({"closed": True}) + "\n\n"
        finally:
            s.unwatch(wid)

    return StreamingResponse(gen(), media_type="text/event-stream",
                             headers={"Cache-Control": "no-cache", "X-Accel-Buffering": "no"})


@app.post("/api/tool/beat")
async def api_tool_beat(request: Request):
    data = await json_body(request)
    s = _session_or_404(str(data.get("robot") or ""))
    try:
        wid = int(data.get("watch"))
    except (TypeError, ValueError):
        raise HTTPException(status_code=400, detail="watch: the id the stream sent first")
    return {"ok": s.beat(wid)}


@app.post("/api/tool/cmd")
async def api_tool_cmd(request: Request):
    data = await json_body(request)
    s = _session_or_404(str(data.get("robot") or ""))
    try:
        sent, seq = s.send(str(data.get("line") or ""))
    except tool_session.Refused as e:
        raise HTTPException(status_code=400, detail=str(e))
    # Command and response: the board's own answer, or that none came (ACK_TIMEOUT_S).
    answer = await _run_blocking(s.wait_answer, seq)
    return {"ok": True, "sent": sent, "answers": s.acks_seen,
            "answer": answer or {"seq": seq, "kind": "none", "line": sent, "ok": None,
                                 "msg": "no answer"}}


@app.post("/api/tool/stop")
async def api_tool_stop(request: Request):
    data = await json_body(request)
    s = _session_or_404(str(data.get("robot") or ""))
    s.stop()
    return {"ok": True, "robot": s.robot}


@app.post("/api/tool/close")
def api_tool_close():
    r = _robot()
    s = tool_session.REGISTRY.get(r["robot"])
    if not s:
        return {"ok": True, "open": False}
    s.leave()
    time.sleep(1.0)
    # The Sim MCU's env is the temp file SimLink wrote for this session (it entered the tool
    # by LINO_NEXT_BOOT=tool): nothing boots from it again, so there is no board env to set.
    needs = s.needs_env_base() and s.kind != "sim"
    tool_session.REGISTRY.remove(r["robot"])
    out = {"ok": True, "open": False, "needs_env_base": needs}
    if needs:
        out["handle"] = actions.prepare(_env_base_command(r))
    return out


@app.post("/api/tool/env_base")
async def api_tool_env_base(request: Request):
    data = await json_body(request)
    r = _robot()
    port = str(data.get("port") or "")
    if port and (not _DEVICE.match(port) or ".." in port):
        raise HTTPException(status_code=400, detail="port: a /dev/ path")
    return {"handle": actions.prepare(_env_base_command(r, port))}
