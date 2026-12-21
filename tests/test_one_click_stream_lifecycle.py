"""The 1-Click run belongs to the SERVER, not to the stream that started it (P1 review,
2026-12-21): a client that goes away mid-run -- a closed tab, a refresh, the walkthrough
harness dying -- must not stop a moving robot; only an explicit POST
/api/workflow/one-click/stop does. The old design stopped the run on disconnect, because
a client that stopped reading would block the run on a full pipe; the server-owned buffer
and its drain thread remove that reason, and a reloaded page re-attaches (?attach=true)
to replay the run and rebuild the verdict from the options the server kept.

Tested against a REAL short-lived subprocess: the drain thread, the buffer and the stop
signal are the real ones, and a dropped watcher is simulated the way the ASGI server
drops one -- by closing the response generator."""
import inspect
import json
import os
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, "web", "backend"))

pytest.importorskip("fastapi", reason="the cockpit backend needs fastapi/uvicorn")
pytest.importorskip("httpx", reason="FastAPI's TestClient needs httpx")
os.environ["COCKPIT_AUTH"] = "off"
import core  # noqa: E402
import routes_hardware as rh  # noqa: E402
from fastapi.testclient import TestClient  # noqa: E402

# The "pipeline": a few lines of output, then a long wait to be signalled -- the shape of
# a run that is still driving when its watcher goes away.
SCRIPT = (
    "import time\n"
    "for i in range(3):\n"
    "    print(f'mission line {i}', flush=True)\n"
    "    time.sleep(0.02)\n"
    "print('MISSION READY', flush=True)\n"
    "time.sleep(120)\n"
)
REAL_POPEN = subprocess.Popen


def _reset():
    with rh._ONE_CLICK_LOCK:
        rh._ONE_CLICK.update(proc=None, reserved_at=None, state="idle", exit_code=None,
                             started_at=None, finished_at=None, robot=None, controller=None,
                             verdict=None)
        rh._ONE_CLICK["lines"].clear()
        rh._ONE_CLICK["seq"] = 0
        rh._ONE_CLICK["dropped"] = 0


@pytest.fixture
def mission(monkeypatch):
    """A real subprocess standing in for the pipeline. Whatever a test leaves behind is
    killed and the record wiped: no mission outlives the test that started it."""
    gens = []
    monkeypatch.setattr(rh.subprocess, "Popen",
                        lambda cmd, **kw: REAL_POPEN([sys.executable, "-c", SCRIPT], **kw))
    # The stop route also stops whatever stack the run left recorded; nothing here recorded one.
    monkeypatch.setattr(rh.robot_stack, "stop", lambda *a, **k: [])
    _reset()
    yield gens
    for gen in gens:
        try:
            gen.close()
        except Exception:
            pass
    proc = rh._ONE_CLICK.get("proc")
    if proc is not None and proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGKILL)
        except (ProcessLookupError, PermissionError):
            pass
        try:
            proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            pass
    if proc is not None:
        # Let the drain thread finish (it closes the record out) before the reset, so a
        # late append cannot land in the next test's run.
        deadline = time.time() + 5.0
        while time.time() < deadline and rh._ONE_CLICK.get("state") != "finished":
            time.sleep(0.05)
    _reset()


def start(mission, **kw):
    """The route's own response generator, as the server runs it: the slot is reserved
    at call time and the pipeline spawns on the first frame a client reads.
    StreamingResponse is unwrapped for the call so the test drives the SYNC generator
    directly -- Starlette's iterate_in_threadpool wrapper changes no semantics here,
    and closing the raw generator is exactly what the server does to a response whose
    client went away (GeneratorExit at the yield point)."""
    args = {}
    for name, p in inspect.signature(rh.stream_one_click_workflow).parameters.items():
        d = p.default
        args[name] = getattr(d, "default", d) if type(d).__name__ in ("Query", "FieldInfo") or hasattr(d, "json_schema_extra") else d
    args.update(kw)
    real_sr = rh.StreamingResponse
    rh.StreamingResponse = lambda gen, **k: SimpleNamespace(body_iterator=gen)
    try:
        resp = rh.stream_one_click_workflow(**args)
    finally:
        rh.StreamingResponse = real_sr
    gen = resp.body_iterator
    mission.append(gen)
    return gen


def read_until(gen, marker, timeout=30.0):
    deadline = time.time() + timeout
    for frame in gen:
        if marker in frame:
            return frame
        if time.time() > deadline:
            raise AssertionError(f"the stream never reached {marker!r}")
    raise AssertionError(f"the stream ended before {marker!r}")


def wait_for(predicate, timeout=10.0):
    deadline = time.time() + timeout
    while time.time() < deadline:
        if predicate():
            return True
        time.sleep(0.05)
    return False


def test_a_client_that_goes_away_does_not_stop_the_run(mission):
    gen = start(mission, controller="pico2", robot="robot1")
    read_until(gen, "MISSION READY")
    # The watcher goes away mid-mission: the server closes the response generator,
    # exactly as it does when a browser drops its stream.
    gen.close()
    time.sleep(1.0)  # long enough for the old kill-on-disconnect to have acted
    proc = rh._ONE_CLICK["proc"]
    assert proc is not None and proc.poll() is None, \
        "a dropped stream is not a Stop: the mission goes on (the old design killed it)"
    assert rh._ONE_CLICK["state"] == "running"
    assert rh.one_click_busy(), "the slot stays held while the mission goes on"
    # The run's log is the server's now: it does not need a reader to exist.
    assert rh._ONE_CLICK["seq"] >= 6, "the drain thread keeps the run's log"


def test_an_explicit_stop_signals_the_run(mission):
    gen = start(mission, controller="pico2", robot="robot1")
    read_until(gen, "MISSION READY")
    r = TestClient(core.app).post("/api/workflow/one-click/stop")
    assert r.status_code == 200, r.text
    assert r.json()["pipeline_stopped"] is True
    proc = rh._ONE_CLICK["proc"]
    assert wait_for(lambda: proc.poll() is not None), "Stop signals the run's own process group"
    assert wait_for(lambda: rh._ONE_CLICK.get("state") == "finished")
    assert rh._ONE_CLICK["exit_code"] is not None
    assert not rh.one_click_busy(), "the slot is free once the run is stopped"


def test_a_second_start_is_refused_while_a_watcherless_mission_goes_on(mission):
    gen = start(mission, controller="pico2", robot="robot1")
    read_until(gen, "MISSION READY")
    gen.close()
    time.sleep(0.2)
    r = TestClient(core.app).get("/api/workflow/one-click/stream?controller=pico2&robot=robot2")
    assert r.status_code == 409 and "already in progress" in r.json()["detail"], r.text


def test_status_and_attach_show_a_run_the_page_no_longer_owns(mission):
    gen = start(mission, controller="pico2", robot="robot1")
    read_until(gen, "MISSION READY")
    c = TestClient(core.app)
    st = c.get("/api/workflow/one-click/status").json()
    assert st["running"] and st["busy"] and st["state"] == "running"
    assert st["robot"] == "robot1" and st["controller"] == "pico2"
    assert st["lines"] >= 6 and st["exit_code"] is None
    # Stop it so the attach replay ends with `done`, the way a reloaded page sees it.
    assert c.post("/api/workflow/one-click/stop").json()["pipeline_stopped"] is True
    assert wait_for(lambda: rh._ONE_CLICK.get("state") == "finished")
    r = c.get("/api/workflow/one-click/stream?attach=true")
    assert r.status_code == 200, r.text
    assert "event: meta" in r.text and "MISSION READY" in r.text and "event: done" in r.text
    # The run's options ride in the meta event: a page that reloaded rebuilds its verdict.
    meta = next(json.loads(l[len("data: "):]) for l in r.text.splitlines()
                if l.startswith("data: ") and '"verdict"' in l)
    assert meta["robot"] == "robot1" and meta["verdict"]["scope"] == "full"


def test_attach_without_a_run_is_refused(mission):
    r = TestClient(core.app).get("/api/workflow/one-click/stream?attach=true")
    assert r.status_code == 409 and "attach" in r.json()["detail"].lower(), r.text
