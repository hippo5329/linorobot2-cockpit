"""Regression tests for the 2026-12-21 reviews' UI findings: the About modal's version
follows the build (nothing hardcodes an rc-... any more), the no-board banner calls a
robot sim by its MODE (a renamed Sim-MCU robot is never "a real robot", and the banner
names the robot the page actually has, not a hardcoded bare_sim), the MCU discovery card
says it is scanning until the bus names a board (no reference build's board as the
placeholder an ESP32-S3 robot then contradicts), and the 1-Click verdict's map path is
the user's (maps/<name>), never the container's own /ws/... path."""
import json
import os
import re
import shutil
import subprocess

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRONT = os.path.join(REPO_ROOT, "web", "frontend")
NODE = shutil.which("node") or shutil.which("nodejs")
needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")

PICK = ('const pick = (start) => { const a = src.indexOf(start); '
        'return src.slice(a, src.indexOf("\\n}\\n", a) + 3); };')


def node(tmp_path, name, script, arg):
    h = tmp_path / name
    h.write_text(script)
    out = subprocess.run([NODE, str(h), os.path.join(FRONT, "app-core.js"), json.dumps(arg)],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout.strip().splitlines()[-1])


# ---------------------------------------------------------------- the build version (P1)
def test_no_hardcoded_build_version_is_shipped():
    html = open(os.path.join(FRONT, "index.html")).read()
    assert "rc-20260927" not in html, "a hardcoded version never updates; release checks read it"
    assert 'id="about-build-version"' in html, "the About modal's version needs an id to be filled"
    core = open(os.path.join(FRONT, "app-core.js")).read()
    assert 'document.getElementById("about-build-version")' in core, \
        "loadGitInfo must fill the About modal from the same source as the header badge"


@needs_node
def test_the_version_text_keeps_rc_builds_readable(tmp_path):
    script = f"""
const src = require("fs").readFileSync(process.argv[2], "utf8");
{PICK}
eval(pick("function buildVersionText(") + `
const out = {{}};
for (const v of ["rc-20261221.1", "20261221.1", "v1.2.3", "1.2.3", "", null]) out[String(v)] = buildVersionText(v);
console.log(JSON.stringify(out));`);
"""
    h = tmp_path / "ver.js"
    h.write_text(script)
    out = subprocess.run([NODE, str(h), os.path.join(FRONT, "app-core.js")],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    got = json.loads(out.stdout.strip().splitlines()[-1])
    assert got["rc-20261221.1"] == "rc-20261221.1", "an rc build must not read vrc-..."
    assert got["20261221.1"] == "v20261221.1"
    assert got["v1.2.3"] == "v1.2.3" and got["1.2.3"] == "v1.2.3"
    assert got["null"] == "…" and got[""] == "…"


# ---------------------------------------------------------------- the sim banner (P1)
SIM_BANNER = f"""
const src = require("fs").readFileSync(process.argv[2], "utf8");
{PICK}
const scenario = JSON.parse(process.argv[3]);
const els = {{}};
const document = {{ getElementById: (id) => els[id] || (els[id] = {{ innerHTML: "", hidden: true, textContent: "" }}) }};
const state = {{ robot_name: scenario.robot, robots: [{{ name: scenario.robot, real: scenario.real }}], status: {{}} }};
function escapeHtml(v) {{ return String(v == null ? "" : v); }}
let noBoardBusy = false;
let userChoseController = true;   // the run's controller was picked: no auto-switching in play
let noBoardSwitchedFrom = null;
eval(pick("function isGeneratedRobot(") + pick("function activeRobot(") + pick("function activeRobotIsReal(") +
     pick("function isSimMcuRobot(") + pick("async function noBoardSwitch(") + `
(async () => {{
  await noBoardSwitch({{ board_on_bus: false, config: scenario.config }});
  console.log(JSON.stringify({{ html: els["hdr-no-board"].innerHTML }}));
}})();`);
"""


def sim_banner(tmp_path, robot, real, config):
    h = tmp_path / "sim.js"
    h.write_text(SIM_BANNER)
    out = subprocess.run([NODE, str(h), os.path.join(FRONT, "app-core.js"),
                          json.dumps({"robot": robot, "real": real, "config": config})],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout.strip().splitlines()[-1])["html"]


@needs_node
def test_a_renamed_sim_robot_is_not_called_a_real_robot(tmp_path):
    # The robot the user renamed from the Sim MCU: still sim (its 1-Click runs and passes
    # in sim), so the banner says "this is the Sim MCU robot" and names THIS robot.
    html = sim_banner(tmp_path, "my_sim_bot", False, {"base_controller": {"name": "sim"}})
    assert "my_sim_bot" in html and "Sim MCU" in html
    assert "real robot" not in html, "a sim robot is never refused as a real one"
    assert "bare_sim" not in html, "the banner names the active robot, not a hardcoded one"


@needs_node
def test_a_real_robot_with_no_board_is_still_told_so(tmp_path):
    html = sim_banner(tmp_path, "rover_design", True, {})
    assert "is a real robot" in html and "rover_design" in html


@needs_node
def test_the_sim_mcu_robot_names_itself(tmp_path):
    html = sim_banner(tmp_path, "bare_sim", False, {"base_controller": {"name": "sim"}})
    assert "bare_sim" in html and "Sim MCU" in html


# ---------------------------------------------------------------- the MCU discovery card (P1)
MCU_CARD = f"""
const src = require("fs").readFileSync(process.argv[2], "utf8");
{PICK}
const els = {{}};
const document = {{ getElementById: (id) => els[id] || (els[id] = {{ textContent: "", innerHTML: "", className: "", hidden: false, title: "" }}) }};
function escapeHtml(v) {{ return String(v == null ? "" : v); }}
function siliconOf(n) {{ return String(n || "").toLowerCase(); }}
eval(pick("function controllerIsOnboard(") + pick("function updateMcuDiscoveryCard(") + `
updateMcuDiscoveryCard(JSON.parse(process.argv[3]));
console.log(JSON.stringify({{
  name: els["base-detected-mcu-name"].textContent,
  desc: els["base-detected-mcu-desc"].innerHTML,
  pill: els["base-mcu-status-pill"].textContent,
  pillClass: els["base-mcu-status-pill"].className,
  badge: els["hdr-detected-mcu-badge"].textContent,
}}));`);
"""


def mcu_card(tmp_path, status):
    h = tmp_path / "mcu.js"
    h.write_text(MCU_CARD)
    out = subprocess.run([NODE, str(h), os.path.join(FRONT, "app-core.js"), json.dumps(status)],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout.strip().splitlines()[-1])


@needs_node
def test_the_card_scans_until_the_bus_names_a_board(tmp_path):
    got = mcu_card(tmp_path, {})
    assert got["name"] == "Scanning..." and got["badge"] == "Scanning..."
    assert got["pill"] == "Scanning..." and got["pillClass"] == "pill pill-unknown"
    assert "no board is named yet" in got["desc"]


@needs_node
def test_the_card_shows_the_board_the_bus_named(tmp_path):
    got = mcu_card(tmp_path, {
        "detected_mcu": "esp32s3", "detected_chip": "ESP32-S3", "mcu_detected": True,
        "ports": {"local_ports": [{"mcu_hint": "esp32s3", "vid": "303a", "pid": "1001",
                                    "path": "/dev/ttyACM0", "product": "USB JTAG/serial"}]}})
    assert got["name"] == "ESP32-S3", "the card names the board on the bus, not a reference build's"
    assert got["pill"] == "Online & Free" and got["pillClass"] == "pill pill-ok"
    assert "303a:1001" in got["desc"]


def test_the_landing_card_ships_no_board_as_its_placeholder():
    html = open(os.path.join(FRONT, "index.html")).read()
    span = re.search(r'id="base-detected-mcu-name"[^>]*>([^<]*)<', html)
    assert span, "the discovery card's name element is gone"
    assert "Scanning" in span.group(1), f"the card's placeholder names a board: {span.group(1)!r}"
    pill = re.search(r'id="base-mcu-status-pill"[^>]*>([^<]*)<', html)
    assert pill and "Scanning" in pill.group(1), "the card's pill must not claim a board is bound"


# ---------------------------------------------------------------- the map path (P1)
def test_the_maps_line_names_the_maps_directory_not_the_container(tmp_path, monkeypatch):
    import sys
    sys.path.insert(0, os.path.join(REPO_ROOT, "scripts"))
    import cockpit_paths
    import one_click_pipeline as ocp
    monkeypatch.setattr(cockpit_paths, "maps_dir", lambda: "/ws/maps")
    assert ocp.user_map_path("/ws/maps/one_click_map") == "maps/one_click_map"
    assert ocp.user_map_path("/ws/maps") == "maps"
    monkeypatch.setattr(cockpit_paths, "maps_dir", lambda: str(tmp_path / "maps"))
    assert ocp.user_map_path(str(tmp_path / "maps" / "garage")) == os.path.join("maps", "garage")
    # Anything outside the maps directory is the user's own path and stays as given.
    assert ocp.user_map_path("/var/tmp/other/garage") == "/var/tmp/other/garage"
    assert ocp.user_map_path("") == ""


@needs_node
def test_the_verdict_strips_the_containers_own_map_path(tmp_path):
    script = f"""
const src = require("fs").readFileSync(process.argv[2], "utf8");
{PICK}
eval(pick("function oneClickMapName(") + pick("function oneClickVerdict(") + `
const v = oneClickVerdict({{ scope: "full", savedMap: "" }}, 0, ["🎉 MAP SAVED: /ws/maps/garage.yaml / .pgm"]);
console.log(JSON.stringify({{ v, name: oneClickMapName("maps/garage.yaml") }}));`);
"""
    h = tmp_path / "map.js"
    h.write_text(script)
    out = subprocess.run([NODE, str(h), os.path.join(FRONT, "app-workflow.js")],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    got = json.loads(out.stdout.strip().splitlines()[-1])
    assert "/ws/" not in got["v"], f"the container's own path reached the verdict: {got['v']!r}"
    assert "maps/garage.yaml" in got["v"]
    assert got["name"] == "maps/garage.yaml"
