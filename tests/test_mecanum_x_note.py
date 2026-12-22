"""The Mecanum X-pattern note: a floating reminder for beginners that appears
whenever the active robot's base type is mecanum (#cfg-kinematics), hides for
2wd/4wd, is dismissed by its close button, and re-appears when the base type
changes (switch away and back, or another mecanum robot). It links to the wiki's
Mecanum X-Pattern Wheel Setup guide with target=_blank rel=noopener, and floats
bottom-right above the output dock without covering it."""
import json
import os
import shutil
import subprocess

import pytest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FRONT = os.path.join(REPO_ROOT, "web", "frontend")
NODE = shutil.which("node") or shutil.which("nodejs")
needs_node = pytest.mark.skipif(NODE is None, reason="node is not installed")

WIKI_LINK = ("https://github.com/hippo5329/linorobot2-cockpit/wiki/"
             "Building-a-Real-Robot#mecanum-x-pattern-wheel-setup")


def _read(name):
    with open(os.path.join(FRONT, name)) as fh:
        return fh.read()


# ---- the note as it sits in the page -------------------------------------------------------

def test_the_note_is_in_the_page_before_the_scripts_and_starts_hidden():
    html = _read("index.html")
    assert 'id="mecanum-x-note"' in html
    note = html[html.index('id="mecanum-x-note"'):]
    note = note[:note.index("</aside>")]
    assert "hidden" in note.split(">", 1)[0], "the note must start hidden"
    assert html.index('id="mecanum-x-note"') < html.index("<script"), \
        "the note must exist before the scripts bind at load"


def test_the_note_is_loaded_by_a_script_tag():
    assert '<script src="app-mecanum-note.js"></script>' in _read("index.html")


def test_the_note_links_to_the_wiki_guide_safely():
    html = _read("index.html")
    note = html[html.index('id="mecanum-x-note"'):]
    note = note[:note.index("</aside>")]
    assert f'href="{WIKI_LINK}"' in note
    link = note[note.index("<a "):]
    assert 'target="_blank"' in link and 'rel="noopener"' in link


def test_the_note_carries_the_one_sentence_tip():
    html = _read("index.html")
    note = html[html.index('id="mecanum-x-note"'):]
    note = note[:note.index("</aside>")]
    assert "Mount Mecanum wheels so the" in note
    assert "top rollers form an X" in note
    assert "An O-pattern breaks rotation and strafing." in note


def test_the_note_draws_the_x_pattern_with_the_right_wheel_tilts():
    # Top-down: FL \, FR /, RL /, RR \ -- the two diagonals cross at the centre.
    html = _read("index.html")
    note = html[html.index('id="mecanum-x-note"'):]
    note = note[:note.index("</aside>")]
    uses = [u for u in note.split("<use ") if u.startswith('href="#mn-wheel')]
    placed = {}
    for u in uses:
        href = u.split('"')[1]
        x = float(u.split('x="')[1].split('"')[0])
        y = float(u.split('y="')[1].split('"')[0])
        placed[(x, y)] = href
    assert placed[(16, 22)] == "#mn-wheel-backslash", "FL must tilt \" (backslash)"
    assert placed[(174, 22)] == "#mn-wheel-slash", "FR must tilt / (slash)"
    assert placed[(16, 92)] == "#mn-wheel-slash", "RL must tilt / (slash)"
    assert placed[(174, 92)] == "#mn-wheel-backslash", "RR must tilt \" (backslash)"
    # the backslash wheel's rollers run top-left to bottom-right, the slash's the other way
    assert '<line x1="3" y1="4" x2="27" y2="24"' in note
    assert '<line x1="3" y1="56" x2="27" y2="36"' in note


def test_the_note_floats_above_the_output_dock_and_under_the_banners():
    css = _read("style.css")
    rule = css[css.index(".mecanum-note {"):]
    rule = rule[:rule.index("}")]
    assert "position: fixed" in rule
    assert "var(--console-reserve)" in rule, "the note must clear the output dock"
    z = int(rule.split("z-index:")[1].split(";")[0])
    assert z < 1000, "the dock, token banner and toasts stay above the note"


# ---- the behaviour, run in node against a DOM stub -----------------------------------------

HARNESS = r"""
const fs = require("fs");
const src = fs.readFileSync(process.argv[2], "utf8");
const ops = JSON.parse(process.argv[3]);

const listeners = { change: [], interval: null, close: [] };
function el(value) {
  return {
    value, hidden: true,
    addEventListener(type, fn) { if (type === "change") listeners.change.push(fn); },
    querySelector() { return { addEventListener(type, fn) { if (type === "click") listeners.close.push(fn); } }; },
  };
}
const kine = el("2wd");
const note = el();
global.document = {
  readyState: "complete",
  getElementById(id) { return id === "cfg-kinematics" ? kine : id === "mecanum-x-note" ? note : null; },
  addEventListener() {},
};
global.state = { robot_name: "r1" };
global.setInterval = (fn) => { listeners.interval = fn; return 0; };

eval(src);

const out = [];
function tick() { if (listeners.interval) listeners.interval(); }
function record(label) { tick(); out.push([label, note.hidden]); }

record("initial 2wd");
for (const [op, arg] of ops) {
  if (op === "base") { kine.value = arg; for (const fn of listeners.change) fn(); }
  else if (op === "robot") global.state.robot_name = arg;
  else if (op === "close") { for (const fn of listeners.close) fn(); }
  record(op + (arg !== undefined ? ":" + arg : ""));
}
console.log(JSON.stringify({ out, changeBound: listeners.change.length > 0, closeBound: listeners.close.length > 0 }));
"""


def run_note(tmp_path, ops):
    h = tmp_path / "harness.js"
    h.write_text(HARNESS)
    out = subprocess.run(
        [NODE, str(h), os.path.join(FRONT, "app-mecanum-note.js"), json.dumps(ops)],
        capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
    return json.loads(out.stdout)


@needs_node
def test_the_note_shows_only_for_mecanum_and_re_arms(tmp_path):
    res = run_note(tmp_path, [
        ["base", "mecanum"],
        ["close"],
        ["base", "2wd"],
        ["base", "mecanum"],
        ["close"],
        ["robot", "r2"],
        ["close"],
    ])
    assert res["changeBound"] and res["closeBound"]
    labels = [label for (label, h) in res["out"]]
    assert labels == ["initial 2wd", "base:mecanum", "close", "base:2wd",
                      "base:mecanum", "close", "robot:r2", "close"], labels
    seen = [h for (_label, h) in res["out"]]
    assert seen == [True, False, True, True, False, True, False, True], seen


@needs_node
def test_a_dismissal_holds_while_the_same_mecanum_selection_stays(tmp_path):
    res = run_note(tmp_path, [["base", "mecanum"], ["close"], ["base", "mecanum"]])
    seen = [h for (_label, h) in res["out"]]
    # the last step re-selects the SAME value: no change event carries a new
    # selection, and the polled refresh must not re-show a dismissed note
    assert seen == [True, False, True, True], seen


@needs_node
def test_the_module_is_valid_javascript(tmp_path):
    out = subprocess.run([NODE, "--check", os.path.join(FRONT, "app-mecanum-note.js")],
                         capture_output=True, text=True, timeout=30)
    assert out.returncode == 0, out.stderr
