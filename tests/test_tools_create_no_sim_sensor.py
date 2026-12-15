"""The tools run on a real robot, and nothing simulated stands in for a part they cannot find.

User, 2026-10-12: "tools are for real robots, no sim devices should be used", and
"sensors should be auto-detect".

createIMU()/createMAG() hand `base` a simulated part for `sim` or a name they do not know.
The tools went through the same factories: on a mecanum robot with `mag: none`,
test_sensors printed "[+] Magnetometer initialized successfully" and streamed a simulated
field, and with `imu: none` test_acc reported a simulated IMU's acceleration as IMU ACC.
Now toolSelect() sets the env real-only (envSetRealOnly) for a tool -- never for `base`,
which returns before the tool loop -- the factories return NULL for
anything but a real chip's driver, the battery and barometer models stay off, and every
tool asks the bus first (i2cProbeSelect), so `auto` is the chip that answered or none.
test_sensors also prints RANGE none for a sonar that is not fitted (it printed the seeded
max range, 4.84 m, as if clear).
"""
import glob
import os
import re

import pytest
import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIB = os.path.join(REPO_ROOT, "firmware", "common", "lib")
TOOLS_DIR = os.path.join(REPO_ROOT, "firmware", "src", "tools")
FACTORY = os.path.join(LIB, "sensor_factory", "sensor_factory.cpp")


def _read(path):
    with open(path, encoding="utf-8") as f:
        return f.read()


def _src(name):
    return _read(os.path.join(TOOLS_DIR, name + ".cpp"))


def _func(src, signature):
    m = re.search(re.escape(signature) + r"\s*\{(.*?)\n\}", src, re.S)
    assert m, f"{signature} not found"
    return m.group(1)


def test_tool_select_sets_real_only_before_starting_a_tool():
    body = _func(_src("tools"), "AppMode toolSelect(void)")
    tool = body[:body.index("return APP_TOOL;")]
    assert "envSetRealOnly(!toolWalk());" in tool[tool.index("if (next == NEXT_BOOT_TOOL)"):]


def test_the_boot_window_turns_real_only_when_it_enters_the_tool():
    body = _func(_src("tools"), "bool toolEscape(void)")
    tail = body[body.index("if (!enter)"):]
    assert tail.index("return false;") < tail.index("envSetRealOnly(!toolWalk());") < tail.index("return true;")


def test_base_never_turns_real_only():
    """rc-20261012.2: base reached envSetRealOnly(), createIMU("sim") returned NULL to
    main.cpp, and every MCU faulted seconds into each micro-ROS session (4 sessions in
    45 s, the board re-enumerating between them). Every envSetRealOnly(true) in
    toolSelect() leads to `return APP_TOOL`, never to `return APP_BASE`."""
    body = _func(_src("tools"), "AppMode toolSelect(void)")
    # every path but the restart flag's ends in base, past nothing of the tool's
    base = body[body.index("return APP_TOOL;"):]
    assert "envSetRealOnly" not in base and base.rstrip().endswith("return APP_BASE;")
    for m in re.finditer(r"envSetRealOnly\(true\);", body):
        nxt = re.search(r"return (APP_\w+);", body[m.end():])
        assert nxt and nxt.group(1) == "APP_TOOL", "a path through envSetRealOnly ends in base"
    # Only tools.cpp (for tool mode) and main.cpp (strictly when !sim_wheels,
    # so real-wheel robots never instantiate simulated sensors) may set real-only.
    sources = [f for d in ("src", "common") for ext in ("*.c", "*.cpp", "*.h")
               for f in glob.glob(os.path.join(REPO_ROOT, "firmware", d, "**", ext), recursive=True)]
    setters = [f for f in sources if "envSetRealOnly(!toolWalk());" in _read(f) or "envSetRealOnly(true)" in _read(f)]
    assert sorted(os.path.basename(f) for f in setters) == ["main.cpp", "tools.cpp"]
    main_src = _read(os.path.join(REPO_ROOT, "firmware", "src", "main.cpp"))
    assert "if (!sim_wheels)" in main_src and "envSetRealOnly(true);" in main_src


@pytest.mark.parametrize("kind", ["IMU", "MAG"])
def test_factory_makes_nothing_simulated_when_real_only(kind):
    body = _func(_read(FACTORY), f"{kind}Interface *create{kind}(const char *name)")
    real_only = body[body.index("if (envRealOnly())"):body.index("return NULL;")]
    # The table lookup skips the simulated row, and the fallback is NULL, not new Sim*.
    assert f'strcasecmp({kind}_TABLE[i].name, "sim") != 0' in real_only
    assert "new Sim" not in real_only
    assert body.index("if (envRealOnly())") < body.index(f"return new Sim{kind}();")


@pytest.mark.parametrize("path,key", [("battery/battery.cpp", "sim_battery"), ("env/env.cpp", "sim_env")])
def test_battery_and_barometer_models_stay_off_in_a_tool(path, key):
    src = _read(os.path.join(LIB, path))
    assert re.search(r's_sim = !envRealOnly\(\) && envFlag\("%s"' % key, src), path


def test_the_tool_asks_the_bus_before_creating():
    """One place builds the tool's sensors (tool_hw.cpp), by base's probe and rule."""
    src = _src("tool_hw")
    probe = src.index("i2cProbeSelect(&imu_name, &mag_name);")
    # the bus branch's create (the Sim MCU's walkthrough branch comes first, toolWalk())
    assert probe < src.rindex("createIMU(imu_name)")
    assert probe < src.rindex("createMAG(mag_name)")


@pytest.mark.parametrize("tool", ["test_sensors", "test_acc", "test_motors", "i2c_detect"])
def test_no_command_builds_its_own_sensors(tool):
    src = _src(tool)
    assert "createIMU(" not in src and "createMAG(" not in src, f"{tool} builds a sensor again"


@pytest.mark.parametrize("kind", ["IMU", "MAG"])
def test_every_create_is_null_checked(kind):
    src = _src("tool_hw")
    var = kind.lower()
    calls = [m.end() for m in re.finditer(r"create%s\(%s_name\)" % (kind, var), src)]
    assert calls, f"the tool creates no {kind}"
    for end in calls:
        assert src[end:end + 2] == "))", f"create{kind}() result used unchecked"
    assert "sensorFitted(" not in src


@pytest.mark.parametrize("tool", ["test_sensors", "test_acc"])
def test_reads_are_guarded(tool):
    src = _src(tool)
    for m in re.finditer(r"\b(imu|mag)->getData\(\)", src):
        line_start = src.rfind("\n", 0, m.start())
        ctx = src[max(0, line_start - 300):m.start()]
        assert re.search(r"if \(!?%s\b|if \(%s\)|!%s \|\|" % ((m.group(1),) * 3), ctx), \
            f"{tool}: {m.group(0)} at {m.start()} without a null check"


def test_test_sensors_prints_range_none_without_a_sonar():
    src = _src("test_sensors")
    assert "RANGE: none" in src and "rangePresent()" in src


def test_test_acc_says_none_without_an_imu():
    assert 'IMU ACC none (no IMU)' in _src("test_acc")


def test_reference_designs_leave_add_on_sensors_to_the_bus():
    # A design names only what is soldered on its board; everything else is AUTO, so a
    # chip the user adds is found and an empty bus is none. `NONE` would stop the probe.
    for path in glob.glob(os.path.join(REPO_ROOT, "config", "reference", "*_config.yaml")):
        sensors = (yaml.safe_load(_read(path)).get("base_controller") or {}).get("sensors") or {}
        for field in ("imu", "mag", "current", "env"):
            if field in sensors:
                assert str(sensors[field]).upper() != "NONE", f"{os.path.basename(path)}: {field} NONE"


def test_the_walkthrough_mode_is_the_sim_mcus_only():
    """User, 2026-10-14: "allow sim mcu walk mode, we need to test our web ui and tool command",
    then "only for sim mcu, no other real mcu". toolWalk() is false on every board -- it is
    compiled true only into the host build -- and only the Sim MCU's own session writes the
    key: no config, no flash and no bench tool can put a board's tool on simulated parts."""
    src = _src("tools")
    fn = _func(src, "bool toolWalk(void)")
    assert re.sub(r"\s+", " ", fn).strip() == \
        '#if defined(LINO_HOST) return envInt("tool_walk", 0) == 1; #else return false; #endif'
    # every relaxation of real-only goes through toolWalk()
    assert "envSetRealOnly(false)" not in src
    assert "if (toolWalk()) return NULL;" in _func(src, "static const char *simulatedFor(const char *cmd)")
    # the writer: the Sim MCU's link (lino_tool.SimLink), and nothing that writes a board's env
    writers = []
    for root in ("scripts", os.path.join("web", "backend")):
        for f in glob.glob(os.path.join(REPO_ROOT, root, "*.py")):
            if "tool_walk" in _read(f):
                writers.append(os.path.relpath(f, REPO_ROOT))
    assert writers == [os.path.join("scripts", "lino_tool.py")]
    lt = _read(os.path.join(REPO_ROOT, "scripts", "lino_tool.py"))
    simlink = lt[lt.index("class SimLink"):lt.index("# ------------------------------------------------------------- driving it")
                 if "# ------------------------------------------------------------- driving it" in lt
                 else lt.index("def pump(")]
    assert '"tool_walk": "1"' in simlink and 'COCKPIT_TOOL_SIM_WALK' in simlink
    assert "host_firmware.binary()" in simlink        # the host build, never a board
