"""ledWrite() must not call digitalWrite() when the level is unchanged.

On a CYW43 board (led=64) digitalWrite() routes through
cyw43_arch_gpio_put(), which blocks ~70 ms per call on the RP2350. The
moveBase() brake check calls ledWrite(HIGH) every control cycle while no
/cmd_vel is arriving, so an uncached write capped the control loop at
~13 Hz (raw /odom/unfiltered and /imu/data both ~10 Hz, min gap 79 ms)
while the RP2040, whose gpio_put returns at once, ran ~37 Hz. Measured
with a temporary /diag_timing build on pico2w: digitalWrite(64) took
70,362 us per call, everything else in moveBase() was under 1 ms.
"""
import pathlib

MAIN = pathlib.Path(__file__).resolve().parents[1] / "firmware" / "src" / "main.cpp"


def test_led_write_skips_unchanged_level():
    src = MAIN.read_text()
    start = src.index("static inline void ledWrite(bool level)")
    end = src.index("\n}\n", start) + 3
    body = src[start:end]
    assert "static bool led_level" in body, "ledWrite must cache the last level"
    assert "if (level == led_level)" in body, "ledWrite must return early on a repeat"
    assert body.index("if (level == led_level)") < body.index("digitalWrite(led_pin"), (
        "the unchanged-level guard must come before digitalWrite()"
    )


def _function_body(src, signature):
    start = src.index(signature)
    end = src.index("\n}\n", start) + 3
    return src[start:end]


def test_cyw43_builds_disable_led_completely():
    """On PICO_CYW43_SUPPORTED (picow/pico2w) the LED must be disabled.

    The onboard LED hangs off the CYW43 radio chip; pinMode()/digitalWrite()
    to pin 64 route through cyw43_arch_gpio_put() and block ~70 ms on the
    RP2350. ledInit() must force led_pin = -1 before any pinMode() and
    ledWrite() must return before any digitalWrite(), even when LED_PIN or
    the env `led` key is set -- otherwise the control loop is capped.
    """
    src = MAIN.read_text()

    init = _function_body(src, "static inline void ledInit()")
    assert "#if defined(PICO_CYW43_SUPPORTED)" in init, "ledInit must guard on PICO_CYW43_SUPPORTED"
    assert "led_pin = -1" in init, "CYW43 ledInit must force led_pin = -1"
    assert init.index("#if defined(PICO_CYW43_SUPPORTED)") < init.index("pinMode(led_pin"), (
        "CYW43 guard must come before pinMode()"
    )
    assert init.index("led_pin = -1") < init.index("pinMode(led_pin"), (
        "led_pin = -1 must be set before any pinMode()"
    )

    write = _function_body(src, "static inline void ledWrite(bool level)")
    assert "#if defined(PICO_CYW43_SUPPORTED)" in write, "ledWrite must guard on PICO_CYW43_SUPPORTED"
    assert write.index("#if defined(PICO_CYW43_SUPPORTED)") < write.index("digitalWrite(led_pin"), (
        "CYW43 guard must come before digitalWrite()"
    )
    # The CYW43 branch itself (before #else) must contain no GPIO access.
    cyw43_branch = write.split("#else", 1)[0]
    assert "pinMode(" not in cyw43_branch and "digitalWrite(" not in cyw43_branch, (
        "CYW43 ledWrite branch must not touch GPIO"
    )
    # Non-CYW43 boards keep the level cache.
    assert "static bool led_level" in write.split("#else", 1)[1]

    # The sim wall indicator writes LED_PIN directly; it must be off on CYW43 too.
    assert "#if defined(LED_PIN) && (LED_PIN) >= 0 && !defined(PICO_CYW43_SUPPORTED)" in src, (
        "SIM_WALL_LED must be disabled on CYW43 builds"
    )
