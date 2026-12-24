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
