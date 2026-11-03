from pathlib import Path
import re


ROOT = Path(__file__).resolve().parents[1]
HEADER = ROOT / "Core" / "Inc" / "task5_indicators.h"

AUTO_STATE_IDLE = 0
AUTO_STATE_WAIT_PI = 1
AUTO_STATE_PROBE = 2
AUTO_STATE_DUAL = 3
AUTO_STATE_TRACK = 4
AUTO_STATE_LOCKED = 5
AUTO_STATE_ERROR = 6


def _constants() -> dict[str, int]:
    text = HEADER.read_text(encoding="ascii")
    pairs = re.findall(
        r"^#define\s+(TASK5_[A-Z0-9_]+)\s+"
        r"(0[xX][0-9A-Fa-f]+|[0-9]+)(?:UL|U)?$",
        text,
        flags=re.MULTILINE,
    )
    return {name: int(value, 0) for name, value in pairs}


C = _constants()
LED0 = C["TASK5_INDICATOR_LED0"]
LED1 = C["TASK5_INDICATOR_LED1"]
BUZZER = C["TASK5_INDICATOR_BUZZER"]


def pattern(page_active: bool, state: int, elapsed_ms: int) -> int:
    if not page_active:
        return 0
    if state in (AUTO_STATE_WAIT_PI, AUTO_STATE_PROBE,
                 AUTO_STATE_DUAL, AUTO_STATE_TRACK):
        phase = elapsed_ms // C["TASK5_BUSY_BLINK_HALF_MS"]
        return LED0 if phase % 2 == 0 else 0
    if state == AUTO_STATE_LOCKED:
        phase = elapsed_ms % C["TASK5_LOCK_BLINK_PERIOD_MS"]
        led_second_start = (
            C["TASK5_LOCK_BLINK_ON_MS"] + C["TASK5_LOCK_BLINK_GAP_MS"]
        )
        led_second_end = (
            2 * C["TASK5_LOCK_BLINK_ON_MS"] + C["TASK5_LOCK_BLINK_GAP_MS"]
        )
        result = LED1 if (
            phase < C["TASK5_LOCK_BLINK_ON_MS"]
            or led_second_start <= phase < led_second_end
        ) else 0
        beep_second_start = (
            C["TASK5_LOCK_BEEP_ON_MS"] + C["TASK5_LOCK_BLINK_GAP_MS"]
        )
        beep_second_end = (
            2 * C["TASK5_LOCK_BEEP_ON_MS"] + C["TASK5_LOCK_BLINK_GAP_MS"]
        )
        if (elapsed_ms < C["TASK5_LOCK_BEEP_ON_MS"]
                or beep_second_start <= elapsed_ms < beep_second_end):
            result |= BUZZER
        return result
    if state == AUTO_STATE_ERROR:
        phase = elapsed_ms // C["TASK5_ERROR_BLINK_HALF_MS"]
        result = LED0 if phase % 2 == 0 else LED1
        if elapsed_ms < C["TASK5_ERROR_BEEP_MS"]:
            result |= BUZZER
        return result
    return 0


def test_outputs_are_off_outside_task5():
    for state in range(AUTO_STATE_IDLE, AUTO_STATE_ERROR + 1):
        for elapsed_ms in (0, 120, 250, 600, 1200, 10000):
            assert pattern(False, state, elapsed_ms) == 0


def test_busy_state_blinks_led_without_sound():
    for state in (AUTO_STATE_WAIT_PI, AUTO_STATE_PROBE,
                  AUTO_STATE_DUAL, AUTO_STATE_TRACK):
        assert pattern(True, state, 0) == LED0
        assert pattern(True, state, 249) == LED0
        assert pattern(True, state, 250) == 0
        assert pattern(True, state, 500) == LED0
        assert pattern(True, state, 500) & BUZZER == 0


def test_locked_state_double_chirps_once_and_keeps_flashing():
    assert pattern(True, AUTO_STATE_LOCKED, 0) == LED1 | BUZZER
    assert pattern(True, AUTO_STATE_LOCKED, 119) == LED1 | BUZZER
    assert pattern(True, AUTO_STATE_LOCKED, 120) == LED1
    assert pattern(True, AUTO_STATE_LOCKED, 150) == 0
    assert pattern(True, AUTO_STATE_LOCKED, 270) == BUZZER
    assert pattern(True, AUTO_STATE_LOCKED, 300) == LED1 | BUZZER
    assert pattern(True, AUTO_STATE_LOCKED, 390) == LED1
    assert pattern(True, AUTO_STATE_LOCKED, 450) == 0
    assert pattern(True, AUTO_STATE_LOCKED, 1200) == LED1
    assert pattern(True, AUTO_STATE_LOCKED, 1200) & BUZZER == 0


def test_error_state_alternates_leds_and_long_chirps_once():
    assert pattern(True, AUTO_STATE_ERROR, 0) == LED0 | BUZZER
    assert pattern(True, AUTO_STATE_ERROR, 249) == LED0 | BUZZER
    assert pattern(True, AUTO_STATE_ERROR, 250) == LED1 | BUZZER
    assert pattern(True, AUTO_STATE_ERROR, 599) == LED0 | BUZZER
    assert pattern(True, AUTO_STATE_ERROR, 600) == LED0
    assert pattern(True, AUTO_STATE_ERROR, 750) == LED1
