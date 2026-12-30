"""Settings for every non-drivetrain motor, read from deploy/motors.json.

How it works:
  - Each subsystem passes its motors to register(). The motor's entry is found
    in motors.json by CAN bus + CAN ID and applied right away. "name" in the
    file is only a label for people and console messages.
  - Each time the robot is enabled, robot.py calls applyAll(), which reads the
    file again and re-configures the motors whose settings changed. So to tune:
    disable, edit the file on the robot over SSH, enable.
  - A mistake in the file never crashes the robot code. It is printed and shown
    as an alert on the dashboard, and the motor keeps its last good settings.
    If it has none yet (bad file at startup), the motor is locked at zero
    output until the file is fixed and the robot is enabled again.

Usage:

    from tuning import motorConfigs

    self.motor = TalonFX(21, CANBus(CANBuses.mechanisms))
    motorConfigs.register(self.motor)

Settings that aren't in the file (e.g. continuous wrap) go in a base config:

    base = freshConfig(configs.TalonFXConfiguration)
    base.closed_loop_general.continuous_wrap = True
    motorConfigs.register(self.motor, base)

README.md explains every field in the file. The swerve is not configured here.
"""

import copy
import json
import math
from pathlib import Path
from typing import Any

from phoenix6 import configs, signals
from phoenix6.hardware import CANcoder, TalonFX
from wpiutil import Alert

from phoenixConfigs import freshConfig

FILE = Path(__file__).parent.parent / "deploy" / "motors.json"

# Field name -> (min, max), from the Phoenix 6 docs
_NUMBERS = {
    "kP": (0, math.inf),
    "kI": (0, math.inf),
    "kD": (0, math.inf),
    "kS": (-128, 127),
    "kV": (0, math.inf),
    "kA": (0, math.inf),
    "kG": (-128, 127),
    "gearRatio": (0.001, 1000),
    "statorCurrentLimit": (0, 800),
    "supplyCurrentLimit": (0, 800),
    "motionMagicVelocity": (0, 9999),
    "motionMagicAcceleration": (0, 9999),
    "motionMagicJerk": (0, 9999),
}
_CHOICES = {
    "gravityType": {
        "elevator": signals.GravityTypeValue.ELEVATOR_STATIC,
        "arm": signals.GravityTypeValue.ARM_COSINE,
    },
    "neutralMode": {
        "brake": signals.NeutralModeValue.BRAKE,
        "coast": signals.NeutralModeValue.COAST,
    },
    "inverted": {
        False: signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE,
        True: signals.InvertedValue.CLOCKWISE_POSITIVE,
    },
}
_SOFT_LIMITS = ("forwardSoftLimit", "reverseSoftLimit")
_OPTIONAL_NUMBERS = (*_SOFT_LIMITS, "startPosition")  # a number, or null for off
_SETTINGS = (*_NUMBERS, *_CHOICES, *_OPTIONAL_NUMBERS, "cancoder")

# Fields inside "cancoder": {...}
_CANCODER_NUMBERS = {
    "offset": (-1, 1),
    "gearRatio": (0.001, 1000),
    "discontinuityPoint": (0, 1),
}
_CANCODER_SETTINGS = ("canid", "inverted", *_CANCODER_NUMBERS)
_LABELS = ("canbus", "canid", "name")

_Key = tuple[str, int]  # (CAN bus name, CAN ID)


class _Motor:
    """A registered motor and the settings it is currently running."""

    def __init__(self, motor: TalonFX, base: configs.TalonFXConfiguration) -> None:
        self.motor = motor
        self.base = base
        self.applied: dict[str, Any] | None = None  # None: never configured


_motors: dict[_Key, _Motor] = {}
_alert: Alert | None = None
_shownProblems: list[str] = []


def register(motor: TalonFX, base: configs.TalonFXConfiguration | None = None) -> None:
    """Configure a motor from motors.json, now and on every enable.

    :param motor: the motor; its CAN bus and ID pick the entry in the file
    :param base: settings the file doesn't cover. Create it with freshConfig().
    """
    key = (motor.network.name, motor.device_id)
    if base is None:
        base = freshConfig(configs.TalonFXConfiguration)
    registered = _motors[key] = _Motor(motor, base)

    entries, keyedProblems = _readFile()
    if key in entries:
        problems = _apply(key, registered, *entries[key], timeout=0.25)
    else:
        # Only this motor's problems matter here; applyAll() checks the whole file
        problems = [text for problemKey, text in keyedProblems if problemKey in (key, None)]
        problems = problems or [_missingEntry(key)]

    if registered.applied is None:
        status = motor.configurator.apply(_lockedConfig(), 0.25)
        result = "locked at zero output" if status.is_ok() else f"NOT configured ({status.name})"
        problems.append(f"{_describe(key)} is {result} until this is fixed")
    # Add to what's shown, so a good motor doesn't hide an earlier bad one
    _report(_shownProblems + [p for p in problems if p not in _shownProblems])


def applyAll() -> None:
    """Re-read motors.json and update the motors whose settings changed.

    Called by robot.py when the robot is enabled. When nothing changed, this
    only reads the file and sends nothing over CAN.
    """
    entries, keyedProblems = _readFile()
    problems = [text for _, text in keyedProblems]
    badKeys = {key for key, _ in keyedProblems}

    for key, registered in _motors.items():
        if key in entries:
            # Short timeout: a disconnected motor shouldn't stall the enable
            problems += _apply(key, registered, *entries[key], timeout=0.1)
        elif key not in badKeys and None not in badKeys:
            problems.append(_missingEntry(key))
    for key in entries.keys() - _motors.keys():
        problems.append(f"{_describe(key, entries[key][0])} isn't used by any subsystem; check its canbus and canid")
    _report(problems)


# ------------------------------------------------------------ reading the file


def _readFile() -> tuple[dict[_Key, tuple[str, dict[str, Any]]], list[tuple[_Key | None, str]]]:
    """Read and check the file.

    :returns: the valid entries as {key: (name, settings)}, and the problems as
              (key, text), where key is None if it isn't known which motor
              the problem belongs to
    """
    try:
        data = json.loads(FILE.read_text(encoding="utf-8"), object_pairs_hook=_noDuplicates)
    except json.JSONDecodeError as e:
        return {}, [(None, f"line {e.lineno}: {e.msg} (also check the line above it)")]
    except (OSError, ValueError) as e:
        return {}, [(None, str(e))]
    if not isinstance(data, list):
        return {}, [(None, "the file must be a list: [ {...}, {...} ]")]

    entries: dict[_Key, tuple[str, dict[str, Any]]] = {}
    problems: list[tuple[_Key | None, str]] = []
    seen: set[_Key] = set()
    for number, entry in enumerate(data, start=1):
        if (
            not isinstance(entry, dict)
            or type(entry.get("canid")) is not int
            or not isinstance(entry.get("canbus"), str)
        ):
            problems.append((None, f'motor #{number} in the file needs a "canbus" like "can_s1" and a whole-number "canid"'))
            continue
        key = (entry["canbus"], entry["canid"])
        name = str(entry.get("name", ""))
        errors = _check(entry)
        if key in seen:
            entries.pop(key, None)  # can't tell which one is right, so use neither
            errors = ["is in the file more than once"]
        seen.add(key)
        if errors:
            problems.append((key, f"{_describe(key, name)}: {'; '.join(errors)}"))
        else:
            entries[key] = (name, {field: entry[field] for field in _SETTINGS})
    return entries, problems


def _noDuplicates(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    """Reject a repeated field; json would silently use the last one."""
    result = dict(pairs)
    if len(result) != len(pairs):
        names = [name for name, _ in pairs]
        repeated = sorted({name for name in names if names.count(name) > 1})
        raise ValueError(f"{', '.join(repeated)} is written twice for the same motor")
    return result


def _isNumber(value: Any) -> bool:
    # bool counts as an int in Python, so rule it out
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def _check(entry: dict[str, Any]) -> list[str]:
    """Everything wrong with one motor's entry."""
    errors = _checkFields(entry, _SETTINGS, _LABELS) + _checkNumbers(entry, _NUMBERS)
    for field, choices in _CHOICES.items():
        value = entry.get(field)
        # The type check stops 0 and 1 from matching false and true
        if field in entry and not any(type(value) is type(c) and value == c for c in choices):
            errors.append(f"{field} must be {' or '.join(json.dumps(c) for c in choices)}")
    for field in _OPTIONAL_NUMBERS:
        if entry.get(field) is not None and not _isNumber(entry[field]):
            errors.append(f"{field} must be a number or null")

    forward, reverse = (entry.get(field) for field in _SOFT_LIMITS)
    if _isNumber(forward) and _isNumber(reverse) and reverse >= forward:
        errors.append("reverseSoftLimit must be less than forwardSoftLimit")

    cancoder = entry.get("cancoder")
    if isinstance(cancoder, dict):
        errors += [f"cancoder: {error}" for error in _checkCancoder(cancoder)]
        if entry.get("startPosition") is not None:
            errors.append("startPosition must be null when there is a cancoder (its offset sets the zero)")
    elif cancoder is not None:
        errors.append("cancoder must be null or {...}")
    return errors


def _checkCancoder(cancoder: dict[str, Any]) -> list[str]:
    errors = _checkFields(cancoder, _CANCODER_SETTINGS) + _checkNumbers(cancoder, _CANCODER_NUMBERS)
    if "canid" in cancoder and type(cancoder["canid"]) is not int:
        errors.append("canid must be a whole number")
    if "inverted" in cancoder and type(cancoder["inverted"]) is not bool:
        errors.append("inverted must be false or true")
    return errors


def _checkFields(
    entry: dict[str, Any], required: tuple[str, ...], optional: tuple[str, ...] = ()
) -> list[str]:
    errors = [f"missing {field}" for field in required if field not in entry]
    # Catches typos, e.g. "kp" (capitals matter)
    errors += [f'unknown field "{field}"' for field in entry if field not in required + optional]
    return errors


def _checkNumbers(entry: dict[str, Any], ranges: dict[str, tuple[float, float]]) -> list[str]:
    errors = []
    for field, (low, high) in ranges.items():
        if field in entry and not (_isNumber(entry[field]) and low <= entry[field] <= high):
            limits = f"{low} or more" if high == math.inf else f"from {low} to {high}"
            errors.append(f"{field} must be a number {limits}")
    return errors


# -------------------------------------------------------- configuring the motor


def _apply(
    key: _Key, registered: _Motor, name: str, settings: dict[str, Any], timeout: float
) -> list[str]:
    """Send the settings to the motor if they changed. Returns any problems."""
    old = registered.applied
    if settings == old:
        return []

    # On any failure below, `applied` isn't updated, so the next enable tries again
    motor, cancoder = registered.motor, settings["cancoder"]
    if cancoder is not None and (old is None or cancoder != old["cancoder"]):
        # Before the motor, so the motor never follows a CANcoder with wrong settings
        status = CANcoder(cancoder["canid"], motor.network).configurator.apply(
            _buildCancoderConfig(cancoder), timeout
        )
        if not status.is_ok():
            return [f"{_describe(key, name)}: could not configure CANcoder {cancoder['canid']} ({status.name})"]
    status = motor.configurator.apply(_buildConfig(registered.base, settings), timeout)
    if status.is_ok() and old is None and settings["startPosition"] is not None:
        # Only the first time: later, the mechanism has moved away from its start
        status = motor.set_position(settings["startPosition"], timeout)
    if not status.is_ok():
        return [f"{_describe(key, name)}: could not configure the motor ({status.name})"]

    registered.applied = settings
    if old is None:
        print(f"[Motors] {_describe(key, name)}: configured", flush=True)
    else:
        print(f"[Motors] {_describe(key, name)}: {', '.join(_changes(old, settings))}", flush=True)
    return []


def _changes(old: dict[str, Any], new: dict[str, Any], prefix: str = "") -> list[str]:
    """What changed, e.g. ["kP 2.0 -> 3.5", "cancoder.offset 0.1 -> 0.12"]."""
    changes = []
    for field, value in new.items():
        if old[field] == value:
            continue
        if isinstance(value, dict) and isinstance(old[field], dict):
            changes += _changes(old[field], value, f"{field}.")
        else:
            note = " (used when the robot code restarts)" if field == "startPosition" else ""
            changes.append(f"{prefix}{field} {old[field]} -> {value}{note}")
    return changes


def _buildCancoderConfig(c: dict[str, Any]) -> configs.CANcoderConfiguration:
    config = freshConfig(configs.CANcoderConfiguration)
    config.magnet_sensor.magnet_offset = c["offset"]
    config.magnet_sensor.absolute_sensor_discontinuity_point = c["discontinuityPoint"]
    config.magnet_sensor.sensor_direction = (
        signals.SensorDirectionValue.CLOCKWISE_POSITIVE
        if c["inverted"]
        else signals.SensorDirectionValue.COUNTER_CLOCKWISE_POSITIVE
    )
    return config


def _buildConfig(
    base: configs.TalonFXConfiguration, s: dict[str, Any]
) -> configs.TalonFXConfiguration:
    """The base config with the file's settings on top."""
    config = copy.deepcopy(base)

    gains = config.slot0
    gains.k_p, gains.k_i, gains.k_d = s["kP"], s["kI"], s["kD"]
    gains.k_s, gains.k_v, gains.k_a, gains.k_g = s["kS"], s["kV"], s["kA"], s["kG"]
    gains.gravity_type = _CHOICES["gravityType"][s["gravityType"]]

    config.motor_output.inverted = _CHOICES["inverted"][s["inverted"]]
    config.motor_output.neutral_mode = _CHOICES["neutralMode"][s["neutralMode"]]

    cancoder = s["cancoder"]
    if cancoder is None:
        config.feedback.sensor_to_mechanism_ratio = s["gearRatio"]
    else:
        # Fused = CANcoder for the true angle + rotor for speed. It needs a Pro
        # license; without one, Phoenix falls back to the CANcoder alone.
        config.feedback.feedback_sensor_source = signals.FeedbackSensorSourceValue.FUSED_CANCODER
        config.feedback.feedback_remote_sensor_id = cancoder["canid"]
        config.feedback.sensor_to_mechanism_ratio = cancoder["gearRatio"]
        config.feedback.rotor_to_sensor_ratio = s["gearRatio"] / cancoder["gearRatio"]

    limits = config.current_limits
    limits.stator_current_limit = s["statorCurrentLimit"]
    limits.stator_current_limit_enable = True
    limits.supply_current_limit = s["supplyCurrentLimit"]
    limits.supply_current_limit_enable = True

    soft = config.software_limit_switch
    soft.forward_soft_limit_enable = s["forwardSoftLimit"] is not None
    soft.forward_soft_limit_threshold = s["forwardSoftLimit"] or 0
    soft.reverse_soft_limit_enable = s["reverseSoftLimit"] is not None
    soft.reverse_soft_limit_threshold = s["reverseSoftLimit"] or 0

    config.motion_magic.motion_magic_cruise_velocity = s["motionMagicVelocity"]
    config.motion_magic.motion_magic_acceleration = s["motionMagicAcceleration"]
    config.motion_magic.motion_magic_jerk = s["motionMagicJerk"]
    return config


def _lockedConfig() -> configs.TalonFXConfiguration:
    """A config that allows no output in any control mode.

    Used when a motor has no valid settings: running it without the right
    direction and current limits could break the mechanism.
    """
    config = freshConfig(configs.TalonFXConfiguration)
    config.motor_output.neutral_mode = signals.NeutralModeValue.BRAKE
    config.motor_output.peak_forward_duty_cycle = 0
    config.motor_output.peak_reverse_duty_cycle = 0
    config.voltage.peak_forward_voltage = 0
    config.voltage.peak_reverse_voltage = 0
    config.torque_current.peak_forward_torque_current = 0
    config.torque_current.peak_reverse_torque_current = 0
    return config


# ----------------------------------------------------------- reporting problems


def _describe(key: _Key, name: str = "") -> str:
    return f"{name or 'motor'} ({key[0]} ID {key[1]})"


def _missingEntry(key: _Key) -> str:
    return f"{_describe(key)} has no entry in the file"


def _report(problems: list[str]) -> None:
    """Print problems and show them as a dashboard alert until they're fixed."""
    global _alert, _shownProblems
    for problem in problems:
        print(f"[Motors] {FILE.name} PROBLEM: {problem}", flush=True)
    _shownProblems = problems
    if problems:
        text = f"{FILE.name}: {' | '.join(problems)}"
        if _alert is None:
            _alert = Alert("motorConfigs", text, Alert.Level.HIGH)
        _alert.set_text(text)
    if _alert is not None:
        _alert.set(bool(problems))
