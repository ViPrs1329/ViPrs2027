"""Values you can retune from the dashboard without redeploying.

How it works:
  - Each tunable value is published to NetworkTables under /Tuning/... with
    its default from code. In Elastic, add the topic as a Text Display (or
    Number Slider) widget; Text Display is editable, so type a value and hit
    Enter (or the submit button).
  - Nothing changes while the robot is enabled. When the robot goes from
    disabled to enabled, robot.py calls applyAll(), which pushes any values
    that changed to the motors. So the workflow is: disable, edit, enable.
  - Values live only in NetworkTables. When the robot code restarts, the
    defaults in code are published again, so once a value is good, copy it
    back into the code.
  - Set Tuning.enabled = False in constants.py for competition: nothing is
    published and the code defaults are used as-is.

Usage for any Phoenix 6 motor(s) using Slot 0:

    from tuning.tunable import TunableSlot0Gains

    self.gains = TunableSlot0Gains(
        "Elevator",                  # shows up as /Tuning/Elevator/kP, ...
        defaults=configs.Slot0Configs().with_k_p(2.0).with_k_g(0.3),
        motors=[self.leader, self.follower],
    )

Usage for any other number (applied through your own callback):

    from tuning.tunable import TunableNumber

    self.accel = TunableNumber(
        "Drive/MaxAccel", 8.0, onChange=lambda v: setattr(self.filter, "maxLinearAccel", v)
    )
"""

from typing import Callable, Iterable

from ntcore import NetworkTableInstance
from phoenix6 import configs
from phoenix6.hardware import TalonFX

from constants import Tuning

_TABLE = "/Tuning/"

# Everything that applyAll() should check. Tunables register themselves.
_registry: list["TunableNumber | TunableSlot0Gains"] = []


def applyAll() -> None:
    """Apply every tunable that changed since it was last applied.

    Called by robot.py when the robot is enabled. Cheap when nothing changed:
    it only reads a few cached NetworkTables values.
    """
    for tunable in _registry:
        tunable.apply()


class TunableNumber:
    """A single number that can be edited from the dashboard."""

    def __init__(
        self,
        key: str,
        default: float,
        onChange: Callable[[float], None] | None = None,
    ) -> None:
        """
        :param key: name under /Tuning/, e.g. "Swerve/Drive/kP"
        :param default: value from code; published again on every code restart
        :param onChange: called with the new value when applyAll() finds that
                         it changed (optional; you can also just call get())
        """
        self.key = key
        self.default = default
        self._onChange = onChange
        self._lastApplied = default

        if Tuning.enabled:
            self._entry = (
                NetworkTableInstance.get_default()
                .get_double_topic(_TABLE + key)
                .get_entry(default)
            )
            # Overwrite whatever the dashboard had, so code is the source of
            # truth at startup.
            self._entry.set(default)
        else:
            self._entry = None

        if onChange is not None:
            _registry.append(self)

    def get(self) -> float:
        """The current value (the dashboard's, or the default if tuning is off)."""
        return self._entry.get() if self._entry is not None else self.default

    def hasChanged(self) -> bool:
        """True if the value differs from the one last applied."""
        return self.get() != self._lastApplied

    def apply(self) -> None:
        """Call onChange if the value changed. Used by applyAll()."""
        if self.hasChanged():
            self._lastApplied = self.get()
            if self._onChange is not None:
                self._onChange(self._lastApplied)


class TunableSlot0Gains:
    """Slot 0 PID/feedforward gains for one or more Phoenix 6 motors.

    Publishes kP, kI, kD, kS, kV, kA (and kG if requested) under
    /Tuning/<name>/. When any of them changed, the whole Slot 0 is applied to
    every motor. Only Slot 0 is written; current limits, inversion and other
    configs are left alone. Non-numeric Slot 0 settings (gravity type, static
    feedforward sign) come from `defaults` and are kept.
    """

    _GAINS = ("k_p", "k_i", "k_d", "k_s", "k_v", "k_a")

    def __init__(
        self,
        name: str,
        defaults: configs.Slot0Configs,
        motors: Iterable[TalonFX] = (),
        includeKG: bool = False,
    ) -> None:
        """
        :param name: folder under /Tuning/, e.g. "Swerve/Drive"
        :param defaults: the gains from code
        :param motors: motors to apply the gains to (can be added later with addMotors)
        :param includeKG: also expose kG (for elevators/arms)
        """
        self.name = name
        self._motors: list[TalonFX] = list(motors)
        # Our own copy, so updating it doesn't change the caller's object
        self._slot0 = configs.Slot0Configs.from_other(defaults)

        gains = self._GAINS + (("k_g",) if includeKG else ())
        # e.g. "k_p" -> "/Tuning/Swerve/Drive/kP"
        self._numbers = {
            attr: TunableNumber(f"{name}/k{attr[2:].upper()}", getattr(defaults, attr))
            for attr in gains
        }
        _registry.append(self)

    def addMotors(self, motors: Iterable[TalonFX]) -> None:
        self._motors.extend(motors)

    @property
    def slot0(self) -> configs.Slot0Configs:
        """The gains as last applied."""
        return self._slot0

    def apply(self) -> None:
        """Apply the gains to the motors if any changed. Used by applyAll()."""
        if not any(n.hasChanged() for n in self._numbers.values()):
            return

        changes = []
        for attr, number in self._numbers.items():
            if number.hasChanged():
                changes.append(f"{number.key.rsplit('/', 1)[-1]} {number._lastApplied:g} -> {number.get():g}")
            number.apply()  # marks it as applied
            setattr(self._slot0, attr, number.get())

        # A short timeout per motor: this runs during the enable transition,
        # so it shouldn't stall the loop for long. Applying only Slot0Configs
        # leaves the motor's other configs untouched.
        failed = []
        for motor in self._motors:
            status = motor.configurator.apply(self._slot0, 0.05)
            if not status.is_ok():
                failed.append(f"{motor.device_id}: {status.name}")

        print(f"[Tuning] {self.name}: {', '.join(changes)}", flush=True)
        if failed:
            print(f"[Tuning] {self.name}: failed to apply to {failed}", flush=True)
