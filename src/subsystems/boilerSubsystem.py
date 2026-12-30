import commands2

from phoenix6 import CANBus, configs, signals
from phoenix6.controls import DutyCycleOut, NeutralOut
from phoenix6.hardware import TalonFX

from constants import Boiler
from phoenixConfigs import freshConfig


class BoilerSubsystem(commands2.Subsystem):
    """
    Template subsystem. Copy this file and rename it when making a new subsystem.

    2027 / Phoenix 6 27.0 notes:
      - Device constructors require a CANBus object (no raw strings).
        Drivetrain lives on can_s0; mechanisms go on can_s1-can_s4.
      - Subsystem methods are snake_case (periodic, set_default_command, run_once, ...).
    """

    def __init__(self) -> None:
        super().__init__()

        self.motor = TalonFX(Boiler.CANids.motor, CANBus(Boiler.canbus))

        # Always apply a full config at startup so the motor never runs with
        # whatever was left on it from Tuner X or a previous robot program.
        # Use freshConfig(), not TalonFXConfiguration(): see phoenixConfigs.py.
        config = (
            freshConfig(configs.TalonFXConfiguration)
            .with_motor_output(
                configs.MotorOutputConfigs()
                .with_neutral_mode(signals.NeutralModeValue.BRAKE)
                .with_inverted(signals.InvertedValue.COUNTER_CLOCKWISE_POSITIVE)
            )
            .with_current_limits(
                configs.CurrentLimitsConfigs()
                .with_stator_current_limit(Boiler.Consts.statorCurrentLimit)
                .with_stator_current_limit_enable(True)
                .with_supply_current_limit(Boiler.Consts.supplyCurrentLimit)
                .with_supply_current_limit_enable(True)
            )
        )
        status = self.motor.configurator.apply(config)
        if not status.is_ok():
            print(f"BoilerSubsystem: failed to configure motor: {status}")

        # Control requests are created once and reused. with_*() updates them
        # in place, so nothing is allocated in the 20 ms loop.
        self._dutyCycle = DutyCycleOut(0)
        self._neutral = NeutralOut()

    def doSomething(self) -> None:
        self.motor.set_control(self._dutyCycle.with_output(Boiler.Consts.dutyCycle))

    def stop(self) -> None:
        # NeutralOut uses the configured neutral mode (brake/coast)
        self.motor.set_control(self._neutral)

    # Command factories are a lighter alternative to a separate Command class
    # for simple actions, e.g. operator.face_up().while_true(boiler.runCommand())
    def runCommand(self) -> commands2.Command:
        return self.start_end(self.doSomething, self.stop)

    def periodic(self) -> None:
        """Called once per scheduler run (every 20 ms)."""
        pass

    def simulation_periodic(self) -> None:
        """Called once per scheduler run, in simulation only."""
        pass
