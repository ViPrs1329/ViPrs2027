import commands2

from phoenix6 import CANBus
from phoenix6.controls import DutyCycleOut
from phoenix6.hardware import TalonFX

from constants import Boiler


class BoilerSubsystem(commands2.Subsystem):
    """
    Template subsystem. Copy this file and rename it when making a new subsystem.

    2027 / Phoenix 6 26.70 notes:
      - Device constructors require a CANBus object (no raw strings).
        Drivetrain lives on can_s0; mechanisms go on can_s1-can_s4.
      - Subsystem methods are snake_case (periodic, set_default_command, run_once, ...).
    """

    def __init__(self) -> None:
        super().__init__()

        self.motor = TalonFX(Boiler.CANids.motor, CANBus(Boiler.canbus))
        self._dutyCycle = DutyCycleOut(0)

    def doSomething(self) -> None:
        self.motor.set_control(self._dutyCycle.with_output(Boiler.Consts.dutyCycle))

    def stop(self) -> None:
        self.motor.set_control(self._dutyCycle.with_output(0))

    def periodic(self) -> None:
        """Called once per scheduler run."""
        pass

    def simulation_periodic(self) -> None:
        """Called once per scheduler run, in simulation only."""
        pass
