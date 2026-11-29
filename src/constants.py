from wpilib import CANPort


class Controllers:
    driverPort: int = 0
    operatorPort: int = 1


class CANBuses:
    """SystemCore native CAN-FD buses. See CLAUDE.md for the assignment map."""

    drivetrain: CANPort = CANPort.CAN_S0  # swerve modules + Pigeon 2
    mechanisms: CANPort = CANPort.CAN_S1  # superstructure / mechanisms


class Boiler:
    """Constants for the template BoilerSubsystem -- replace with real mechanisms."""

    canbus: CANPort = CANBuses.mechanisms

    class CANids:
        motor: int = 20  # TODO: set to a real CAN ID

    class Consts:
        dutyCycle: float = 0.2
