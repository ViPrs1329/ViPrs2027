from wpilib import CANPort


class Controllers:
    driverPort: int = 0
    operatorPort: int = 1


class Tuning:
    """Dashboard tuning (see tuning/tunable.py)."""

    # True: gains are published to /Tuning/ and re-applied each time the robot
    # is enabled. Set False for competition so code values are always used.
    enabled: bool = True


class DriverInput:
    """Tuning for the teleop drive input pipeline (see driverInput.py)."""

    deadband: float = 0.08  # stick deadband, radial for translation
    translationExponent: float = 3.0  # 1 = linear, 2 = squared, 3 = cubic
    rotationExponent: float = 1.0  # rotation response curve (linear)
    # How fast the drive command can change. Higher = snappier, lower = smoother.
    # The robot itself can't accelerate faster than the slip current allows.
    maxLinearAccel: float = 8.0  # m/s^2
    maxAngularAccel: float = 12.0  # rad/s^2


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
        dutyCycle: float = 0.2  # fraction of full output (-1 to 1)
        statorCurrentLimit: float = 40.0  # A, limits torque/heat
        supplyCurrentLimit: float = 30.0  # A, limits battery draw
