import math

import commands2
from commands2.button import CommandGamepad, Trigger

from phoenix6 import swerve
from wpilib import RobotState
from wpimath import Rotation2d
from wpimath.units import rotations_to_radians

from commands.boilerCommand import BoilerCommand
from constants import Controllers
from driveTelemetry import Telemetry
from generated.tuner_constants import TunerConstants
from subsystems.boilerSubsystem import BoilerSubsystem
from subsystems.krakenDriveSubsystem import CommandSwerveDrivetrain


class RobotContainer:
    """
    This class is where the bulk of the robot's resources are declared.
    Subsystems are instantiated here, and commands and button bindings are
    configured.
    """

    def __init__(self) -> None:
        self.maxSpeed: float = TunerConstants.speed_at_12_volts  # m/s at 12 V
        self.maxAngularRate: float = rotations_to_radians(0.75)  # 3/4 rotation per second
        self.driveInputScalar: float = 0.5
        self.filteredInputs: list[float] = [0.0, 0.0, 0.0]

        self.initSubsystems()
        self.initControls()
        self.initSwerveRequests()
        self.configureButtonBindings()

        # Telemetry is published from the main robot loop (see updateTelemetry)
        # instead of drivetrain.register_telemetry(). register_telemetry runs the
        # Python callback on Phoenix's 250 Hz odometry thread, which fights the
        # main loop for the GIL and causes loop overruns.
        self._logger = Telemetry(self.maxSpeed)

    def updateTelemetry(self) -> None:
        """Publish drivetrain telemetry. Called once per loop from robot_periodic."""
        self._logger.telemeterize(self.drivetrain.get_state())

    # ------------------------------------------------------------------ setup

    def initSubsystems(self) -> None:
        """Instantiate the robot's subsystems."""
        self.drivetrain: CommandSwerveDrivetrain = TunerConstants.create_drivetrain()
        self.boilerSubsystem = BoilerSubsystem()

    def initControls(self) -> None:
        """Instantiate the robot's controllers.

        2027: Gamepad is the SDL-backed generic controller class. Face buttons
        use directional names (face_down/face_right/face_left/face_up) and the
        sticks have a default deadband out of the box.
        """
        self.drivingController = CommandGamepad(Controllers.driverPort)
        self.operatorController = CommandGamepad(Controllers.operatorPort)

    def initSwerveRequests(self) -> None:
        self.drive = (
            swerve.requests.FieldCentric()
            .with_drive_request_type(swerve.SwerveModule.DriveRequestType.VELOCITY)
        )
        self._applyDeadbands()

        self.brake = swerve.requests.SwerveDriveBrake()
        self.point = swerve.requests.PointWheelsAt()
        self.idle = swerve.requests.Idle()

    # --------------------------------------------------------- input shaping

    def _applyDeadbands(self) -> None:
        self.drive = (
            self.drive
            .with_deadband(self.maxSpeed * 0.1 * self.driveInputScalar)
            .with_rotational_deadband(self.maxAngularRate * 0.25 * self.driveInputScalar)
        )

    def setDriveScalar(self, scalar: float) -> None:
        self.driveInputScalar = scalar
        self._applyDeadbands()

    @staticmethod
    def inputShaper(x: float, y: float) -> tuple[float, float]:
        """Applies a cubic gain curve to the translation input, preserving direction."""
        d = math.hypot(x, y)
        if d < 0.0001:
            return (0.0, 0.0)
        factor = min(d, 1.0) ** 3
        return (factor * x / d, factor * y / d)

    @staticmethod
    def rotInputShaper(x: float) -> float:
        """Gain curve for the rotation input."""
        return x

    def updateFilteredInputs(self) -> None:
        """Low-pass filters the driver stick inputs. Called from teleop_periodic."""
        alpha = 0.9  # smoothing factor between 0 and 1
        targets = (
            self.drivingController.get_left_x(),
            self.drivingController.get_left_y(),
            self.drivingController.get_right_x(),
        )
        for i, target in enumerate(targets):
            self.filteredInputs[i] = alpha * target + (1 - alpha) * self.filteredInputs[i]

    def _fieldCentricRequest(self) -> swerve.requests.FieldCentric:
        leftX, leftY, rightX = self.filteredInputs
        shapedX, shapedY = self.inputShaper(leftY, leftX)
        linearScale = self.maxSpeed * self.driveInputScalar
        return (
            self.drive
            .with_velocity_x(-shapedX * linearScale)  # forward with negative Y
            .with_velocity_y(-shapedY * linearScale)  # left with negative X
            .with_rotational_rate(  # counterclockwise with negative X
                -self.rotInputShaper(rightX)
                * self.maxAngularRate
                * min(self.driveInputScalar * 2, 1)
            )
        )

    # -------------------------------------------------------------- bindings

    def configureButtonBindings(self) -> None:
        """Configure the button bindings for user input."""

        self.drivetrain.set_default_command(
            self.drivetrain.apply_request(self._fieldCentricRequest)
        )

        # Idle while disabled so the configured neutral mode is applied.
        Trigger(RobotState.is_disabled).while_true(
            self.drivetrain.apply_request(lambda: self.idle).ignoring_disable(True)
        )

        # Bottom face button (A on Xbox): X-lock the wheels
        self.drivingController.face_down().while_true(
            self.drivetrain.apply_request(lambda: self.brake)
        )
        # Right face button (B on Xbox): point wheels in the left stick direction
        self.drivingController.face_right().while_true(
            self.drivetrain.apply_request(
                lambda: self.point.with_module_direction(
                    Rotation2d(
                        -self.drivingController.get_left_y(),
                        -self.drivingController.get_left_x(),
                    )
                )
            )
        )
        # Left face button (X on Xbox): reset field-centric heading
        self.drivingController.face_left().on_true(
            self.drivetrain.run_once(self.drivetrain.seed_field_centric)
        )

        # Speed modes
        self.drivingController.left_bumper().on_true(
            commands2.InstantCommand(lambda: self.setDriveScalar(0.1))
        ).on_false(
            commands2.InstantCommand(lambda: self.setDriveScalar(0.5))
        )
        self.drivingController.left_trigger().on_true(
            commands2.InstantCommand(lambda: self.setDriveScalar(1.0))
        ).on_false(
            commands2.InstantCommand(lambda: self.setDriveScalar(0.5))
        )

        # Example binding for the boilerplate subsystem/command
        self.operatorController.face_down().while_true(
            BoilerCommand(self.boilerSubsystem)
        )

    def getAutonomousCommand(self) -> commands2.Command | None:
        # TODO: PathPlannerLib is not yet available for 2027; add autos here.
        return None
