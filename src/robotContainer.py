import commands2
from commands2.button import CommandGamepad, Trigger

from phoenix6 import swerve
from wpilib import RobotState
from wpimath import Rotation2d
from wpimath.units import rotations_to_radians

from commands.boilerCommand import BoilerCommand
from constants import Controllers, DriverInput
from driverInput import DriveInputFilter
from driveTelemetry import Telemetry
from generated.tuner_constants import TunerConstants
from subsystems.boilerSubsystem import BoilerSubsystem
from subsystems.krakenDriveSubsystem import CommandSwerveDrivetrain
from tuning.tunable import TunableSlot0Gains


class RobotContainer:
    """
    This class is where the bulk of the robot's resources are declared.
    Subsystems are instantiated here, and commands and button bindings are
    configured.
    """

    def __init__(self) -> None:
        self.maxSpeed: float = TunerConstants.speed_at_12_volts  # m/s at 12 V
        self.maxAngularRate: float = rotations_to_radians(0.75)  # 3/4 rotation per second
        self.driveInputScalar: float = 0.5  # speed mode, fraction of max speed
        self.driveInput = DriveInputFilter(
            deadband=DriverInput.deadband,
            translationExponent=DriverInput.translationExponent,
            rotationExponent=DriverInput.rotationExponent,
            maxLinearAccel=DriverInput.maxLinearAccel,
            maxAngularAccel=DriverInput.maxAngularAccel,
        )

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
        # Swerve PID/FF gains, editable from the dashboard under
        # /Tuning/Swerve/Drive and /Tuning/Swerve/Steer, applied on enable.
        modules = self.drivetrain.modules
        self.driveGains = TunableSlot0Gains(
            "Swerve/Drive", TunerConstants.drive_gains, [m.drive_motor for m in modules]
        )
        self.steerGains = TunableSlot0Gains(
            "Swerve/Steer", TunerConstants.steer_gains, [m.steer_motor for m in modules]
        )
        self.boilerSubsystem = BoilerSubsystem()

    def initControls(self) -> None:
        """Instantiate the robot's controllers.

        2027: Gamepad is the SDL-backed generic controller class. Face buttons
        use directional names (face_down/face_right/face_left/face_up) and the
        sticks have a default deadband out of the box.
        """
        self.drivingController = CommandGamepad(Controllers.driverPort)
        self.operatorController = CommandGamepad(Controllers.operatorPort)

        # Turn off the built-in per-axis deadband on the driver's drive sticks;
        # DriveInputFilter applies a radial deadband instead (no axis snapping).
        driverPad = self.drivingController.get_gamepad()
        driverPad.set_left_x_deadband(0.0)
        driverPad.set_left_y_deadband(0.0)
        driverPad.set_right_x_deadband(0.0)

    # Tiny output deadbands: the driver deadband is handled in DriveInputFilter.
    # These only make sure a fully released stick gives exactly zero, so the
    # wheels hold their angle instead of twitching.
    _OUTPUT_DEADBAND = 0.002  # m/s
    _ROTATIONAL_OUTPUT_DEADBAND = 0.005  # rad/s

    def initSwerveRequests(self) -> None:
        self.drive = (
            swerve.requests.FieldCentric()
            .with_drive_request_type(swerve.SwerveModule.DriveRequestType.VELOCITY)
            .with_deadband(self._OUTPUT_DEADBAND)
            .with_rotational_deadband(self._ROTATIONAL_OUTPUT_DEADBAND)
        )

        self.brake = swerve.requests.SwerveDriveBrake()
        self.point = swerve.requests.PointWheelsAt()
        self.idle = swerve.requests.Idle()

    # --------------------------------------------------------- input shaping

    def setDriveScalar(self, scalar: float) -> None:
        """Set the speed mode (fraction of max speed)."""
        self.driveInputScalar = scalar

    def updateDriveInputs(self) -> None:
        """Read the driver sticks and update the velocity targets.

        Called from teleop_periodic, which runs before the CommandScheduler,
        so the drive command always sees this loop's values.
        """
        self.driveInput.calculate(
            self.drivingController.get_left_x(),
            self.drivingController.get_left_y(),
            self.drivingController.get_right_x(),
            maxLinearSpeed=self.maxSpeed * self.driveInputScalar,
            # Rotation is full speed at the normal (50%) mode and above
            maxAngularRate=self.maxAngularRate * min(self.driveInputScalar * 2, 1),
        )

    def resetDriveInputs(self) -> None:
        """Zero the drive targets (called when teleop starts)."""
        self.driveInput.reset()

    def _fieldCentricRequest(self) -> swerve.requests.FieldCentric:
        """Builds the teleop drive request from the filtered stick targets.

        Runs every loop inside the drivetrain's default command. The with_*
        calls modify self.drive in place, so no new request objects are
        allocated each loop.
        """
        return (
            self.drive
            .with_velocity_x(self.driveInput.vx)
            .with_velocity_y(self.driveInput.vy)
            .with_rotational_rate(self.driveInput.omega)
        )

    def _leftStickDirection(self) -> Rotation2d:
        """Left stick direction (field-relative) for the point-wheels binding."""
        x, y = self.driveInput.shapeTranslation(
            -self.drivingController.get_left_y(), -self.drivingController.get_left_x()
        )
        return Rotation2d(x, y)  # (0, 0) gives 0 degrees, i.e. straight ahead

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
                lambda: self.point.with_module_direction(self._leftStickDirection())
            )
        )
        # Left face button (X on Xbox): reset field-centric heading
        self.drivingController.face_left().on_true(
            self.drivetrain.run_once(self.drivetrain.seed_field_centric)
        )

        # Speed modes: left bumper = slow (10%), left trigger = fast (100%),
        # neither = normal (50%). Both buttons re-evaluate together, so
        # releasing one while still holding the other keeps the held mode
        # (slow wins if both are held).
        slowButton = self.drivingController.left_bumper()
        fastButton = self.drivingController.left_trigger()

        def refreshDriveScalar() -> None:
            if slowButton.get_as_boolean():
                self.setDriveScalar(0.1)
            elif fastButton.get_as_boolean():
                self.setDriveScalar(1.0)
            else:
                self.setDriveScalar(0.5)

        updateSpeedMode = commands2.InstantCommand(refreshDriveScalar)
        slowButton.on_change(updateSpeedMode)
        fastButton.on_change(updateSpeedMode)

        # Example binding for the boilerplate subsystem/command
        self.operatorController.face_down().while_true(
            BoilerCommand(self.boilerSubsystem)
        )

    def getAutonomousCommand(self) -> commands2.Command | None:
        # TODO: PathPlannerLib is not yet available for 2027; add autos here.
        return None
