import telemetry
from ntcore import NetworkTableInstance
from phoenix6 import SignalLogger, swerve, units
from wpilib import Mechanism2d, MechanismLigament2d
from wpimath import ChassisVelocities, Pose2d, SwerveModulePosition, SwerveModuleVelocity
from wpiutil import Color, Color8Bit

# NOTE: this file is named driveTelemetry.py (not telemetry.py) so it does not
# shadow the 2027 `telemetry` package, which replaces SmartDashboard.


class Telemetry:
    def __init__(self, max_speed: units.meters_per_second):
        """
        Construct a telemetry object with the specified max speed of the robot.

        :param max_speed: Maximum speed
        """
        self._max_speed = max_speed
        # Start the .hoot log (Phoenix device signals + the extra values below).
        # On a real robot this writes to the SystemCore's log directory; in sim
        # it writes to src/logs/.
        SignalLogger.start()

        # What to publish over networktables for telemetry
        self._inst = NetworkTableInstance.get_default()

        # Robot swerve drive state
        self._drive_state_table = self._inst.get_table("DriveState")
        self._drive_pose = self._drive_state_table.get_struct_topic("Pose", Pose2d).publish()
        self._drive_velocity = self._drive_state_table.get_struct_topic("Velocity", ChassisVelocities).publish()
        self._drive_module_velocities = self._drive_state_table.get_struct_array_topic("ModuleVelocities", SwerveModuleVelocity).publish()
        self._drive_module_targets = self._drive_state_table.get_struct_array_topic("ModuleTargets", SwerveModuleVelocity).publish()
        self._drive_module_positions = self._drive_state_table.get_struct_array_topic("ModulePositions", SwerveModulePosition).publish()
        self._drive_timestamp = self._drive_state_table.get_double_topic("Timestamp").publish()
        self._drive_odometry_frequency = self._drive_state_table.get_double_topic("OdometryFrequency").publish()

        # Robot pose for field positioning
        self._table = self._inst.get_table("Pose")
        self._field_pub = self._table.get_double_array_topic("robotPose").publish()
        self._field_type_pub = self._table.get_string_topic(".type").publish()
        # The ".type" tag never changes, so set it once instead of every loop
        self._field_type_pub.set("Field2d")

        # Mechanisms to represent the swerve module states
        self._module_mechanisms: list[Mechanism2d] = [Mechanism2d(1, 1) for _ in range(4)]
        # A direction and length changing ligament for speed representation
        self._module_speeds: list[MechanismLigament2d] = [
            mech.get_root("RootSpeed", 0.5, 0.5).append_ligament("Speed", 0.5, 0)
            for mech in self._module_mechanisms
        ]
        # A direction changing and length constant ligament for module direction
        self._module_directions: list[MechanismLigament2d] = [
            mech.get_root("RootDirection", 0.5, 0.5).append_ligament(
                "Direction", 0.1, 0, 0, Color8Bit(Color.WHITE)
            )
            for mech in self._module_mechanisms
        ]

        # Precomputed so the per-loop code does no string formatting/division
        self._module_names = [f"Module {i}" for i in range(4)]
        self._speed_to_length = 1.0 / (2 * self._max_speed)

    def telemeterize(self, state: swerve.SwerveDrivetrain.SwerveDriveState):
        """
        Accept the swerve drive state and telemeterize it to NetworkTables and SignalLogger.

        Called once per robot loop from RobotContainer.updateTelemetry(). Keep it
        cheap: every attribute read on `state` crosses into C++ and returns a
        fresh copy, so each one is read once into a local.
        """
        pose = state.pose
        module_velocities = state.module_velocities
        module_targets = state.module_targets

        # Structured NT topics (AdvantageScope, Elastic, etc.)
        self._drive_pose.set(pose)
        self._drive_velocity.set(state.velocity)
        self._drive_module_velocities.set(module_velocities)
        self._drive_module_targets.set(module_targets)
        self._drive_module_positions.set(state.module_positions)
        self._drive_timestamp.set(state.timestamp)
        odometry_period = state.odometry_period
        if odometry_period > 0:  # 0 until the odometry thread has run once
            self._drive_odometry_frequency.set(1.0 / odometry_period)

        # Also write to the .hoot log file
        pose_array = [pose.x, pose.y, pose.rotation().degrees()]
        module_velocities_array = []
        module_targets_array = []
        for velocity, target in zip(module_velocities, module_targets):
            module_velocities_array += (velocity.angle.radians(), velocity.velocity)
            module_targets_array += (target.angle.radians(), target.velocity)

        SignalLogger.write_double_array("DriveState/Pose", pose_array)
        SignalLogger.write_double_array("DriveState/ModuleVelocities", module_velocities_array)
        SignalLogger.write_double_array("DriveState/ModuleTargets", module_targets_array)
        SignalLogger.write_double("DriveState/OdometryPeriod", odometry_period, "seconds")

        # Pose as a Field2d widget
        self._field_pub.set(pose_array)

        # Module states as Mechanism2d widgets (arrow length = speed)
        for i, velocity in enumerate(module_velocities):
            angle_deg = velocity.angle.degrees()
            self._module_speeds[i].set_angle(angle_deg)
            self._module_directions[i].set_angle(angle_deg)
            self._module_speeds[i].set_length(velocity.velocity * self._speed_to_length)

            # 2027: SmartDashboard.putData is replaced by the telemetry library
            telemetry.log(self._module_names[i], self._module_mechanisms[i])
