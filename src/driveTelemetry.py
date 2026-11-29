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

    def telemeterize(self, state: swerve.SwerveDrivetrain.SwerveDriveState):
        """
        Accept the swerve drive state and telemeterize it to NetworkTables and SignalLogger.
        """
        # Telemeterize the swerve drive state
        self._drive_pose.set(state.pose)
        self._drive_velocity.set(state.velocity)
        self._drive_module_velocities.set(state.module_velocities)
        self._drive_module_targets.set(state.module_targets)
        self._drive_module_positions.set(state.module_positions)
        self._drive_timestamp.set(state.timestamp)
        if state.odometry_period > 0:
            self._drive_odometry_frequency.set(1.0 / state.odometry_period)

        # Also write to log file
        pose_array = [float(state.pose.x), float(state.pose.y), float(state.pose.rotation().degrees())]
        module_velocities_array = []
        module_targets_array = []
        for i in range(4):
            module_velocities_array.append(state.module_velocities[i].angle.radians())
            module_velocities_array.append(state.module_velocities[i].velocity)
            module_targets_array.append(state.module_targets[i].angle.radians())
            module_targets_array.append(state.module_targets[i].velocity)

        SignalLogger.write_double_array("DriveState/Pose", pose_array)
        SignalLogger.write_double_array("DriveState/ModuleVelocities", module_velocities_array)
        SignalLogger.write_double_array("DriveState/ModuleTargets", module_targets_array)
        SignalLogger.write_double("DriveState/OdometryPeriod", state.odometry_period, "seconds")

        # Telemeterize the pose to a Field2d
        self._field_type_pub.set("Field2d")
        self._field_pub.set(pose_array)

        # Telemeterize the module states to a Mechanism2d
        for i, module_velocity in enumerate(state.module_velocities):
            self._module_speeds[i].set_angle(module_velocity.angle.degrees())
            self._module_directions[i].set_angle(module_velocity.angle.degrees())
            self._module_speeds[i].set_length(module_velocity.velocity / (2 * self._max_speed))

            # 2027: SmartDashboard.putData is replaced by the telemetry library
            telemetry.log(f"Module {i}", self._module_mechanisms[i])
