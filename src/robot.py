import gc

import commands2
import wpilib

from robotContainer import RobotContainer
from tuning import motorConfigs, tunable


class MyRobot(commands2.TimedCommandRobot):
    """
    2027 note: robotInit() was removed from TimedRobot -- all initialization
    happens in __init__. Lifecycle methods are snake_case, and "test" mode is
    now "utility" mode. TimedCommandRobot runs the CommandScheduler for us.

    Mode hooks are named *_start / *_end (they were *_init / *_exit before
    2027.1.0b1). A hook with the wrong name is never called and gives no error.
    """

    def __init__(self) -> None:
        super().__init__()

        self.robotContainer = RobotContainer()
        self.autonomousCommand: commands2.Command | None = None

        # Move everything allocated during startup out of the garbage
        # collector's view, so later collections are small and don't cause
        # long pauses (and loop overruns) mid-match.
        gc.collect()
        gc.freeze()

    def robot_periodic(self) -> None:
        """Called every loop (20 ms), in every mode, after the mode's periodic.

        Keep this light: anything slow here delays every other loop function.
        """
        self.robotContainer.updateTelemetry()

    # ---------------- Disabled ----------------

    def disabled_start(self) -> None:
        pass

    def disabled_periodic(self) -> None:
        pass

    def disabled_end(self) -> None:
        # Runs once on enable (any mode): push any gains edited on the
        # dashboard while disabled to the motors. See tuning/tunable.py.
        tunable.applyAll()
        # Re-read deploy/motors.json and update any mechanism motors whose
        # settings were edited. See tuning/motorConfigs.py.
        motorConfigs.applyAll()

    # ---------------- Autonomous ----------------

    def autonomous_start(self) -> None:
        self.autonomousCommand = self.robotContainer.getAutonomousCommand()
        if self.autonomousCommand is not None:
            # Command.schedule() is deprecated in 2027
            commands2.CommandScheduler.get_instance().schedule(self.autonomousCommand)

    def autonomous_periodic(self) -> None:
        pass

    def autonomous_end(self) -> None:
        if self.autonomousCommand is not None:
            self.autonomousCommand.cancel()
        self.autonomousCommand = None

    # ---------------- Teleop ----------------

    def teleop_start(self) -> None:
        # The auto command is already cancelled in autonomous_end().
        # Start the drive targets from zero so stale input from the last
        # enable can't nudge the robot.
        self.robotContainer.resetDriveInputs()

    def teleop_periodic(self) -> None:
        # Runs before the CommandScheduler each loop, so the drive default
        # command always sees this loop's stick values.
        self.robotContainer.updateDriveInputs()

    # ---------------- Utility (formerly Test) ----------------

    def utility_start(self) -> None:
        commands2.CommandScheduler.get_instance().cancel_all()

    def utility_periodic(self) -> None:
        pass

    # ---------------- Simulation ----------------

    def simulation_start(self) -> None:
        pass

    def simulation_periodic(self) -> None:
        pass


if __name__ == "__main__":
    MyRobot.main(MyRobot)
