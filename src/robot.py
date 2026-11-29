import gc

import commands2
import wpilib

from robotContainer import RobotContainer


class MyRobot(commands2.TimedCommandRobot):
    """
    2027 note: robotInit() was removed from TimedRobot -- all initialization
    happens in __init__. Lifecycle methods are snake_case, and "test" mode is
    now "utility" mode. TimedCommandRobot runs the CommandScheduler for us.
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
        """Called every loop, in every mode."""
        self.robotContainer.updateTelemetry()

    # ---------------- Disabled ----------------

    def disabled_init(self) -> None:
        pass

    def disabled_periodic(self) -> None:
        pass

    # ---------------- Autonomous ----------------

    def autonomous_init(self) -> None:
        self.autonomousCommand = self.robotContainer.getAutonomousCommand()
        if self.autonomousCommand is not None:
            # Command.schedule() is deprecated in 2027
            commands2.CommandScheduler.get_instance().schedule(self.autonomousCommand)

    def autonomous_periodic(self) -> None:
        pass

    def autonomous_exit(self) -> None:
        if self.autonomousCommand is not None:
            self.autonomousCommand.cancel()
        self.autonomousCommand = None

    # ---------------- Teleop ----------------

    def teleop_init(self) -> None:
        if self.autonomousCommand is not None:
            self.autonomousCommand.cancel()
        self.autonomousCommand = None

    def teleop_periodic(self) -> None:
        self.robotContainer.updateFilteredInputs()

    # ---------------- Utility (formerly Test) ----------------

    def utility_init(self) -> None:
        commands2.CommandScheduler.get_instance().cancel_all()

    def utility_periodic(self) -> None:
        pass

    # ---------------- Simulation ----------------

    def simulation_init(self) -> None:
        pass

    def simulation_periodic(self) -> None:
        pass


if __name__ == "__main__":
    MyRobot.main(MyRobot)
