import commands2

from subsystems.boilerSubsystem import BoilerSubsystem


class BoilerCommand(commands2.Command):
    """
    Template command. Copy this file and rename it when making a new command.

    2027: Command lifecycle methods are snake_case
    (initialize / execute / is_finished / end).
    To schedule a command manually, use
    commands2.CommandScheduler.get_instance().schedule(cmd)
    -- Command.schedule() is deprecated.
    """

    def __init__(self, subsystem: BoilerSubsystem) -> None:
        super().__init__()
        self.subsystem = subsystem
        self.add_requirements(subsystem)

    def initialize(self) -> None:
        """Called once when the command is scheduled."""
        pass

    def execute(self) -> None:
        """Called every scheduler run (20 ms) while the command is scheduled."""
        self.subsystem.doSomething()

    def is_finished(self) -> bool:
        """Return True when the command should end."""
        return False

    def end(self, interrupted: bool) -> None:
        """Called once when the command ends or is interrupted."""
        self.subsystem.stop()
