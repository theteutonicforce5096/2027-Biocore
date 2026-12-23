import commands2
from phoenix6 import SignalLogger
from wpilib import DriverStation
from wpinet import WebServer

from robot_container import RobotContainer


class BiocoreRobot(commands2.TimedCommandRobot):
    """Top-level robot class for Team 5096's 2027 Biocore robot."""

    def robotInit(self):
        """Set up logging, the dashboard web server, and the robot container."""
        # Disable Phoenix 6 auto-logging to prevent unnecessary logging.
        SignalLogger.enable_auto_logging(False)
        
        # Serve the dashboard layout from the robot so anyone can download the latest layout 
        # directly in Elastic.
     #   WebServer.getInstance().start(5800, getDeployDirectory())

        # Initialize RobotContainer.
        self.robot_container = RobotContainer()

    def robotPeriodic(self):
        """Run the command scheduler and publish the match countdown to the dashboard."""
        super().robot_periodic()

        # Publish match time.
       # SmartDashboard.putNumber("Match Time", DriverStation.getMatchTime())

    def autonomousInit(self):
        """Start match logging, clear leftover commands, and schedule the selected auto."""
        # Start match logging.
        if DriverStation.provide_refreshed_data_event_handle():
            SignalLogger.start()

        # Cancel all scheduled commands.
        commands2.CommandScheduler.get_instance().cancel_all()
        
        # Schedule the selected auto.
        self.robot_container.create_commands_auto()
        # self.autonomous_command = self.robot_container.auto()
        # if self.autonomous_command is not None:
        #     self.autonomous_command.schedule()
            
    def teleopInit(self):
        """Clear leftover autonomous commands and prepare the robot for driver control."""
        commands2.CommandScheduler.get_instance().cancel_all()
        self.robot_container.create_commands_teleop()

    def teleopExit(self):
        """Stop match logging once teleop ends during an FMS match."""
        if DriverStation.provide_refreshed_data_event_handle():
            SignalLogger.stop()

    def testInit(self):
        """Clear leftover commands and put the robot into a safe state for test mode."""
        commands2.CommandScheduler.get_instance().cancel_all()