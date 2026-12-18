import commands2
from commands2.sysid import SysIdRoutine
from pathplannerlib.auto import AutoBuilder, NamedCommands
from wpilib import DriverStation, SendableChooser, SmartDashboard, reportWarning

from constants.swerve_drivetrain_constants import SwerveDrivetrainConstants
from constants.vision_constants import VisionConstants


class RobotContainer:
    """
    Sets up subsystems, controller bindings, and autonomous routines.
    """

    # Trigger travel past which a controller trigger counts as pressed
    _TRIGGER_DEADBAND = 0.10

    # Remaining teleop seconds at which the endgame LED warning starts
    _ENDGAME_WARNING_SEC = 5

    def __init__(self):
        """Build the subsystems, dashboard choosers, and controller bindings."""
        # Create controller
        self.controller = commands2.button.CommandXboxController(0)
        
        # Create drivetrain subsystem
        self.drivetrain = SwerveDrivetrainConstants.create_drivetrain()

        # Create vision subsystem
        self.camera = VisionConstants.create_vision(
            self.drivetrain.add_vision_measurement,
            self.drivetrain.get_state,
            self.drivetrain.get_robot_tilt,
            self.drivetrain.set_camera_pose,
        )

        self.create_button_bindings()
        
    def create_commands_auto(self):
        """Put every subsystem into a known safe state before autonomous begins."""
        # Set driving perspective in case it wasn't determined at startup.
        self.drivetrain.set_forward_perspective()

    def create_commands_teleop(self):
        """Reset driver-facing state and zero every subsystem output for teleop."""
        # Set driving perspective in case it wasn't determined at startup.
        self.drivetrain.set_forward_perspective()
        self.drivetrain.reset_teleop_drive_state()

    def create_button_bindings(self):
        """
        Bind controller buttons to robot actions and default commands.
        """
        # A mode-specific binding is only live while its mode is enabled.
        teleop = commands2.button.Trigger(lambda: DriverStation.isTeleopEnabled())
        test = commands2.button.Trigger(lambda: DriverStation.isTestEnabled())
        
        def stick_axis(axis):
            return lambda: 0.0 if DriverStation.isAutonomousEnabled() else axis()

        def stick_button(button):
            return lambda: not DriverStation.isAutonomousEnabled() and button()
        # TODO: Do not forget to add back in known position reset button
        # TODO: Find a better way to make the command only run in Teleop
        self.drivetrain.setDefaultCommand(
            self.drivetrain.get_operator_drive_command(
                stick_button(lambda: self.controller.getLeftTriggerAxis() > self._TRIGGER_DEADBAND),
                stick_button(
                    lambda: self.controller.getRightTriggerAxis() > self._TRIGGER_DEADBAND
                ),
                stick_axis(lambda: -self.controller.getLeftY()),
                stick_axis(lambda: -self.controller.getLeftX()),
                stick_axis(lambda: -self.controller.getRightX()),
            ).beforeStarting(
                self.drivetrain.runOnce(lambda: self.drivetrain.reset_teleop_drive_state())
            )
        )

        # Reset heading when both bumpers are pressed.
        def reset_field_centric_heading():
            self.drivetrain.seed_field_centric()
            self.drivetrain.set_forward_perspective()
            self.drivetrain.reset_teleop_drive_state()

        (self.controller.leftBumper() & self.controller.rightBumper() & teleop).onTrue(
            self.drivetrain.runOnce(reset_field_centric_heading)
        )

        # When Y is pressed stop all running commands.
        (self.controller.y() & teleop).onTrue(self._create_stop_all_command())

        (self.controller.povUp() & test).onTrue(
            self.drivetrain.create_effective_wheel_radius_characterization_command()
        )

        # Hold the modules forward and publish their azimuth errors for offset calibration.
        (self.controller.povDown() & test).whileTrue(
            self.drivetrain.create_module_alignment_diagnostic_command()
        )
