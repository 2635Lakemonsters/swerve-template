package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.Constants.Driver;
import frc.robot.Constants.Vision;
import frc.robot.commands.VisionApproachCommand;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.ObjectTrackerSubsystem;

public class RobotContainer {
  private final DrivetrainSubsystem drivetrain = new DrivetrainSubsystem();
  private final ObjectTrackerSubsystem vision = new ObjectTrackerSubsystem(Vision.CAMERA_SOURCE);
  private final Joystick leftJoystick = new Joystick(Driver.LEFT_JOYSTICK_PORT);
  private final Joystick rightJoystick = new Joystick(Driver.RIGHT_JOYSTICK_PORT);
  private final SendableChooser<Command> autoChooser;

  public RobotContainer() {
    drivetrain.setDefaultCommand(drivetrain.runEnd(
        () -> {
          if (DriverStation.isTeleopEnabled()) {
            drivetrain.driveWithJoysticks(leftJoystick, rightJoystick);
          } else {
            drivetrain.stopMotors();
          }
        },
        drivetrain::stopMotors));

    new JoystickButton(rightJoystick, Driver.RESET_BUTTON)
        .and(DriverStation::isTeleopEnabled)
        .onTrue(drivetrain.runOnce(drivetrain::resetHeadingAndOdometry));

    if (AutoBuilder.isConfigured()) {
      Command visionAssist = new VisionApproachCommand(drivetrain, vision);
      new JoystickButton(rightJoystick, Driver.VISION_ASSIST_BUTTON)
          .and(DriverStation::isTeleopEnabled)
          .and(() -> vision.getNearestAprilTag()
              .filter(tag -> visionAssist.isScheduled() || VisionApproachCommand.isInRange(tag))
              .isPresent())
          .whileTrue(visionAssist);
      NamedCommands.registerCommand(
          "Vision Approach", new VisionApproachCommand(drivetrain, vision));
      autoChooser = AutoBuilder.buildAutoChooser();
    } else {
      autoChooser = new SendableChooser<>();
      autoChooser.setDefaultOption("PathPlanner unavailable", Commands.none());
    }
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
