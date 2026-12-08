// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import frc.robot.commands.Autos;
import frc.robot.commands.VisionAutoCommand;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.ObjectTrackerSubsystem;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // Joysticks
  private final SendableChooser<Command> autoChooser;
  public static Joystick rightJoystick = new Joystick(Constants.RIGHT_JOYSTICK_CHANNEL);
  public static Joystick leftJoystick = new Joystick(Constants.LEFT_JOYSTICK_CHANNEL);

  // Subsystem
  private static DrivetrainSubsystem m_drivetrainSubsystem = new DrivetrainSubsystem();
  private static ObjectTrackerSubsystem m_objectTrackerSubsystem =
      new ObjectTrackerSubsystem("shripFront");

  //Cmds
  private static Command m_visionAutoCommand =
      Autos.visionAuto(m_drivetrainSubsystem, m_objectTrackerSubsystem);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    m_drivetrainSubsystem.setDefaultCommand(
        m_drivetrainSubsystem.run(() -> {
          if (DriverStation.isTeleopEnabled()) {
            m_drivetrainSubsystem.driveWithJoysticks();
          } else {
            m_drivetrainSubsystem.stopMotors();
          }
        }));

    if (AutoBuilder.isConfigured()) {
      NamedCommands.registerCommand(
          "Vision Approach", Autos.visionAuto(m_drivetrainSubsystem, m_objectTrackerSubsystem));
      autoChooser = AutoBuilder.buildAutoChooser();
      autoChooser.addOption(
          "AprilTag Approach", Autos.visionAuto(m_drivetrainSubsystem, m_objectTrackerSubsystem));
    } else {
      autoChooser = new SendableChooser<>();
      autoChooser.setDefaultOption("PathPlanner unavailable", Commands.none());
    }
    SmartDashboard.putData("Auto Chooser", autoChooser);

    // Configure the trigger bindings
    configureBindings();
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    //Right Joystick
    Trigger visionAutoButton = new JoystickButton(rightJoystick, 7);
    Trigger swerveResetButton = new JoystickButton(rightJoystick, 9);

    visionAutoButton
        .and(DriverStation::isTeleopEnabled)
        .and(AutoBuilder::isConfigured)
        .and(() -> m_objectTrackerSubsystem.getFreshAprilTagTranslation()
            .filter(target -> m_visionAutoCommand.isScheduled() || VisionAutoCommand.isInRange(target))
            .isPresent())
        .whileTrue(m_visionAutoCommand);

    swerveResetButton.onTrue(
        new SequentialCommandGroup(
            new InstantCommand(() -> m_drivetrainSubsystem.resetAngle(0)).withTimeout(0.01),
            new InstantCommand(() -> m_drivetrainSubsystem.zeroOdometry()).withTimeout(.01)));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
