// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.ObjectTrackerSubsystem;
import java.util.Set;

public class VisionAutoCommand extends DeferredCommand {
  private static final double kStandoffMeters = 0.8;
  private static final double kMinTravelMeters = 0.1;
  private static final double kMaxRangeMeters = 3.0;
  private static final PathConstraints kConstraints =
      new PathConstraints(0.5, 1.0, Math.PI, 2.0 * Math.PI);

  public VisionAutoCommand(
      DrivetrainSubsystem drivetrainSubsystem, ObjectTrackerSubsystem objectTrackerSubsystem) {
    super(
        () -> objectTrackerSubsystem.getFreshAprilTagTranslation()
            .filter(VisionAutoCommand::isInRange)
            .map(target -> createPath(drivetrainSubsystem, target))
            .orElseGet(() -> drivetrainSubsystem.runOnce(drivetrainSubsystem::stopMotors)),
        Set.of(drivetrainSubsystem));
  }

  public static boolean isInRange(Translation2d target) {
    double distance = target.getNorm();
    return distance >= kStandoffMeters + kMinTravelMeters && distance <= kMaxRangeMeters;
  }

  private static Command createPath(DrivetrainSubsystem drivetrainSubsystem, Translation2d target) {
    Pose2d startPose = drivetrainSubsystem.getPose();
    Translation2d fieldTarget = target.rotateBy(startPose.getRotation());
    Rotation2d targetAngle = fieldTarget.getAngle();
    double travel = fieldTarget.getNorm() - kStandoffMeters;
    Translation2d endTranslation =
        startPose.getTranslation().plus(new Translation2d(travel, targetAngle));

    PathPlannerPath path = new PathPlannerPath(
        PathPlannerPath.waypointsFromPoses(
            new Pose2d(startPose.getTranslation(), targetAngle),
            new Pose2d(endTranslation, targetAngle)),
        kConstraints,
        null,
        new GoalEndState(0.0, targetAngle));
    path.preventFlipping = true;

    return AutoBuilder.followPath(path).withTimeout(6.0).finallyDo(drivetrainSubsystem::stopMotors);
  }
}
