package frc.robot.commands;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.GoalEndState;
import com.pathplanner.lib.path.PathConstraints;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.DeferredCommand;
import frc.robot.Constants.Vision;
import frc.robot.subsystems.DrivetrainSubsystem;
import frc.robot.subsystems.ObjectTrackerSubsystem;
import java.util.Set;

/** Uses a fresh AprilTag observation to build a short approach from the current pose. */
public class VisionApproachCommand extends DeferredCommand {
  private static final PathConstraints CONSTRAINTS =
      new PathConstraints(0.5, 1.0, Math.PI, 2.0 * Math.PI);

  public VisionApproachCommand(DrivetrainSubsystem drivetrain, ObjectTrackerSubsystem vision) {
    super(() -> vision.getNearestAprilTag()
        .map(tag -> approach(drivetrain, tag))
        .orElseGet(() -> skip(drivetrain, "No fresh AprilTag detection")), Set.of(drivetrain));
  }

  public static boolean isInRange(Translation2d robotToTag) {
    double range = robotToTag.getNorm();
    return range <= Vision.MAX_RANGE_METERS
        && range >= Vision.STANDOFF_METERS + Vision.MIN_TRAVEL_METERS;
  }

  private static Command approach(DrivetrainSubsystem drivetrain, Translation2d robotToTag) {
    if (!isInRange(robotToTag)) {
      return skip(drivetrain, "AprilTag outside approach range");
    }

    double range = robotToTag.getNorm();
    double travel = range - Vision.STANDOFF_METERS;
    Pose2d start = drivetrain.getPose();
    Translation2d fieldDirection = robotToTag.rotateBy(start.getRotation());
    Rotation2d bearing = fieldDirection.getAngle();
    Translation2d end = start.getTranslation().plus(fieldDirection.times(travel / range));
    PathPlannerPath path = new PathPlannerPath(
        PathPlannerPath.waypointsFromPoses(
            new Pose2d(start.getTranslation(), bearing), new Pose2d(end, bearing)),
        CONSTRAINTS,
        null,
        new GoalEndState(0.0, bearing));
    path.preventFlipping = true;

    SmartDashboard.putString("Vision/Approach Status", "Approaching AprilTag");
    return AutoBuilder.followPath(path)
        .withTimeout(6.0)
        .finallyDo(interrupted -> {
          drivetrain.stopMotors();
          SmartDashboard.putString("Vision/Approach Status", "Approach ended");
        });
  }

  private static Command skip(DrivetrainSubsystem drivetrain, String reason) {
    return Commands.runOnce(() -> {
      drivetrain.stopMotors();
      SmartDashboard.putString("Vision/Approach Status", reason);
    }, drivetrain);
  }
}
