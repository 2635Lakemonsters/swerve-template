package frc.robot.subsystems;

import com.google.gson.Gson;
import com.google.gson.JsonParseException;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTablesJNI;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.networktables.TimestampedString;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Vision;
import java.util.Optional;

public class ObjectTrackerSubsystem extends SubsystemBase {
  private record Detection(String objectLabel, double x, double y, double z) {}

  private final Gson gson = new Gson();
  private final StringSubscriber detections;
  private final Translation2d cameraPosition =
      new Translation2d(Vision.CAMERA_FORWARD_METERS, Vision.CAMERA_LEFT_METERS);
  private final Rotation2d cameraPitch = Rotation2d.fromDegrees(Vision.CAMERA_PITCH_DEGREES);
  private final Rotation2d cameraYaw = Rotation2d.fromDegrees(Vision.CAMERA_YAW_DEGREES);
  private long frameTimestamp;
  private Translation2d nearestTag;

  public ObjectTrackerSubsystem(String source) {
    detections = NetworkTableInstance.getDefault()
        .getTable("MonsterVision")
        .getStringTopic("ObjectTracker-" + source)
        .subscribe("[]", PubSubOption.keepDuplicates(true));
  }

  /** Returns the nearest fresh AprilTag in robot-relative meters (+X forward, +Y left). */
  public Optional<Translation2d> getNearestAprilTag() {
    if (frameTimestamp == 0
        || NetworkTablesJNI.now() - frameTimestamp > Vision.MAX_FRAME_AGE_MICROS) {
      return Optional.empty();
    }
    return Optional.ofNullable(nearestTag);
  }

  @Override
  public void periodic() {
    TimestampedString frame = detections.getAtomic();
    if (frame.timestamp != frameTimestamp) {
      frameTimestamp = frame.timestamp;
      nearestTag = findNearestTag(frame.value);
    }
    SmartDashboard.putBoolean("Vision/AprilTag Visible", getNearestAprilTag().isPresent());
  }

  private Translation2d findNearestTag(String json) {
    Detection[] frame;
    try {
      frame = gson.fromJson(json, Detection[].class);
    } catch (JsonParseException exception) {
      return null;
    }
    if (frame == null) {
      return null;
    }

    Translation2d nearest = null;
    double nearestDistance = Double.POSITIVE_INFINITY;
    for (Detection detection : frame) {
      if (detection == null || detection.objectLabel() == null
          || !detection.objectLabel().startsWith("tag")
          || !Double.isFinite(detection.x()) || !Double.isFinite(detection.y())
          || !Double.isFinite(detection.z())
          || detection.z() <= 0.0) {
        continue;
      }
      // MonsterVision reports X right, Y down, and Z forward in camera-relative inches.
      double forwardInches =
          detection.z() * cameraPitch.getCos() + detection.y() * cameraPitch.getSin();
      if (forwardInches <= 0.0) {
        continue;
      }
      Translation2d tag = cameraPosition.plus(new Translation2d(
          Units.inchesToMeters(forwardInches), -Units.inchesToMeters(detection.x()))
          .rotateBy(cameraYaw));
      double distance = tag.getNorm();
      if (distance < nearestDistance) {
        nearest = tag;
        nearestDistance = distance;
      }
    }
    return nearest;
  }
}
