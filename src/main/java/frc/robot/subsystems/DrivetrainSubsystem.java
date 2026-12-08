package frc.robot.subsystems;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.studica.frc.AHRS;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.Drive;
import frc.robot.Constants.Driver;

public class DrivetrainSubsystem extends SubsystemBase {
  // FL, FR, BL, BR in kinematic order. The summer robot's output mapping swaps the
  // labeled left and right hardware. Use that same mapping for position and velocity feedback.
  private final SwerveModule[] modules = {
    new SwerveModule(Drive.SUMMER_FRONT_RIGHT),
    new SwerveModule(Drive.SUMMER_FRONT_LEFT),
    new SwerveModule(Drive.SUMMER_BACK_RIGHT),
    new SwerveModule(Drive.SUMMER_BACK_LEFT)
  };
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      new Translation2d(Drive.MODULE_X_METERS, Drive.MODULE_Y_METERS),
      new Translation2d(Drive.MODULE_X_METERS, -Drive.MODULE_Y_METERS),
      new Translation2d(-Drive.MODULE_X_METERS, Drive.MODULE_Y_METERS),
      new Translation2d(-Drive.MODULE_X_METERS, -Drive.MODULE_Y_METERS));
  private final AHRS gyro = new AHRS(AHRS.NavXComType.kMXP_SPI, 200);
  private final SwerveDriveOdometry odometry =
      new SwerveDriveOdometry(kinematics, gyro.getRotation2d(), getModulePositions());
  private final Field2d field = new Field2d();

  public DrivetrainSubsystem() {
    resetHeadingAndOdometry();
    SmartDashboard.putData("Field", field);

    try {
      AutoBuilder.configure(
          this::getPose,
          this::resetOdometry,
          this::getChassisSpeeds,
          this::driveRobotRelative,
          new PPHolonomicDriveController(
              new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0, 0.0, 0.0)),
          RobotConfig.fromGUISettings(),
          () -> DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue)
              == DriverStation.Alliance.Red,
          this);
    } catch (Exception exception) {
      DriverStation.reportError(
          "Failed to configure PathPlanner: " + exception.getMessage(), exception.getStackTrace());
    }
  }

  public void driveWithJoysticks(Joystick left, Joystick right) {
    double forward = switch (right.getPOV()) {
      case 0 -> -Driver.POV_TRANSLATION;
      case 180 -> Driver.POV_TRANSLATION;
      default -> 0.0;
    };
    double sideways = switch (right.getPOV()) {
      case 90 -> -Driver.POV_TRANSLATION;
      case 270 -> Driver.POV_TRANSLATION;
      default -> 0.0;
    };
    double rotation = switch (left.getPOV()) {
      case 90 -> -Driver.POV_ROTATION;
      case 270 -> Driver.POV_ROTATION;
      default -> 0.0;
    };

    double stickY = right.getY();
    double stickX = right.getX();
    double twist = right.getTwist();
    if (Math.abs(stickY) > 0.05) {
      forward = stickY;
    }
    if (Math.abs(stickX) > 0.05) {
      sideways = -stickX;
    }
    if (Math.abs(twist * twist * twist) > 0.05) {
      rotation = -twist;
    }

    // Preserve the summer robot's driver-relative gyro convention.
    ChassisSpeeds speeds = ChassisSpeeds.fromFieldRelativeSpeeds(
        forward * Drive.TELEOP_MAX_METERS_PER_SECOND,
        sideways * Drive.TELEOP_MAX_METERS_PER_SECOND,
        MathUtil.applyDeadband(rotation * Drive.TELEOP_MAX_RADIANS_PER_SECOND, 0.2),
        gyro.getRotation2d().unaryMinus());
    applyChassisSpeeds(speeds, Drive.TELEOP_MAX_METERS_PER_SECOND);
  }

  public Pose2d getPose() {
    return odometry.getPoseMeters();
  }

  public void resetHeadingAndOdometry() {
    gyro.reset();
    gyro.setAngleAdjustment(0.0);
    resetOdometry(new Pose2d());
  }

  public void resetOdometry(Pose2d pose) {
    odometry.resetPosition(gyro.getRotation2d(), getModulePositions(), pose);
  }

  public void driveRobotRelative(ChassisSpeeds speeds) {
    applyChassisSpeeds(speeds, Drive.AUTO_MAX_METERS_PER_SECOND);
  }

  public void stopMotors() {
    for (SwerveModule module : modules) {
      module.stop();
    }
  }

  @Override
  public void periodic() {
    field.setRobotPose(odometry.update(gyro.getRotation2d(), getModulePositions()));
  }

  private ChassisSpeeds getChassisSpeeds() {
    return kinematics.toChassisSpeeds(
        modules[0].getState(), modules[1].getState(), modules[2].getState(), modules[3].getState());
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
      modules[0].getPosition(), modules[1].getPosition(), modules[2].getPosition(),
      modules[3].getPosition()
    };
  }

  private void applyChassisSpeeds(ChassisSpeeds speeds, double maxWheelSpeed) {
    SwerveModuleState[] states = kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, maxWheelSpeed);
    for (int i = 0; i < modules.length; i++) {
      modules[i].setDesiredState(states[i]);
    }
  }
}
