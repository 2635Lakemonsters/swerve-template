package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.AnalogInput;
import edu.wpi.first.wpilibj.RobotController;
import frc.robot.Constants.Drive;
import frc.robot.Constants.Drive.ModuleConfig;

final class SwerveModule {
  private final TalonFX driveMotor;
  private final TalonFX turnMotor;
  private final AnalogInput turnEncoder;
  private final double angleOffset;
  private final PIDController driveController = new PIDController(Drive.DRIVE_KP, 0.0, 0.0);
  private final PIDController turnController = new PIDController(Drive.TURN_KP, 0.0, Drive.TURN_KD);

  SwerveModule(ModuleConfig config) {
    driveMotor = new TalonFX(config.driveCanId());
    turnMotor = new TalonFX(config.turnCanId());
    driveMotor.setNeutralMode(NeutralModeValue.Brake);
    turnMotor.setNeutralMode(NeutralModeValue.Brake);
    turnEncoder = new AnalogInput(config.analogPort());
    angleOffset = config.offsetRadians();
    turnController.enableContinuousInput(-Math.PI, Math.PI);
  }

  SwerveModulePosition getPosition() {
    return new SwerveModulePosition(
        driveMotor.getPosition().getValueAsDouble() * Drive.DRIVE_METERS_PER_ROTATION,
        getAngle());
  }

  SwerveModuleState getState() {
    return new SwerveModuleState(getVelocity(), getAngle());
  }

  void setDesiredState(SwerveModuleState state) {
    if (Math.abs(state.speedMetersPerSecond) < 0.001) {
      stop();
      return;
    }

    Rotation2d angle = getAngle();
    state.optimize(angle);
    double driveOutput = driveController.calculate(getVelocity(), state.speedMetersPerSecond);
    double feedforward = state.speedMetersPerSecond / Drive.DRIVE_FULL_OUTPUT_METERS_PER_SECOND;
    double turnOutput = turnController.calculate(angle.getRadians(), state.angle.getRadians());
    driveMotor.set(MathUtil.clamp(driveOutput + feedforward, -1.0, 1.0));
    turnMotor.set(turnOutput);
  }

  void stop() {
    driveMotor.set(0.0);
    turnMotor.set(0.0);
  }

  private Rotation2d getAngle() {
    double encoderRatio = turnEncoder.getVoltage() / RobotController.getVoltage5V();
    return Rotation2d.fromRadians(MathUtil.angleModulus((1.0 - encoderRatio) * 2.0 * Math.PI
        + angleOffset));
  }

  private double getVelocity() {
    return driveMotor.getVelocity().getValueAsDouble() * Drive.DRIVE_METERS_PER_ROTATION;
  }
}
