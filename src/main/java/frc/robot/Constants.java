package frc.robot;

public final class Constants {
  private Constants() {}

  public static final class Drive {
    private Drive() {}

    public record ModuleConfig(int driveCanId, int turnCanId, int analogPort, double offsetRadians) {}

    // Names and calibration from the summer robot's wiring.
    public static final ModuleConfig SUMMER_FRONT_LEFT = new ModuleConfig(
        2, 1, 1, Math.toRadians(419));
    public static final ModuleConfig SUMMER_FRONT_RIGHT = new ModuleConfig(
        10, 9, 3, Math.toRadians(-41));
    public static final ModuleConfig SUMMER_BACK_LEFT = new ModuleConfig(
        4, 3, 0, Math.toRadians(673.5));
    public static final ModuleConfig SUMMER_BACK_RIGHT = new ModuleConfig(
        7, 8, 2, Math.toRadians(204));

    // Match the module coordinates in deploy/pathplanner/settings.json.
    public static final double MODULE_X_METERS = 0.314;
    public static final double MODULE_Y_METERS = 0.247;
    public static final double DRIVE_METERS_PER_ROTATION = 0.0001 / 0.002706682950506;
    public static final double TURN_KP = 0.7;
    public static final double TURN_KD = 0.0001;
    public static final double DRIVE_KP = 0.0;
    public static final double DRIVE_FULL_OUTPUT_METERS_PER_SECOND = 6.0;
    public static final double TELEOP_MAX_METERS_PER_SECOND = 3.63;
    public static final double TELEOP_MAX_RADIANS_PER_SECOND = Math.PI;
    public static final double AUTO_MAX_METERS_PER_SECOND = 4.0;
  }

  public static final class Driver {
    private Driver() {}

    public static final int LEFT_JOYSTICK_PORT = 0;
    public static final int RIGHT_JOYSTICK_PORT = 1;
    public static final int VISION_ASSIST_BUTTON = 7;
    public static final int RESET_BUTTON = 9;
    public static final double POV_TRANSLATION = 0.1;
    public static final double POV_ROTATION = 0.3;
  }

  public static final class Vision {
    private Vision() {}

    public static final String CAMERA_SOURCE = "shripFront";
    // Match FRC2026-summer's CAMERA_TILT and the offsets used by its vision approach math.
    public static final double CAMERA_PITCH_DEGREES = 26.5;
    public static final double CAMERA_FORWARD_METERS = 0.0;
    public static final double CAMERA_LEFT_METERS = 0.0;
    public static final double CAMERA_YAW_DEGREES = 0.0;
    public static final long MAX_FRAME_AGE_MICROS = 250_000;
    public static final double STANDOFF_METERS = 0.8;
    public static final double MIN_TRAVEL_METERS = 0.1;
    public static final double MAX_RANGE_METERS = 3.0;
  }
}
