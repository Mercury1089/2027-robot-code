package frc.robot;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.util.Units;

public final class Constants {

  // driver station usb ports
  public static class DS_USB {
    public static final int LEFT_STICK = 0, RIGHT_STICK = 1, GAMEPAD = 2;

    private DS_USB() {
    }
  }

  // joystick button numbers
  public static class JOYSTICK_BUTTONS {
    public static final int BTN3 = 3;
    public static final int BTN10 = 10;
    public static final int BTN11 = 11;

    private JOYSTICK_BUTTONS() {
    }
  }

  // swerve drive sizes and speeds
  public static class SWERVE {
    // distance between wheel centers in inches
    public static final double WHEEL_WIDTH = 27 - 2 * (2 + 5.0 / 8);
    public static final double WHEEL_LENGTH = 32 - 2 * (2 + 5.0 / 8);

    public static final double WHEEL_DIAMETER = 0.0762; // meters
    public static final int PINION_TEETH = 13;
    public static final double MOTOR_REDUCTION = (45.0 * 22) / (PINION_TEETH * 15);

    public static final double NEO_FREE_SPEED_RPM = 5676.0;
    public static final double DRIVE_WHEEL_FREE_SPEED = (NEO_FREE_SPEED_RPM / 60) * (WHEEL_DIAMETER * Math.PI) / MOTOR_REDUCTION; // meters per second

    public static final double MAX_DIRECTION_SPEED = 4; // meters per second
    public static final double MAX_ROTATIONAL_SPEED = 2 * Math.PI; // radians per second

    public static final double JOYSTICK_DEADBAND = 0.15;

    private SWERVE() {
    }
  }

  // can ids
  public static class CAN {
    public static final int DRIVING_FRONT_LEFT = 3;
    public static final int TURNING_FRONT_LEFT = 4;
    public static final int DRIVING_FRONT_RIGHT = 7;
    public static final int TURNING_FRONT_RIGHT = 8;
    public static final int DRIVING_BACK_LEFT = 1;
    public static final int TURNING_BACK_LEFT = 2;
    public static final int DRIVING_BACK_RIGHT = 5;
    public static final int TURNING_BACK_RIGHT = 6;

    public static final int GYRO_DRIVETRAIN = 9;

    public static final int MOTOR = 11;

    private CAN() {
    }
  }

  // camera that finds other robots
  public static class DETECTION {
    public static final String CAM_NAME = "DetectionCam";

    public static final double CAM_FORWARD_METERS = Units.inchesToMeters(-9.0);
    public static final double CAM_LEFT_METERS = Units.inchesToMeters(0.0);
    public static final double CAM_HEIGHT_METERS = Units.inchesToMeters(22.5);
    public static final double CAM_TILT_DOWN_DEGREES = 12.0;
    public static final double CAM_FACING_DEGREES = 0.0;
    public static final int CAM_IMAGE_HEIGHT_PIXELS = 480;

    public static final int[] ROBOT_CLASS_IDS = {};
    public static final int[] RED_ROBOT_CLASS_IDS = {1};
    public static final int[] BLUE_ROBOT_CLASS_IDS = {2};
    public static final int[] GAME_PIECE_CLASS_IDS = {};

    public static final double ROBOT_HEIGHT_METERS = 0.4;
    public static final double GAME_PIECE_HEIGHT_METERS = 0.08;

    private DETECTION() {
    }
  }

  // camera that sees april tags
  public static class VISION {
    public static final String APRILTAG_CAM_NAME = "ApriltagCam";

    public static final Transform3d APRILTAG_CAM_TRANSFORM = new Transform3d(
        new Translation3d(Units.inchesToMeters(-16.0), Units.inchesToMeters(-2.0), Units.inchesToMeters(5.0)),
        new Rotation3d(0.0, 0.0, Units.degreesToRadians(180.0)));

    private VISION() {
    }
  }

  // autos and paths
  public static class AUTON {
    public static final PIDConstants TRANSLATION_PID = new PIDConstants(1.5, 0.0, 0.0);
    public static final PIDConstants ROTATION_PID = new PIDConstants(1.5, 0.0, 0.0);
    public static final boolean FOLLOW_BY_PROGRESS = true;

    // speed limits when button 3 drives to a path
    public static final double TELEOP_PATH_MAX_SPEED = 3.0; // meters per second
    public static final double TELEOP_PATH_MAX_ACCELERATION = 3.0; // meters per second squared
    public static final double TELEOP_PATH_MAX_TURN_SPEED = 360; // degrees per second
    public static final double TELEOP_PATH_MAX_TURN_ACCELERATION = 540; // degrees per second squared

    private AUTON() {
    }
  }

  // the single test motor
  public static class MOTOR {
    public static final int CURRENT_LIMIT = 40; // amps
    public static final double JOYSTICK_DEADBAND = 0.1;

    private MOTOR() {
    }
  }
}
