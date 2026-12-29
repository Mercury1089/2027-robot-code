package frc.robot;

import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.Meters;

import org.wpilib.hardware.bus.CANPort;

public final class Constants {

  public static class DS_USB {
    public static final int LEFT_STICK = 0;
    public static final int RIGHT_STICK = 1;

    private DS_USB() {
    }
  }

  public static class JOYSTICK_BUTTONS {
    public static final int BTN10 = 10;

    private JOYSTICK_BUTTONS() {
    }
  }

  public static class SWERVE {
    public static final double WHEEL_WIDTH = Inches.of(27 - 2 * (2 + 5.0 / 8)).in(Meters);
    public static final double WHEEL_LENGTH = Inches.of(32 - 2 * (2 + 5.0 / 8)).in(Meters);

    public static final double WHEEL_DIAMETER = 0.0762;
    public static final int PINION_TEETH = 13;
    public static final double MOTOR_REDUCTION = (45.0 * 22) / (PINION_TEETH * 15);

    public static final double NEO_FREE_SPEED_RPM = 5676.0;
    public static final double DRIVE_WHEEL_FREE_SPEED = (NEO_FREE_SPEED_RPM / 60) * (WHEEL_DIAMETER * Math.PI) / MOTOR_REDUCTION;

    public static final double MAX_DIRECTION_SPEED = 4;
    public static final double MAX_ROTATIONAL_SPEED = 2 * Math.PI;

    public static final double JOYSTICK_DEADBAND = 0.15;
    public static final boolean CUBED_DRIVE = true;

    private SWERVE() {
    }
  }

  public static class CAN {
    public static final CANPort BUS = CANPort.CAN_S0;

    public static final int DRIVING_FRONT_LEFT = 3;
    public static final int TURNING_FRONT_LEFT = 4;
    public static final int DRIVING_FRONT_RIGHT = 7;
    public static final int TURNING_FRONT_RIGHT = 8;
    public static final int DRIVING_BACK_LEFT = 1;
    public static final int TURNING_BACK_LEFT = 2;
    public static final int DRIVING_BACK_RIGHT = 5;
    public static final int TURNING_BACK_RIGHT = 6;

    private CAN() {
    }
  }

  public static class DETECTION {
    public static final String CAM_NAME = "DetectionCam";

    public static final double CAM_FORWARD_METERS = Inches.of(-9.0).in(Meters);
    public static final double CAM_LEFT_METERS = Inches.of(0.0).in(Meters);
    public static final double CAM_HEIGHT_METERS = Inches.of(22.5).in(Meters);
    public static final double CAM_TILT_DOWN_DEGREES = 12.0;
    public static final double CAM_FACING_DEGREES = 0.0;

    public static final int[] ROBOT_CLASS_IDS = {};
    public static final int[] RED_ROBOT_CLASS_IDS = {1};
    public static final int[] BLUE_ROBOT_CLASS_IDS = {2};
    public static final int[] GAME_PIECE_CLASS_IDS = {};

    public static final double ROBOT_HEIGHT_METERS = 0.4;
    public static final double ROBOT_LENGTH_METERS = 0.9;
    public static final double GAME_PIECE_HEIGHT_METERS = 0.08;

    public static final double SIGHTING_TIMEOUT_SECONDS = 0.5;

    private DETECTION() {
    }
  }

  public static class AUTON {
    public static final double DRIVE_FORWARD_SPEED = 0.25;
    public static final double DRIVE_FORWARD_SECONDS = 2.0;

    public static final double STOP_DISTANCE_METERS = 1.5;
    public static final double IN_FRONT_HALF_WIDTH_METERS = 0.6;
    public static final double DRIVE_UNTIL_ROBOT_MAX_SECONDS = 5.0;

    private AUTON() {
    }
  }
}
