package frc.robot.opmodes.teleop;

import org.wpilib.opmode.OpMode;
import org.wpilib.opmode.Teleop;

import frc.robot.Constants.JOYSTICK_BUTTONS;
import frc.robot.Robot;

@Teleop(name = "Drive")
public class DriveTeleop implements OpMode {
  public DriveTeleop(Robot robot) {
    robot.drivetrain.setDefaultCommand(robot.drivetrain.joystickDrive(
        () -> robot.leftJoystick.getY(),
        () -> robot.leftJoystick.getX(),
        () -> robot.rightJoystick.getX()));

    robot.leftJoystick.getHID().button(JOYSTICK_BUTTONS.BTN10).onTrue(robot.drivetrain.resetGyroCommand());
  }
}
