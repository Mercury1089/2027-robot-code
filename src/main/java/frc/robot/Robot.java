package frc.robot;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandJoystick;
import org.wpilib.framework.OpModeRobot;

import frc.robot.Constants.DS_USB;
import frc.robot.drivetrain.Drivetrain;

public class Robot extends OpModeRobot {
  public final Drivetrain drivetrain = new Drivetrain();
  public final Detection detection = new Detection();

  public final CommandJoystick leftJoystick = new CommandJoystick(DS_USB.LEFT_STICK);
  public final CommandJoystick rightJoystick = new CommandJoystick(DS_USB.RIGHT_STICK);

  private final Scheduler scheduler = Scheduler.getDefault();

  public Robot() {
    drivetrain.setDefaultCommand(drivetrain.idle());
  }

  @Override
  public void robotPeriodic() {
    drivetrain.update();
    detection.update();
    scheduler.run();
  }
}
