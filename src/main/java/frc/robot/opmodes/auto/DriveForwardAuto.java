package frc.robot.opmodes.auto;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import frc.robot.Constants.AUTON;
import frc.robot.Robot;

@Autonomous(name = "Drive Forward")
public class DriveForwardAuto implements OpMode {
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public DriveForwardAuto(Robot robot) {
    enabled.onTrue(robot.drivetrain.driveForward(AUTON.DRIVE_FORWARD_SPEED)
        .withTimeout(Seconds.of(AUTON.DRIVE_FORWARD_SECONDS)));
  }
}
