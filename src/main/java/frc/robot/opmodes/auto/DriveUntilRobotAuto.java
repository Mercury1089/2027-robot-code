package frc.robot.opmodes.auto;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.OpMode;

import frc.robot.Constants.AUTON;
import frc.robot.Robot;

@Autonomous(name = "Drive Until Robot Seen")
public class DriveUntilRobotAuto implements OpMode {
  private final Trigger enabled = new Trigger(RobotState::isEnabled);

  public DriveUntilRobotAuto(Robot robot) {
    enabled.onTrue(robot.drivetrain.driveForward(AUTON.DRIVE_FORWARD_SPEED)
        .until(() -> robot.detection.seesRobotInFront(AUTON.STOP_DISTANCE_METERS, AUTON.IN_FRONT_HALF_WIDTH_METERS))
        .named("Drive Until Robot Seen")
        .withTimeout(Seconds.of(AUTON.DRIVE_UNTIL_ROBOT_MAX_SECONDS)));
  }
}
