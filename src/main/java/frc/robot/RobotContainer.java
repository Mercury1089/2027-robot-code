package frc.robot;

import java.util.function.Supplier;

import com.mercury1089.detection.Camera;
import com.mercury1089.reactivepathing.ReactivePathing;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.AUTON;
import frc.robot.Constants.DETECTION;
import frc.robot.Constants.DS_USB;
import frc.robot.Constants.JOYSTICK_BUTTONS;
import frc.robot.Constants.MOTOR;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.Motor;
import frc.robot.subsystems.drivetrain.Drivetrain;

public class RobotContainer {

  private CommandJoystick rightJoystick, leftJoystick;
  private CommandXboxController gamepad;

  private Trigger left10, left11, right3, gamepadA;

  private Supplier<Double> gamepadLeftY;
  private Supplier<Double> driveX, driveY, driveRotation;

  private Drivetrain drivetrain;
  private Motor motor;
  private Camera detectionCamera;
  private SendableChooser<Command> autoChooser;

  private boolean cubedDrive = true;

  public RobotContainer() {

    // buttons & bindings
    leftJoystick = new CommandJoystick(DS_USB.LEFT_STICK);
    rightJoystick = new CommandJoystick(DS_USB.RIGHT_STICK);
    gamepad = new CommandXboxController(DS_USB.GAMEPAD);
    configureBindings();

    // subsystems
    drivetrain = new Drivetrain();
    drivetrain.resetGyro();

    motor = new Motor();

    configureDetection();

    // paths follow by progress or by time
    if (AUTON.FOLLOW_BY_PROGRESS) {
      ReactivePathing.followByProgress();
    } else {
      ReactivePathing.followByTime();
    }

    // auto chooser, empty if PathPlanner failed to set up
    if (AutoBuilder.isConfigured()) {
      autoChooser = AutoBuilder.buildAutoChooser();
    } else {
      autoChooser = new SendableChooser<Command>();
    }
    SmartDashboard.putData("Auto Chooser", autoChooser);

    // default commands
    SmartDashboard.putBoolean("Drivetrain/Cubed Drive", cubedDrive);
    drivetrain.setDefaultCommand(DriveCommands.joyStickDrive(driveX, driveY, driveRotation,
        () -> SmartDashboard.getBoolean("Drivetrain/Cubed Drive", cubedDrive), drivetrain));

    motor.setDefaultCommand(new RunCommand(
        () -> motor.setSpeed(-MathUtil.applyDeadband(gamepadLeftY.get(), MOTOR.JOYSTICK_DEADBAND)), motor));

    // gyro buttons
    left10.onTrue(new InstantCommand(() -> drivetrain.resetGyro(), drivetrain).ignoringDisable(true));
    left11.onTrue(new InstantCommand(() -> drivetrain.recalibrateGyro(), drivetrain).ignoringDisable(true));

    // hold button 3 in teleop to drive the straight path, moving a stick stops it
    ReactivePathing.stopWhenDriverMoves(() -> driveX.get(), () -> driveY.get(), () -> driveRotation.get());
    PathConstraints teleopConstraints = new PathConstraints(
        AUTON.TELEOP_PATH_MAX_SPEED,
        AUTON.TELEOP_PATH_MAX_ACCELERATION,
        Units.degreesToRadians(AUTON.TELEOP_PATH_MAX_TURN_SPEED),
        Units.degreesToRadians(AUTON.TELEOP_PATH_MAX_TURN_ACCELERATION));
    right3.and(() -> DriverStation.isTeleop())
        .whileTrue(ReactivePathing.pathfindThenFollowPath("straight", teleopConstraints));

    // gamepad A: full speed for 2 seconds, stop for 2 seconds, then half speed
    gamepadA.onTrue(new SequentialCommandGroup(
        new RunCommand(() -> motor.setSpeed(1.0), motor).withTimeout(2.0),
        new RunCommand(() -> motor.stop(), motor).withTimeout(2.0),
        new RunCommand(() -> motor.setSpeed(0.5), motor)));
  }

  // sets up the camera that finds other robots
  private void configureDetection() {
    detectionCamera = Camera.photonVision(DETECTION.CAM_NAME)
        .mountedAt(
            DETECTION.CAM_FORWARD_METERS,
            DETECTION.CAM_LEFT_METERS,
            DETECTION.CAM_HEIGHT_METERS,
            DETECTION.CAM_TILT_DOWN_DEGREES,
            DETECTION.CAM_FACING_DEGREES)
        .robotClasses(DETECTION.ROBOT_CLASS_IDS)
        .redRobotClasses(DETECTION.RED_ROBOT_CLASS_IDS)
        .blueRobotClasses(DETECTION.BLUE_ROBOT_CLASS_IDS)
        .gamePieceClasses(DETECTION.GAME_PIECE_CLASS_IDS)
        .robotHeight(DETECTION.ROBOT_HEIGHT_METERS)
        .gamePieceHeight(DETECTION.GAME_PIECE_HEIGHT_METERS)
        .imageHeight(DETECTION.CAM_IMAGE_HEIGHT_PIXELS);
    SmartDashboard.putData("Detection Camera", detectionCamera);

    // paths react to robots the camera sees, turn it off on the dashboard
    ReactivePathing.watchForRobots(detectionCamera);
    SmartDashboard.putBoolean("Auto/React to cameras", true);
    SmartDashboard.putString("Reactive Pathing/Step", "IDLE");
    ReactivePathing.reactOnlyWhen(() -> SmartDashboard.getBoolean("Auto/React to cameras", true));
  }

  private void configureBindings() {
    left10 = leftJoystick.button(JOYSTICK_BUTTONS.BTN10);
    left11 = leftJoystick.button(JOYSTICK_BUTTONS.BTN11);
    right3 = rightJoystick.button(JOYSTICK_BUTTONS.BTN3);

    gamepadA = gamepad.a();

    gamepadLeftY = () -> gamepad.getLeftY();

    driveX = () -> leftJoystick.getY();
    driveY = () -> leftJoystick.getX();
    driveRotation = () -> rightJoystick.getX();
  }

  public Drivetrain getDrivetrain() {
    return drivetrain;
  }

  public Camera getDetectionCamera() {
    return detectionCamera;
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
