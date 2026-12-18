package frc.robot;

import java.util.function.Supplier;

import com.mercury1089.detection.Camera;
import com.mercury1089.reactivepathing.ReactivePathing;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.DETECTION;
import frc.robot.Constants.DS_USB;
import frc.robot.Constants.JOYSTICK_BUTTONS;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.Motor;
import frc.robot.subsystems.drivetrain.Drivetrain;

public class RobotContainer {

  private CommandJoystick rightJoystick, leftJoystick;
  private CommandXboxController gamepad;

  private Trigger left10, left11, gamepadA, gamepadB;

  private Supplier<Double> gamepadLeftY;
  private Supplier<Double> driveX, driveY, driveRotation;

  private Drivetrain drivetrain;
  private Motor motor;
  private SendableChooser<Command> autoChooser;
  private Camera detectionCamera;

  private boolean cubedDrive = true;

  public RobotContainer() {
    leftJoystick = new CommandJoystick(DS_USB.LEFT_STICK);
    rightJoystick = new CommandJoystick(DS_USB.RIGHT_STICK);
    gamepad = new CommandXboxController(DS_USB.GAMEPAD);
    configureBindings();

    drivetrain = new Drivetrain();
    drivetrain.resetGyro();

    motor = new Motor();

    configureDetection();

    if (Constants.AUTON.FOLLOW_BY_PROGRESS) {
      ReactivePathing.followByProgress();
    } else {
      ReactivePathing.followByTime();
    }

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);

    SmartDashboard.putBoolean("Drivetrain/Cubed Drive", cubedDrive);

    drivetrain.setDefaultCommand(DriveCommands.joyStickDrive(driveX, driveY, driveRotation, () -> cubedDrive, drivetrain));
    
    motor.setDefaultCommand(new RunCommand(
      () -> motor.setSpeed(-MathUtil.applyDeadband(gamepadLeftY.get(), Constants.MOTOR.JOYSTICK_DEADBAND)), motor));

    left10.onTrue(new InstantCommand(() -> drivetrain.resetGyro(), drivetrain).ignoringDisable(true));
    left11.onTrue(new InstantCommand(() -> drivetrain.recalibrateGyro(), drivetrain).ignoringDisable(true));

    ReactivePathing.stopWhenDriverMoves(() -> driveX.get(), () -> driveY.get(), () -> driveRotation.get());
    PathConstraints teleopConstraints = new PathConstraints(
        3.0, 3.0, Units.degreesToRadians(360), Units.degreesToRadians(540));
    rightJoystick.button(3).and(DriverStation::isTeleop)
        .whileTrue(ReactivePathing.pathfindThenFollowPath("straight", teleopConstraints));

    


    //gamepadA.whileTrue(new RunCommand(() -> motor.setSpeed(0.5), motor));
    gamepadA.onTrue(
      new SequentialCommandGroup(
        new RunCommand(() -> motor.setSpeed(1.0), motor).withTimeout(2.0),
        new RunCommand(() -> motor.stop(), motor).withTimeout(2.0),
        new RunCommand(() -> motor.setSpeed(0.5), motor)
      )
    );
    // gamepadA.onTrue(new RunCommand(() -> motor.setSpeed(1.0), motor));

    // gamepadB.onTrue(new RunCommand(() -> motor.stop(), motor));
    


  }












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
        .gamePieceHeight(DETECTION.GAME_PIECE_HEIGHT_METERS);
    SmartDashboard.putData("Detection Camera", detectionCamera);

    ReactivePathing.watchForRobots(detectionCamera);

    SmartDashboard.putBoolean("Auto/React to cameras", true);
    ReactivePathing.reactOnlyWhen(() -> SmartDashboard.getBoolean("Auto/React to cameras", true));
  }

  private void configureBindings() {
    left10 = leftJoystick.button(JOYSTICK_BUTTONS.BTN10);
    left11 = leftJoystick.button(JOYSTICK_BUTTONS.BTN11);

    gamepadA = gamepad.a();
    gamepadB = gamepad.b();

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
