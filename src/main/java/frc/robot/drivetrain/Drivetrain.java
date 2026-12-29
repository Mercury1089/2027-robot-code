package frc.robot.drivetrain;

import java.util.Optional;
import java.util.function.DoubleSupplier;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.hardware.imu.OnboardIMU;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;
import org.wpilib.telemetry.Telemetry;

import frc.robot.Constants.CAN;
import frc.robot.Constants.SWERVE;

public class Drivetrain implements Mechanism {

  private MAXSwerveModule frontLeftModule, frontRightModule, backLeftModule, backRightModule;
  private OnboardIMU gyro;
  private SwerveDriveKinematics swerveKinematics;
  private SwerveDrivePoseEstimator odometry;

  public Drivetrain() {
    frontLeftModule = new MAXSwerveModule(CAN.DRIVING_FRONT_LEFT, CAN.TURNING_FRONT_LEFT, -Math.PI / 2);
    frontRightModule = new MAXSwerveModule(CAN.DRIVING_FRONT_RIGHT, CAN.TURNING_FRONT_RIGHT, 0);
    backLeftModule = new MAXSwerveModule(CAN.DRIVING_BACK_LEFT, CAN.TURNING_BACK_LEFT, Math.PI);
    backRightModule = new MAXSwerveModule(CAN.DRIVING_BACK_RIGHT, CAN.TURNING_BACK_RIGHT, Math.PI / 2);

    gyro = new OnboardIMU(OnboardIMU.MountOrientation.FLAT);

    double widthFromCenter = SWERVE.WHEEL_WIDTH / 2;
    double lengthFromCenter = SWERVE.WHEEL_LENGTH / 2;

    swerveKinematics = new SwerveDriveKinematics(
        new Translation2d(lengthFromCenter, widthFromCenter),
        new Translation2d(lengthFromCenter, -widthFromCenter),
        new Translation2d(-lengthFromCenter, widthFromCenter),
        new Translation2d(-lengthFromCenter, -widthFromCenter));

    odometry = new SwerveDrivePoseEstimator(swerveKinematics, getGyroRotation(), getModulePositions(), Pose2d.ZERO);
  }

  public Pose2d getPose() {
    return odometry.getEstimatedPosition();
  }

  public void resetPose(Pose2d pose) {
    odometry.resetPosition(getGyroRotation(), getModulePositions(), pose);
  }

  public void resetGyro() {
    resetPose(new Pose2d(getPose().getTranslation(), getDriverForward()));
  }

  private Rotation2d getDriverForward() {
    Optional<Alliance> alliance = MatchState.getAlliance();
    if (alliance.isPresent() && alliance.get() == Alliance.RED) {
      return Rotation2d.k180deg;
    }
    return Rotation2d.ZERO;
  }

  public Rotation2d getGyroRotation() {
    return gyro.getRotation2d();
  }

  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        frontLeftModule.getPosition(),
        frontRightModule.getPosition(),
        backLeftModule.getPosition(),
        backRightModule.getPosition()
    };
  }

  public ChassisVelocities getRobotRelativeVelocities() {
    return swerveKinematics.toChassisVelocities(
        frontLeftModule.getVelocity(),
        frontRightModule.getVelocity(),
        backLeftModule.getVelocity(),
        backRightModule.getVelocity());
  }

  public void driveFieldRelative(double xSpeed, double ySpeed, double angularSpeed) {
    ChassisVelocities velocities = new ChassisVelocities(
        xSpeed * SWERVE.MAX_DIRECTION_SPEED,
        ySpeed * SWERVE.MAX_DIRECTION_SPEED,
        angularSpeed * SWERVE.MAX_ROTATIONAL_SPEED);

    Rotation2d driverRotation = getPose().getRotation().minus(getDriverForward());
    driveRobotRelative(velocities.toRobotRelative(driverRotation));
  }

  public void driveRobotRelative(ChassisVelocities velocities) {
    ChassisVelocities discretized = velocities.discretize(0.02);
    SwerveModuleVelocity[] moduleVelocities = swerveKinematics.toSwerveModuleVelocities(discretized);
    moduleVelocities = SwerveDriveKinematics.desaturateWheelVelocities(moduleVelocities, SWERVE.MAX_DIRECTION_SPEED);

    frontLeftModule.setTargetVelocity(moduleVelocities[0]);
    frontRightModule.setTargetVelocity(moduleVelocities[1]);
    backLeftModule.setTargetVelocity(moduleVelocities[2]);
    backRightModule.setTargetVelocity(moduleVelocities[3]);
  }

  public void stop() {
    frontLeftModule.stop();
    frontRightModule.stop();
    backLeftModule.stop();
    backRightModule.stop();
  }

  @Override
  public Command idle() {
    return runRepeatedly(() -> stop()).named("Drivetrain.Stop");
  }

  public Command joystickDrive(DoubleSupplier xSpeed, DoubleSupplier ySpeed, DoubleSupplier angularSpeed) {
    return runRepeatedly(() -> driveFieldRelative(
        -curveInput(xSpeed.getAsDouble()),
        -curveInput(ySpeed.getAsDouble()),
        -curveInput(angularSpeed.getAsDouble())))
        .named("Drivetrain.JoystickDrive");
  }

  public Command driveForward(double speed) {
    return runRepeatedly(() -> driveRobotRelative(new ChassisVelocities(speed * SWERVE.MAX_DIRECTION_SPEED, 0, 0)))
        .named("Drivetrain.DriveForward");
  }

  public Command resetGyroCommand() {
    return run(coroutine -> resetGyro()).named("Drivetrain.ResetGyro");
  }

  private double curveInput(double input) {
    double deadbanded = MathUtil.applyDeadband(input, SWERVE.JOYSTICK_DEADBAND);
    if (SWERVE.CUBED_DRIVE) {
      return deadbanded * deadbanded * deadbanded;
    }
    if (deadbanded > 0) {
      return deadbanded * deadbanded;
    }
    return -(deadbanded * deadbanded);
  }

  public void update() {
    odometry.update(getGyroRotation(), getModulePositions());

    Telemetry.log("Drivetrain/Pose", getPose(), Pose2d.struct);
    Telemetry.log("Drivetrain/Pose X", getPose().getX());
    Telemetry.log("Drivetrain/Pose Y", getPose().getY());
    Telemetry.log("Drivetrain/Pose Rotation", getPose().getRotation().getDegrees());
    Telemetry.log("Drivetrain/Gyro", getGyroRotation().getDegrees());
  }
}
