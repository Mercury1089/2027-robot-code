package frc.robot.subsystems.drivetrain;

import java.util.Optional;

import org.photonvision.EstimatedRobotPose;

import com.mercury1089.reactivepathing.ReactivePathing;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.reduxrobotics.sensors.canandgyro.Canandgyro;
import com.reduxrobotics.sensors.canandgyro.CanandgyroSettings;

import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.AUTON;
import frc.robot.Constants.CAN;
import frc.robot.Constants.SWERVE;
import frc.robot.Constants.VISION;
import frc.robot.sensors.AprilTagCamera;
import frc.robot.util.KnownLocations;

public class Drivetrain extends SubsystemBase {

  private MAXSwerveModule frontLeftModule, frontRightModule, backLeftModule, backRightModule;
  private Canandgyro gyro;
  private SwerveDriveKinematics swerveKinematics;
  private SwerveDrivePoseEstimator odometry;
  private AprilTagCamera aprilTagCam;
  private Field2d smartdashField;

  private boolean allianceKnownAtReset = false;
  private boolean isAprilTagCamUpdating = false;
  private int visionTagsSeen = 0;
  private double visionAgeSeconds = -1;

  public Drivetrain() {
    // the last number is how each module is turned on the robot
    frontLeftModule = new MAXSwerveModule(CAN.DRIVING_FRONT_LEFT, CAN.TURNING_FRONT_LEFT, -Math.PI / 2);
    frontRightModule = new MAXSwerveModule(CAN.DRIVING_FRONT_RIGHT, CAN.TURNING_FRONT_RIGHT, 0);
    backLeftModule = new MAXSwerveModule(CAN.DRIVING_BACK_LEFT, CAN.TURNING_BACK_LEFT, Math.PI);
    backRightModule = new MAXSwerveModule(CAN.DRIVING_BACK_RIGHT, CAN.TURNING_BACK_RIGHT, Math.PI / 2);

    gyro = new Canandgyro(CAN.GYRO_DRIVETRAIN);
    gyro.setSettings(new CanandgyroSettings());

    aprilTagCam = new AprilTagCamera(VISION.APRILTAG_CAM_NAME, VISION.APRILTAG_CAM_TRANSFORM);

    smartdashField = new Field2d();
    SmartDashboard.putData("Swerve Odometry", smartdashField);

    // where each module is from the center of the robot: front left, front right, back left, back right
    double widthFromCenter = Units.inchesToMeters(SWERVE.WHEEL_WIDTH) / 2;
    double lengthFromCenter = Units.inchesToMeters(SWERVE.WHEEL_LENGTH) / 2;

    swerveKinematics = new SwerveDriveKinematics(
        new Translation2d(lengthFromCenter, widthFromCenter),
        new Translation2d(lengthFromCenter, -widthFromCenter),
        new Translation2d(-lengthFromCenter, widthFromCenter),
        new Translation2d(-lengthFromCenter, -widthFromCenter));

    // start in the middle of the field until an auto or the cameras say where we are
    Pose2d startPose = new Pose2d(
        KnownLocations.getFieldLayout().getFieldLength() / 2,
        KnownLocations.getFieldLayout().getFieldWidth() / 2,
        getRotation());
    odometry = new SwerveDrivePoseEstimator(swerveKinematics, getRotation(), getModulePositions(), startPose);

    configureAutoBuilder();
  }

  // sets up PathPlanner and Reactive Pathing to drive this robot
  private void configureAutoBuilder() {
    try {
      RobotConfig config = RobotConfig.fromGUISettings();

      ReactivePathing.configure(
          () -> getPose(),
          (pose) -> resetPose(pose),
          () -> getRobotRelativeSpeeds(),
          (speeds, feedforwards) -> drive(speeds),
          new PPHolonomicDriveController(AUTON.TRANSLATION_PID, AUTON.ROTATION_PID),
          config,
          () -> KnownLocations.getKnownLocations().alliance == Alliance.Red,
          this);
    } catch (Exception e) {
      DriverStation.reportError("Failed to load PathPlanner config and configure ReactivePathing: " + e.getMessage(), e.getStackTrace());
    }

    PathPlannerLogging.setLogActivePathCallback((poses) -> smartdashField.getObject("path").setPoses(poses));
  }

  public Pose2d getPose() {
    return odometry.getEstimatedPosition();
  }

  public void resetPose(Pose2d pose) {
    odometry.resetPosition(getRotation(), getModulePositions(), pose);
  }

  // the robot should face away from its own driver station when this runs
  public void resetGyro() {
    allianceKnownAtReset = DriverStation.getAlliance().isPresent();
    resetPose(new Pose2d(getPose().getTranslation(), KnownLocations.getKnownLocations().zeroGyroRotation));
  }

  public void recalibrateGyro() {
    gyro.startCalibration();
  }

  public Rotation2d getRotation() {
    return gyro.getRotation2d().plus(Rotation2d.fromDegrees(180));
  }

  public SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        frontLeftModule.getPosition(),
        frontRightModule.getPosition(),
        backLeftModule.getPosition(),
        backRightModule.getPosition()
    };
  }

  public ChassisSpeeds getRobotRelativeSpeeds() {
    return swerveKinematics.toChassisSpeeds(new SwerveModuleState[] {
        frontLeftModule.getState(),
        frontRightModule.getState(),
        backLeftModule.getState(),
        backRightModule.getState()
    });
  }

  // joystick driving: numbers from -1 to 1, forward is away from your driver station
  public void drive(double xSpeed, double ySpeed, double angularSpeed) {
    ChassisSpeeds speeds = new ChassisSpeeds(
        xSpeed * SWERVE.MAX_DIRECTION_SPEED,
        ySpeed * SWERVE.MAX_DIRECTION_SPEED,
        angularSpeed * SWERVE.MAX_ROTATIONAL_SPEED);

    Rotation2d fieldRotation = getPose().getRotation().plus(KnownLocations.getKnownLocations().zeroGyroRotation);
    drive(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, fieldRotation));
  }

  // speeds from the robot's point of view, used by paths too
  public void drive(ChassisSpeeds robotRelativeSpeeds) {
    ChassisSpeeds discretizedSpeeds = ChassisSpeeds.discretize(robotRelativeSpeeds, TimedRobot.kDefaultPeriod);
    SwerveModuleState[] moduleStates = swerveKinematics.toSwerveModuleStates(discretizedSpeeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(moduleStates, SWERVE.MAX_DIRECTION_SPEED);

    frontLeftModule.setDesiredState(moduleStates[0]);
    frontRightModule.setDesiredState(moduleStates[1]);
    backLeftModule.setDesiredState(moduleStates[2]);
    backRightModule.setDesiredState(moduleStates[3]);
  }

  // adds the april tag camera's pose to odometry, true if it was used
  private boolean addVisionMeasurement() {
    Optional<EstimatedRobotPose> result = aprilTagCam.getGlobalPose();
    if (result.isEmpty()) {
      return false;
    }

    EstimatedRobotPose estimate = result.get();
    visionTagsSeen = estimate.targetsUsed.size();
    visionAgeSeconds = Timer.getFPGATimestamp() - estimate.timestampSeconds;
    smartdashField.getObject("Vision Pose").setPose(estimate.estimatedPose.toPose2d());

    if (aprilTagCam.rejectUpdate(estimate)) {
      return false;
    }

    odometry.addVisionMeasurement(estimate.estimatedPose.toPose2d(), estimate.timestampSeconds, aprilTagCam.getEstimationStdDevs());
    return true;
  }

  @Override
  public void periodic() {
    // the alliance can arrive after the robot turns on, so face the right way once it does
    if (!allianceKnownAtReset && DriverStation.isDisabled() && DriverStation.getAlliance().isPresent()) {
      resetGyro();
    }

    odometry.update(getRotation(), getModulePositions());
    isAprilTagCamUpdating = addVisionMeasurement();
    smartdashField.setRobotPose(getPose());

    SmartDashboard.putNumber("Drivetrain/CurrentPose X", getPose().getX());
    SmartDashboard.putNumber("Drivetrain/CurrentPose Y", getPose().getY());
    SmartDashboard.putNumber("Drivetrain/CurrentPose Rotation", getPose().getRotation().getDegrees());
    SmartDashboard.putNumber("Drivetrain/getRotation", getRotation().getDegrees());
    SmartDashboard.putBoolean("Drivetrain/isAprilTagCamUpdating", isAprilTagCamUpdating);
    SmartDashboard.putBoolean("Drivetrain/isAprilTagCamConnected", aprilTagCam.isConnected());
    SmartDashboard.putNumber("Drivetrain/Vision Tags Seen", visionTagsSeen);
    SmartDashboard.putNumber("Drivetrain/Vision Age Seconds", visionAgeSeconds);
  }
}
