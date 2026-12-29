package frc.robot.drivetrain;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.config.EncoderPreset;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

import frc.robot.Constants.CAN;
import frc.robot.Constants.SWERVE;

public class MAXSwerveModule {
  private static final double METERS_PER_MOTOR_TURN = SWERVE.WHEEL_DIAMETER * Math.PI / SWERVE.MOTOR_REDUCTION;
  private static final double METERS_PER_SECOND_PER_RPM = METERS_PER_MOTOR_TURN / 60.0;

  private SparkMax drivingSpark;
  private SparkMax turningSpark;

  private RelativeEncoder drivingEncoder;
  private AbsoluteEncoder turningEncoder;

  private SparkClosedLoopController drivingController;
  private SparkClosedLoopController turningController;

  private double chassisAngularOffset;

  public MAXSwerveModule(int drivingCANId, int turningCANId, double chassisAngularOffset) {
    drivingSpark = new SparkMax(CAN.BUS, drivingCANId, MotorType.kBrushless);
    turningSpark = new SparkMax(CAN.BUS, turningCANId, MotorType.kBrushless);

    drivingEncoder = drivingSpark.getEncoder();
    turningEncoder = turningSpark.getAbsoluteEncoder();

    drivingController = drivingSpark.getClosedLoopController();
    turningController = turningSpark.getClosedLoopController();

    drivingSpark.configure(drivingConfig(), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    turningSpark.configure(turningConfig(), ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    this.chassisAngularOffset = chassisAngularOffset;
    drivingEncoder.setPosition(0);
  }

  private static SparkMaxConfig drivingConfig() {
    double kP = 0.04 * METERS_PER_SECOND_PER_RPM;
    double kV = (12.0 / SWERVE.DRIVE_WHEEL_FREE_SPEED) * METERS_PER_SECOND_PER_RPM;

    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(50);
    config.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(kP, 0, 0)
        .outputRange(-1, 1)
        .feedForward.kV(kV);
    return config;
  }

  private static SparkMaxConfig turningConfig() {
    double kP = 1.0 * 2 * Math.PI;

    SparkMaxConfig config = new SparkMaxConfig();
    config
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(20);
    config.absoluteEncoder
        .apply(EncoderPreset.kREV_ThroughBoreEncoder)
        .inverted(true);
    config.closedLoop
        .feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .pid(kP, 0, 0)
        .outputRange(-1, 1)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0, 1);
    return config;
  }

  private double getTurningRadians() {
    return turningEncoder.getPosition().get() * 2 * Math.PI;
  }

  private Rotation2d getAngle() {
    return new Rotation2d(getTurningRadians() - chassisAngularOffset);
  }

  public SwerveModuleVelocity getVelocity() {
    return new SwerveModuleVelocity(drivingEncoder.getVelocity().get() * METERS_PER_SECOND_PER_RPM, getAngle());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(drivingEncoder.getPosition().get() * METERS_PER_MOTOR_TURN, getAngle());
  }

  public void setTargetVelocity(SwerveModuleVelocity target) {
    SwerveModuleVelocity moduleTarget = new SwerveModuleVelocity(
        target.velocity,
        target.angle.plus(Rotation2d.fromRadians(chassisAngularOffset)));

    moduleTarget = moduleTarget.optimize(new Rotation2d(getTurningRadians()));

    double turnRotations = moduleTarget.angle.getRadians() / (2 * Math.PI);
    if (turnRotations < 0) {
      turnRotations = turnRotations + 1;
    }

    drivingController.setSetpoint(moduleTarget.velocity / METERS_PER_SECOND_PER_RPM, ControlType.kVelocity);
    turningController.setSetpoint(turnRotations, ControlType.kPosition);
  }

  public void stop() {
    drivingSpark.stopMotor();
    turningSpark.stopMotor();
  }
}
