package frc.robot.subsystems.drivetrain;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;

// one REV MAXSwerve module: a drive motor, a turn motor and the turn encoder
public class MAXSwerveModule {
  private SparkMax drivingSpark;
  private SparkMax turningSpark;

  private RelativeEncoder drivingEncoder;
  private AbsoluteEncoder turningEncoder;

  private SparkClosedLoopController drivingController;
  private SparkClosedLoopController turningController;

  private double chassisAngularOffset;
  private SwerveModuleState desiredState = new SwerveModuleState();

  public MAXSwerveModule(int drivingCANId, int turningCANId, double chassisAngularOffset) {
    drivingSpark = new SparkMax(drivingCANId, MotorType.kBrushless);
    turningSpark = new SparkMax(turningCANId, MotorType.kBrushless);

    drivingEncoder = drivingSpark.getEncoder();
    turningEncoder = turningSpark.getAbsoluteEncoder();

    drivingController = drivingSpark.getClosedLoopController();
    turningController = turningSpark.getClosedLoopController();

    // reset the sparks to a known state, apply our settings, and keep them after a power cycle
    drivingSpark.configure(Configs.MAXSwerveModule.drivingConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    turningSpark.configure(Configs.MAXSwerveModule.turningConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    this.chassisAngularOffset = chassisAngularOffset;
    drivingEncoder.setPosition(0);
  }

  // which way the wheel points compared to the robot
  private Rotation2d getAngle() {
    return new Rotation2d(turningEncoder.getPosition() - chassisAngularOffset);
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(drivingEncoder.getVelocity(), getAngle());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(drivingEncoder.getPosition(), getAngle());
  }

  public void setDesiredState(SwerveModuleState state) {
    // turn the robot angle into the module's own angle
    SwerveModuleState moduleState = new SwerveModuleState(
        state.speedMetersPerSecond,
        state.angle.plus(Rotation2d.fromRadians(chassisAngularOffset)));

    // never turn the wheel more than 90 degrees, drive backwards instead
    moduleState.optimize(new Rotation2d(turningEncoder.getPosition()));

    drivingController.setSetpoint(moduleState.speedMetersPerSecond, ControlType.kVelocity);
    turningController.setSetpoint(moduleState.angle.getRadians(), ControlType.kPosition);

    desiredState = state;
  }

  public SwerveModuleState getDesiredState() {
    return desiredState;
  }
}
