package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import frc.robot.Constants.SWERVE;
import frc.robot.subsystems.drivetrain.Drivetrain;
import frc.robot.util.MercMath;

public class DriveCommands {

  // drive with the joysticks, cubed or squared so small moves are easier
  public static Command joyStickDrive(Supplier<Double> xSpeedSupplier, Supplier<Double> ySpeedSupplier,
      Supplier<Double> angularSpeedSupplier, Supplier<Boolean> cubedInputSupplier, Drivetrain drivetrain) {
    return new RunCommand(
        () -> drivetrain.drive(
            -curveInput(xSpeedSupplier.get(), cubedInputSupplier.get()),
            -curveInput(ySpeedSupplier.get(), cubedInputSupplier.get()),
            -curveInput(angularSpeedSupplier.get(), cubedInputSupplier.get())),
        drivetrain);
  }

  public static double curveInput(double input, boolean cubedInput) {
    double deadbanded = MathUtil.applyDeadband(input, SWERVE.JOYSTICK_DEADBAND);
    if (cubedInput) {
      return MercMath.cubeInput(deadbanded);
    }
    return MercMath.squareInput(deadbanded);
  }
}
