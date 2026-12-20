package frc.robot.util;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

// field info that depends on our alliance
public class KnownLocations {

  private static KnownLocations knownLocations = null;
  private static AprilTagFieldLayout fieldLayout = null;

  public final Alliance alliance;
  public final Rotation2d zeroGyroRotation;

  public static AprilTagFieldLayout getFieldLayout() {
    if (fieldLayout == null) {
      fieldLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);
    }
    return fieldLayout;
  }

  // blue until the driver station tells us our alliance
  public static KnownLocations getKnownLocations() {
    Alliance alliance = DriverStation.getAlliance().orElse(Alliance.Blue);
    if (knownLocations == null || knownLocations.alliance != alliance) {
      knownLocations = new KnownLocations(alliance);
    }
    return knownLocations;
  }

  private KnownLocations(Alliance alliance) {
    this.alliance = alliance;

    // which way the robot faces when it faces away from our driver station
    if (alliance == Alliance.Blue) {
      zeroGyroRotation = Rotation2d.fromDegrees(0);
    } else {
      zeroGyroRotation = Rotation2d.fromDegrees(180);
    }
  }
}
