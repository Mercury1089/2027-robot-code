package frc.robot;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.networktables.GenericSubscriber;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTableValue;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;

import frc.robot.Constants.DETECTION;

public class Detection {

  public static class Sighting {
    public final int classId;
    public final double confidence;
    public final boolean isRobot;
    public final double x;
    public final double y;

    public Sighting(int classId, double confidence, boolean isRobot, double x, double y) {
      this.classId = classId;
      this.confidence = confidence;
      this.isRobot = isRobot;
      this.x = x;
      this.y = y;
    }

    public double getDistance() {
      return Math.hypot(x, y);
    }

    public Rotation2d getHeading() {
      return new Rotation2d(Math.atan2(y, x));
    }

    public boolean isRed() {
      return contains(DETECTION.RED_ROBOT_CLASS_IDS, classId);
    }

    public boolean isBlue() {
      return contains(DETECTION.BLUE_ROBOT_CLASS_IDS, classId);
    }

    public Translation2d getFieldPosition(Pose2d robotPose) {
      Translation2d fromRobot = new Translation2d(x, y).rotateBy(robotPose.getRotation());
      return robotPose.getTranslation().plus(fromRobot);
    }
  }

  private GenericSubscriber resultSubscriber;
  private List<Sighting> robots = new ArrayList<>();
  private List<Sighting> gamePieces = new ArrayList<>();
  private double lastResultTime = -1;
  private double lastRobotTime = -1;
  private double lastGamePieceTime = -1;
  private long lastResultChange = -1;
  private String status = "Waiting for PhotonVision";

  public Detection() {
    resultSubscriber = NetworkTableInstance.getDefault()
        .getTable("photonvision")
        .getSubTable(DETECTION.CAM_NAME)
        .getTopic("rawBytes")
        .genericSubscribe(PubSubOption.SEND_ALL, PubSubOption.periodic(0.01));
  }

  public void update() {
    double now = Timer.getTimestamp();
    NetworkTableValue value = resultSubscriber.get();

    if (value.isRaw() && value.getTime() != lastResultChange) {
      lastResultChange = value.getTime();
      lastResultTime = now;
      readResult(value.getRaw(), now);
    }

    if (lastResultTime < 0) {
      status = "Waiting for PhotonVision camera " + DETECTION.CAM_NAME;
    } else if (now - lastResultTime > 1.0) {
      status = "No data from " + DETECTION.CAM_NAME + " for " + Math.round(now - lastResultTime) + " s";
    } else if (DETECTION.ROBOT_CLASS_IDS.length == 0 && DETECTION.RED_ROBOT_CLASS_IDS.length == 0
        && DETECTION.BLUE_ROBOT_CLASS_IDS.length == 0 && DETECTION.GAME_PIECE_CLASS_IDS.length == 0) {
      status = "No class IDs set in Constants.DETECTION";
    } else {
      status = "OK";
    }

    if (now - lastRobotTime > DETECTION.SIGHTING_TIMEOUT_SECONDS) {
      robots = new ArrayList<>();
    }
    if (now - lastGamePieceTime > DETECTION.SIGHTING_TIMEOUT_SECONDS) {
      gamePieces = new ArrayList<>();
    }

    Telemetry.log("Detection/Status", status);
    Telemetry.log("Detection/Connected", isConnected());
    Telemetry.log("Detection/Robots Seen", robots.size());
    Telemetry.log("Detection/Game Pieces Seen", gamePieces.size());
    Sighting closest = getClosestRobot();
    if (closest == null) {
      Telemetry.log("Detection/Closest Robot Distance", -1.0);
      Telemetry.log("Detection/Closest Robot Heading", 0.0);
    } else {
      Telemetry.log("Detection/Closest Robot Distance", closest.getDistance());
      Telemetry.log("Detection/Closest Robot Heading", closest.getHeading().getDegrees());
    }
  }

  private void readResult(byte[] data, double now) {
    List<Sighting> newRobots = new ArrayList<>();
    List<Sighting> newGamePieces = new ArrayList<>();

    try {
      ByteBuffer packet = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);

      for (int i = 0; i < 4; i++) {
        packet.getLong();
      }

      int targetCount = packet.get() & 0xff;
      for (int i = 0; i < targetCount; i++) {
        double yaw = packet.getDouble();
        double pitch = packet.getDouble();
        packet.getDouble();
        packet.getDouble();
        packet.getInt();
        int classId = packet.getInt();
        double confidence = packet.getFloat();
        for (int j = 0; j < 14; j++) {
          packet.getDouble();
        }
        packet.getDouble();
        skipCorners(packet);
        skipCorners(packet);

        boolean isRobot = contains(DETECTION.ROBOT_CLASS_IDS, classId)
            || contains(DETECTION.RED_ROBOT_CLASS_IDS, classId)
            || contains(DETECTION.BLUE_ROBOT_CLASS_IDS, classId);
        boolean isGamePiece = contains(DETECTION.GAME_PIECE_CLASS_IDS, classId);

        if (isRobot) {
          Sighting sighting = makeSighting(yaw, pitch, classId, confidence, true, DETECTION.ROBOT_HEIGHT_METERS);
          if (sighting != null) {
            newRobots.add(sighting);
          }
        } else if (isGamePiece) {
          Sighting sighting = makeSighting(yaw, pitch, classId, confidence, false, DETECTION.GAME_PIECE_HEIGHT_METERS);
          if (sighting != null) {
            newGamePieces.add(sighting);
          }
        }
      }
    } catch (RuntimeException e) {
      status = "Could not read PhotonVision data, check the PhotonVision version";
      return;
    }

    if (!newRobots.isEmpty()) {
      robots = newRobots;
      lastRobotTime = now;
    }
    if (!newGamePieces.isEmpty()) {
      gamePieces = newGamePieces;
      lastGamePieceTime = now;
    }
  }

  private void skipCorners(ByteBuffer packet) {
    int cornerCount = packet.get() & 0xff;
    for (int i = 0; i < cornerCount; i++) {
      packet.getDouble();
      packet.getDouble();
    }
  }

  private Sighting makeSighting(double yawDegrees, double pitchDegrees, int classId, double confidence,
      boolean isRobot, double objectHeight) {
    double angleDown = Math.toRadians(DETECTION.CAM_TILT_DOWN_DEGREES - pitchDegrees);
    double heightAboveCenter = DETECTION.CAM_HEIGHT_METERS - objectHeight / 2;

    if (Math.abs(angleDown) < Math.toRadians(1.0)) {
      return null;
    }

    double forward = heightAboveCenter / Math.tan(angleDown);
    if (forward <= 0) {
      return null;
    }
    double left = forward * Math.tan(Math.toRadians(-yawDegrees));

    if (isRobot) {
      double distance = Math.hypot(forward, left);
      double scale = (distance + DETECTION.ROBOT_LENGTH_METERS / 2) / distance;
      forward = forward * scale;
      left = left * scale;
    }

    Translation2d fromCamera = new Translation2d(forward, left)
        .rotateBy(Rotation2d.fromDegrees(DETECTION.CAM_FACING_DEGREES));
    double x = fromCamera.getX() + DETECTION.CAM_FORWARD_METERS;
    double y = fromCamera.getY() + DETECTION.CAM_LEFT_METERS;
    return new Sighting(classId, confidence, isRobot, x, y);
  }

  private static boolean contains(int[] ids, int id) {
    for (int i = 0; i < ids.length; i++) {
      if (ids[i] == id) {
        return true;
      }
    }
    return false;
  }

  public boolean isConnected() {
    return lastResultTime >= 0 && Timer.getTimestamp() - lastResultTime < 1.0;
  }

  public String getStatus() {
    return status;
  }

  public List<Sighting> getRobots() {
    return robots;
  }

  public List<Sighting> getGamePieces() {
    return gamePieces;
  }

  public boolean seesRobot() {
    return !robots.isEmpty();
  }

  public boolean seesGamePiece() {
    return !gamePieces.isEmpty();
  }

  public Sighting getClosestRobot() {
    return closest(robots);
  }

  public Sighting getClosestGamePiece() {
    return closest(gamePieces);
  }

  public boolean seesRobotInFront(double maxDistance, double halfWidth) {
    for (Sighting robot : robots) {
      if (robot.x > 0 && robot.x < maxDistance && Math.abs(robot.y) < halfWidth) {
        return true;
      }
    }
    return false;
  }

  private Sighting closest(List<Sighting> sightings) {
    Sighting best = null;
    for (Sighting sighting : sightings) {
      if (best == null || sighting.getDistance() < best.getDistance()) {
        best = sighting;
      }
    }
    return best;
  }
}
