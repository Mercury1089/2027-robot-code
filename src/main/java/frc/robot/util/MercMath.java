package frc.robot.util;

public class MercMath {

  // squares the input but keeps its sign
  public static double squareInput(double input) {
    if (input > 0.0) {
      return input * input;
    }
    return -(input * input);
  }

  public static double cubeInput(double input) {
    return input * input * input;
  }
}
