package frc.robot.modules.gyros;

import frc.robot.util.geometry.Acceleration2d;
import org.wpilib.math.geometry.Rotation2d;

public interface GyroIO {
  public default void setHeading(Rotation2d heading) {}

  public default void resetHeading() {}

  public default Rotation2d getHeading() {
    return null;
  }

  public default Acceleration2d getAcceleration() {
    return null;
  }
}
