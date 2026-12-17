package frc.robot.modules.gyros;

import frc.robot.simulation.FieldBody;
import frc.robot.util.geometry.Acceleration2d;
import org.wpilib.math.geometry.Rotation2d;

public class GyroIOSim implements GyroIO {
  private final FieldBody body;

  private double angle;

  public GyroIOSim(FieldBody body) {
    this.body = body;
    resetHeading();
  }

  public void setHeading(Rotation2d heading) {
    angle = -getBodyHeading() + heading.getRadians();
  }

  public void resetHeading() {
    angle = -getBodyHeading();
  }

  public Rotation2d getHeading() {
    return new Rotation2d(getBodyHeading() + angle);
  }

  private double getBodyHeading() {
    return body.getTransform().getRotationAngle();
  }

  public Acceleration2d getAcceleration() {
    return new Acceleration2d();
  }
}
