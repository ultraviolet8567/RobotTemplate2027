package frc.robot.modules.motors;

import org.wpilib.units.measure.Torque;

public interface MotorSimIO extends MotorIO {
  public default void update() {}

  public default void setLoad(Torque torque) {}

  public default double getTorque() {
    return 0.0;
  }

  public default double getForwardVelocity() {
    return 0.0;
  }
}
