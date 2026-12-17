package frc.robot.modules.motors;

import org.wpilib.units.measure.Torque;

public interface MotorSimIO extends MotorIO {
  public default void update() {}

  public default void setLoad(Torque torque) {}
}
