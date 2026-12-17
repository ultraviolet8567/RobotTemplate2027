package frc.robot.modules.motors;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Torque;

public interface MotorSimIO extends MotorIO {
  @Override
  public default void setLoad(Torque torque) {}

  public Angle getAngularPosition();

  public AngularVelocity getAngularVelocity();
}
