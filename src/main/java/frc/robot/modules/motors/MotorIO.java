package frc.robot.modules.motors;

import com.revrobotics.spark.ClosedLoopSlot;
import org.wpilib.units.measure.Torque;

public interface MotorIO {
  public default void update(double dt) {}

  public default void set(double value) {}

  public default void stop() {}

  public default void setPosition(double position, ClosedLoopSlot slot) {}

  public default void setVelocity(double velocity, ClosedLoopSlot slot) {}

  public default void setBraked(boolean isBraked) {}

  public default void setEncoderPosition(double position) {}

  public default void setLoad(Torque torque) {}

  public default double get() {
    return 0.0;
  }

  public default double getPosition() {
    return 0.0;
  }

  public default double getVelocity() {
    return 0.0;
  }
}
