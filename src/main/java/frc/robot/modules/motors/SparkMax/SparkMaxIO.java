package frc.robot.modules.motors.SparkMax;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.util.Signal;

public interface SparkMaxIO {
  public default void update(double dt) {}

  public default void set(double value) {}

  public default void stop() {}

  public default void setPosition(double position, ClosedLoopSlot slot) {}

  public default void setVelocity(double velocity, ClosedLoopSlot slot) {}

  public default void setBraked(boolean isBraked) {}

  public default void setEncoderPosition(double position) {}

  public default Signal<Double> get() {
    return null;
  }

  public default Signal<Double> getPosition() {
    return null;
  }

  public default Signal<Double> getVelocity() {
    return null;
  }
}
