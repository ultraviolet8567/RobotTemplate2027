package frc.robot.mechanisms.drive.SwerveModule;

import frc.robot.modules.motors.MotorIO;
import frc.robot.util.Data.SwerveModulePreset;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Torque;

public interface SwerveModuleIO {
  public default String getName() {
    return null;
  }

  public default void update(double dt) {}

  public default void setRotation(Rotation2d rotation) {}

  public default void setVelocity(LinearVelocity velocity) {}

  public default void setPosition(Distance position) {}

  public default void stopDrive() {}

  public default void stopTurn() {}

  public default void resetEncoder() {}

  public default void setDriveLoad(Torque torque) {}

  public default void setTurnLoad(Torque torque) {}

  public default void setDriveBraked(boolean isBraked) {}

  public default void setTurnBraked(boolean isBraked) {}

  public default MotorIO getDriveMotor() {
    return null;
  }

  public default MotorIO getTurnMotor() {
    return null;
  }

  public default Rotation2d getRotation() {
    return null;
  }

  public default Rotation2d getAbsoluteRotation() {
    return null;
  }

  public default LinearVelocity getVelocity() {
    return null;
  }

  public default Distance getPosition() {
    return null;
  }

  public default SwerveModulePreset getPreset() {
    return null;
  }
}
