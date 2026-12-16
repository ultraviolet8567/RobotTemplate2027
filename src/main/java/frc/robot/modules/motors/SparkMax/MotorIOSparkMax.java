package frc.robot.modules.motors.SparkMax;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.modules.motors.MotorIO;
import org.wpilib.hardware.bus.CANPort;

public class MotorIOSparkMaxReal implements MotorIO {
  public final SparkMax motor;
  public final SparkMaxConfig config;
  public final SparkClosedLoopController control;
  public final RelativeEncoder encoder;

  public MotorIOSparkMaxReal(CANPort port, int id, SparkMaxConfig config) {
    motor = new SparkMax(port, id, MotorType.kBrushless);
    control = this.motor.getClosedLoopController();
    encoder = motor.getEncoder();

    this.config = config;
    motor.configure(this.config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void set(double value) {
    motor.setThrottle(value);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }

  @Override
  public void setPosition(double position, ClosedLoopSlot slot) {
    control.setSetpoint(position, ControlType.kPosition, slot);
  }

  @Override
  public void setVelocity(double velocity, ClosedLoopSlot slot) {
    control.setSetpoint(velocity, ControlType.kVelocity);
  }

  @Override
  public void setBraked(boolean isBraked) {
    if (isBraked) config.idleMode(IdleMode.kBrake);
    else config.idleMode(IdleMode.kCoast);
    motor.configure(config, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
  }

  @Override
  public void setEncoderPosition(double position) {
    encoder.setPosition(position);
  }

  @Override
  public double get() {
    return motor.getAppliedOutput().get();
  }

  @Override
  public double getPosition() {
    return encoder.getPosition().get();
  }

  @Override
  public double getVelocity() {
    return encoder.getVelocity().get();
  }
}
