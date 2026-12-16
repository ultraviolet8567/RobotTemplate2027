package frc.robot.modules.motors.SparkMax;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.util.Signal;
import frc.robot.Constants.MotorPreset;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

public class SparkMaxIOSim implements SparkMaxIO {
  private final SparkMaxIOReal realMotor;
  private final SparkMaxSim simMotor;
  private final DCMotorSim plant;
  private final MotorPreset preset;
  private final double gearing, currentLimit;
  private double loadTorque, supplyCurrent;
  private boolean braked;

  public SparkMaxIOSim(CANPort port, int id, SparkMaxConfig config, MotorPreset preset, double gearing) {
    this.preset = preset;
    this.gearing = gearing;

    realMotor = new SparkMaxIOReal(port, id, config);
    simMotor = new SparkMaxSim(realMotor.motor, this.preset.motor);
    plant = this.preset.getMotorSim(gearing);
    currentLimit = realMotor.motor.configAccessor.getSmartCurrentLimit();
    braked = realMotor.motor.configAccessor.getIdleMode() == IdleMode.kBrake;
  }

  @Override
  public void update(double dt) {
    double battery = RobotController.getBatteryVoltage();

    double duty = RobotState.isEnabled() && battery > 0 ? simMotor.getAppliedOutput() : 0;
    double rotorSpeed = plant.getAngularVelocity() * gearing;
    double volts = duty * battery;
    double current = preset.motor.getCurrent(rotorSpeed, volts);
    if (duty == 0 && !braked) current = 0;

    // REV uses the preceding current sample. Bound the present step during reversals too.
    if (currentLimit > 0) current = Math.clamp(current, -currentLimit, currentLimit);
    volts = preset.motor.getVoltage(preset.motor.getTorque(current), rotorSpeed);
    // The battery supplies electrical power. Passive braking draws no supply current.
    supplyCurrent = duty == 0 ? 0 : Math.max(0, volts * current / battery);

    // Model external torque as an equivalent input to the linear plant.
    // The battery limits the electrical command, not the mechanical load.
    double loadVolts = loadTorque * preset.motor.R / (gearing * preset.motor.Kt);
    plant.setInput(volts - loadVolts);
    plant.update(dt);

    // The plant reports output rad/s. REV needs the new motor shaft RPM.
    double rotorRPM = plant.getAngularVelocity() * gearing * 60 / (2 * Math.PI);
    if (battery > 0) simMotor.iterate(rotorRPM, battery, dt);
  }

  public void setLoadTorque(double torque) {
    loadTorque = torque;
  }

  public double getAngularVelocity() {
    return plant.getAngularVelocity();
  }

  public double getAngularPosition() {
    return plant.getAngularPosition();
  }

  public double getSupplyCurrent() {
    return supplyCurrent;
  }

  @Override
  public void setEncoderPosition(double position) {
    // Reset the measurement without moving the mechanism.
    simMotor.setPosition(position);
    simMotor.getRelativeEncoderSim().setPosition(position);
  }

  @Override
  public void set(double value) {
    realMotor.set(value);
  }

  @Override
  public void stop() {
    realMotor.stop();
  }

  @Override
  public void setPosition(double position, ClosedLoopSlot slot) {
    realMotor.setPosition(position, slot);
  }

  @Override
  public void setVelocity(double velocity, ClosedLoopSlot slot) {
    realMotor.setVelocity(velocity, slot);
  }

  @Override
  public void setBraked(boolean isBraked) {
    realMotor.setBraked(isBraked);
    braked = isBraked;
  }

  @Override
  public Signal<Double> get() {
    return realMotor.get();
  }

  @Override
  public Signal<Double> getPosition() {
    return realMotor.getPosition();
  }

  @Override
  public Signal<Double> getVelocity() {
    return realMotor.getVelocity();
  }
}
