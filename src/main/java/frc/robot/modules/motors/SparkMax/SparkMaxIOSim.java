package frc.robot.modules.motors.SparkMax;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.util.Signal;
import frc.robot.Constants.MotorPreset;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;

public class SparkMaxIOSim implements SparkMaxIO {
  private final SparkMaxIOReal realMotor;
  private final SparkMaxSim simMotor;
  private final DCMotorSim plant;
  private final MotorPreset preset;

  public SparkMaxIOSim(CANPort port, int id, SparkMaxConfig config, MotorPreset preset, double gearing) {
    this.preset = preset;

    realMotor = new SparkMaxIOReal(port, id, config);
    simMotor = new SparkMaxSim(realMotor.motor, this.preset.motor);
    plant = this.preset.getMotorSim(gearing);
  }

  @Override
  public void update(double dt) {
    double battery = RobotController.getBatteryVoltage();

    plant.setInputVoltage(battery * realMotor.get().get());
    plant.update(dt);

    simMotor.iterate(realMotor.getVelocity().get(), battery, dt);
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
