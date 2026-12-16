package frc.robot.modules.motors.SparkMax;

import static org.wpilib.units.Units.Volts;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkMaxConfig;

import frc.robot.Constants.RobotConstants;
import frc.robot.util.MotorHelper;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.system.RobotController;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;

public class SparkMaxIOSim implements SparkMaxIO {
  private final SparkMaxIOReal realMotor;
  private final SparkMaxSim simMotor;
  private final DCMotor motor;
  private final DCMotorSim plant;

  private double load = 0;

  public SparkMaxIOSim(CANPort port, int id, SparkMaxConfig config, DCMotor motor, double gearing, MomentOfInertia momentInertia) {
    this.motor = motor;

    realMotor = new SparkMaxIOReal(port, id, config);
    simMotor = new SparkMaxSim(realMotor.motor, motor);
    plant = MotorHelper.getMotorSim(motor, gearing, momentInertia);
  }

  public void setLoad(Torque torque) {
    load = MotorHelper.getLoadVoltage(plant, MotorHelper.getLoadCurrent(plant, torque)).in(Volts);
  }

  @Override
  public void update(double dt) {
    double speed = Units.rotationsPerMinuteToRadiansPerSecond(getVelocity());
    double battery = RobotConstants.kNominalVoltage.in(Volts);
    double dutyVoltage = realMotor.get() * battery;

    plant.setInputVoltage(dutyVoltage - load);
    plant.update(dt);

    simMotor.iterate(speed, battery, dt);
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
  public double get() {
    return realMotor.get();
  }

  @Override
  public double getPosition() {
    return plant.getAngularPosition() / plant.getGearing();
  }

  @Override
  public double getVelocity() {
    return Units.radiansPerSecondToRotationsPerMinute(plant.getAngularVelocity() / plant.getGearing());
  }
}
