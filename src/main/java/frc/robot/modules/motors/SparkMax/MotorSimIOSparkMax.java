package frc.robot.modules.motors.SparkMax;

import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.RobotConstants;
import frc.robot.modules.motors.MotorSimIO;
import frc.robot.util.MotorHelper;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;

public class MotorSimIOSparkMax implements MotorSimIO {
  private final MotorIOSparkMax realMotor;
  private final SparkMaxSim simMotor;
  private final DCMotorSim plant;

  private double load = 0;

  public MotorSimIOSparkMax(
      CANPort port, int id, SparkMaxConfig config, DCMotor motor, double gearing, MomentOfInertia momentInertia) {
    realMotor = new MotorIOSparkMax(port, id, config);
    simMotor = new SparkMaxSim(realMotor.motor, motor);
    plant = MotorHelper.getMotorSim(motor, gearing, momentInertia);
  }

  @Override
  public void update() {
    double dt = RobotConstants.kPhysicsPeriod.in(Seconds);
    double battery = RobotConstants.kNominalVoltage.in(Volts);
    double voltage = simMotor.getAppliedOutput() * battery;

    plant.setInputVoltage(voltage - load);
    plant.update(dt);

    simMotor.iterate(
        Units.radiansPerSecondToRotationsPerMinute(plant.getAngularVelocity() * plant.getGearing()), battery, dt);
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
  public void setEncoderPosition(double position) {
    plant.setAngle(Units.rotationsToRadians(position / plant.getGearing()));
    simMotor.setPosition(position);
    realMotor.setEncoderPosition(position);
  }

  @Override
  public void setLoad(Torque torque) {
    load = MotorHelper.getLoadVoltage(plant, MotorHelper.getLoadCurrent(plant, torque)).in(Volts);
  }

  @Override
  public double get() {
    return realMotor.get();
  }

  @Override
  public double getPosition() {
    return simMotor.getPosition();
  }

  @Override
  public double getVelocity() {
    return simMotor.getVelocity();
  }

  @Override
  public double getTorque() {
    DCMotor gearbox = plant.getGearbox().withReduction(plant.getGearing());

    double voltage = simMotor.getAppliedOutput() * RobotConstants.kNominalVoltage.in(Volts);
    double current = gearbox.getCurrent(plant.getAngularVelocity(), voltage);
    return gearbox.getTorque(current);
  }

  @Override
  public double getForwardVelocity() {
    // Gets the velocity stepped forward in time by one simstep (dt)
    double dt = RobotConstants.kPhysicsPeriod.in(Seconds);
    double velocity = plant.getAngularVelocity() + getTorque() * dt / plant.getJ();
    return Units.radiansPerSecondToRotationsPerMinute(velocity);
  }
}
