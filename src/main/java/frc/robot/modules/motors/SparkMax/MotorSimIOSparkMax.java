package frc.robot.modules.motors.SparkMax;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radian;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;
import static org.wpilib.units.Units.Volts;

import org.wpilib.driverstation.RobotState;

import com.pathplanner.lib.config.PIDConstants;
import com.revrobotics.sim.SparkMaxSim;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import frc.robot.Constants.RobotConstants;
import frc.robot.modules.motors.MotorSimIO;
import frc.robot.util.MotorHelper;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;
import org.wpilib.units.measure.Voltage;

public class MotorSimIOSparkMax implements MotorSimIO {
  private final MotorIOSparkMax realMotor;
  private final SparkMaxSim simMotor;
  private final DCMotorSim plant;

  private final DCMotor motor;
  private final Current currentLimit;
  private boolean breaked;
  private ControlType lastControlType = ControlType.kDutyCycle;
  private ClosedLoopSlot lastSlot;
  private Voltage loadVoltage = Volts.of(0); 

  public MotorSimIOSparkMax(CANPort port, int id, SparkMaxConfig config, DCMotor motor, double gearing, MomentOfInertia momentInertia) {
    this.motor = motor;
    realMotor = new MotorIOSparkMax(port, id, config);
    simMotor = new SparkMaxSim(realMotor.motor, motor);
    plant = MotorHelper.getMotorSim(motor, gearing, momentInertia);
    currentLimit = Amps.of(realMotor.motor.configAccessor.getSmartCurrentLimit());
    breaked = realMotor.motor.configAccessor.getIdleMode() == IdleMode.kBrake;
  }

  public static void convertPIDTimeUnits(SparkMaxConfig config, PIDConstants gains, ClosedLoopSlot slot) {
    double millisecondsPerSecond = Seconds.one().in(Milliseconds);
    config.closedLoop.i(gains.kI * millisecondsPerSecond, slot);
    config.closedLoop.d(gains.kD / millisecondsPerSecond, slot);
  }

  @Override
  public void update(double dt) {
    double battery = RobotConstants.kNominalVoltage.in(Volts);
    double duty = RobotState.isEnabled() ? Math.clamp(simMotor.getAppliedOutput(), -1, 1) : 0;
    double rotorSpeed = plant.getAngularVelocity() * plant.getGearing();

    double current = motor.getCurrent(rotorSpeed, duty * battery);
    if (duty == 0 && !breaked) current = 0;
    double limit = currentLimit.in(Amps);
    if (limit > 0) current = Math.clamp(current, -limit, limit);

    double voltage = motor.getVoltage(motor.getTorque(current), rotorSpeed);
    plant.setInput(voltage - loadVoltage.in(Volts));
    plant.update(dt);

    double rpm = Units.radiansPerSecondToRotationsPerMinute(plant.getAngularVelocity() * plant.getGearing());
    simMotor.iterate(rpm, battery, dt);
  }

  @Override
  public Angle getAngularPosition() {
      return Radians.of(plant.getAngularPosition());
  }

  @Override
  public AngularVelocity getAngularVelocity() {
      return RadiansPerSecond.of(plant.getAngularVelocity());
  }

  @Override
  public void set(double value) {
    realMotor.set(value);
    lastControlType = ControlType.kDutyCycle;
  }

  @Override
  public void stop() {
    realMotor.stop();
    lastControlType = ControlType.kDutyCycle;
  }

  private void resetIntegralOnChange(ControlType type) {
    ClosedLoopSlot slot = simMotor.getClosedLoopSlot();
    if (lastControlType != type || lastSlot != slot) realMotor.control.setIAccum(0);
    lastControlType = type;
    lastSlot = slot;
  }

  @Override
  public void setPosition(double position, ClosedLoopSlot slot) {
    realMotor.setPosition(position, slot);
    resetIntegralOnChange(ControlType.kPosition);
  }

  @Override
  public void setVelocity(double velocity, ClosedLoopSlot slot) {
    realMotor.setVelocity(velocity, slot);
    resetIntegralOnChange(ControlType.kVelocity);
  }

  @Override
  public void setBraked(boolean isBraked) {
    realMotor.setBraked(isBraked);
    breaked = isBraked;
  }

  @Override
  public void setEncoderPosition(double position) {
		simMotor.setPosition(position);
    simMotor.getRelativeEncoderSim().setPosition(position);
  }

  @Override
  public void setLoad(Torque torque) {
    loadVoltage = MotorHelper.getLoadVoltage(plant, MotorHelper.getLoadCurrent(plant, torque));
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
}
