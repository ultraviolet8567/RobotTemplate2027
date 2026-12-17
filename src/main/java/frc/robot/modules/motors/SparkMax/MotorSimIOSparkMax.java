package frc.robot.modules.motors.SparkMax;

import static org.wpilib.units.Units.Volts;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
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

    updateClosedLoop(config, ClosedLoopSlot.kSlot0);
    updateClosedLoop(config, ClosedLoopSlot.kSlot1);
    realMotor.motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  private void updateClosedLoop(SparkMaxConfig config, ClosedLoopSlot slot) {
    config.closedLoop.pid(
        Units.millisecondsToSeconds(realMotor.motor.configAccessor.closedLoop.getP(slot)),
        Units.millisecondsToSeconds(realMotor.motor.configAccessor.closedLoop.getI(slot)),
        Units.millisecondsToSeconds(realMotor.motor.configAccessor.closedLoop.getD(slot)));
    config.closedLoop.feedForward.kV(
        Units.millisecondsToSeconds(realMotor.motor.configAccessor.closedLoop.feedForward.getkV(slot)));
  }

  @Override
  public void update(double dt) {
    double battery = RobotConstants.kNominalVoltage.in(Volts);
    double dutyVoltage = realMotor.get() * battery;

    plant.setInputVoltage(dutyVoltage - load);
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
}
