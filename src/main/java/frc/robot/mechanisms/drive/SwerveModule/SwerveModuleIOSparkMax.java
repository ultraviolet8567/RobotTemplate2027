package frc.robot.mechanisms.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerMinute;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.MotorConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.modules.motors.MotorIO;
import frc.robot.modules.motors.MotorSimIO;
import frc.robot.modules.motors.SparkMax.MotorIOSparkMax;
import frc.robot.modules.motors.SparkMax.MotorSimIOSparkMax;
import frc.robot.util.Data.SwerveModulePreset;
import org.littletonrobotics.junction.Logger;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Torque;

public class SwerveModuleIOSparkMax implements SwerveModuleIO {
  private final MotorIO driveMotor, turnMotor;
  private final SparkMaxConfig driveConfig, turnConfig;
  private final SwerveModulePreset preset;

  public SwerveModuleIOSparkMax(SwerveModulePreset preset) {
    this.preset = preset;

    driveConfig = new SparkMaxConfig();
    turnConfig = new SparkMaxConfig();

    driveConfig.voltageCompensation(RobotConstants.kNominalVoltage.in(Volts));
    driveConfig.smartCurrentLimit(40);
    driveConfig.inverted(preset.driveInverted);
    driveConfig.idleMode(IdleMode.kBrake);
    driveConfig.closedLoop.pid(
        SwerveModuleConstants.kSparkMaxGains.drive().kP, SwerveModuleConstants.kSparkMaxGains.drive().kI, SwerveModuleConstants.kSparkMaxGains.drive().kD, ClosedLoopSlot.kSlot0);
    driveConfig.closedLoop.feedForward.kV(SwerveModuleConstants.kSparkMaxGains.driveV(), ClosedLoopSlot.kSlot0);
    driveConfig.closedLoop.pid(SwerveModuleConstants.kSparkMaxGains.lock().kP, SwerveModuleConstants.kSparkMaxGains.lock().kI, SwerveModuleConstants.kSparkMaxGains.lock().kD, ClosedLoopSlot.kSlot1);

    turnConfig.voltageCompensation(RobotConstants.kNominalVoltage.in(Volts));
    turnConfig.smartCurrentLimit(40);
    turnConfig.inverted(preset.turnInverted);
    turnConfig.idleMode(IdleMode.kBrake);
    turnConfig.closedLoop.positionWrappingEnabled(true);
    turnConfig.closedLoop.positionWrappingInputRange(0, preset.turnRatio);
    turnConfig.closedLoop.pid(SwerveModuleConstants.kSparkMaxGains.turn().kP, SwerveModuleConstants.kSparkMaxGains.turn().kI, SwerveModuleConstants.kSparkMaxGains.turn().kD);

    if (RobotBase.isReal()) {
      driveMotor = new MotorIOSparkMax(CANPort.CAN_S2, preset.drivePort, driveConfig);
      turnMotor = new MotorIOSparkMax(CANPort.CAN_S2, preset.turnPort, turnConfig);

      turnMotor.setEncoderPosition(0);
    } else {
      var gains = SwerveModuleConstants.kSparkMaxGains;

      MotorSimIOSparkMax.convertPIDTimeUnits(driveConfig, gains.drive(), ClosedLoopSlot.kSlot0);
      MotorSimIOSparkMax.convertPIDTimeUnits(driveConfig, gains.lock(), ClosedLoopSlot.kSlot1);
      MotorSimIOSparkMax.convertPIDTimeUnits(turnConfig, gains.turn(), ClosedLoopSlot.kSlot0);

      turnConfig.closedLoop.iZone(
          SwerveModuleConstants.kAllowedTurnError.in(Rotations) * preset.turnRatio,
          ClosedLoopSlot.kSlot0);

      driveMotor = new MotorSimIOSparkMax(CANPort.CAN_S2, preset.drivePort, driveConfig, SwerveModuleConstants.kDriveMotor, preset.driveRatio, SwerveModuleConstants.kDriveMOI);
      turnMotor = new MotorSimIOSparkMax(CANPort.CAN_S2, preset.turnPort, turnConfig, SwerveModuleConstants.kTurnMotor, preset.turnRatio, SwerveModuleConstants.kTurnMOI);

      resetEncoder();
    }
  }

  @Override
  public String getName() {
    return preset.name + "SparkMax";
  }

  @Override
  public void update(double dt) {
    driveMotor.update(dt);
    turnMotor.update(dt);
  }

  @Override
  public MotorIO getDriveMotor() {
    return driveMotor;
  }

  @Override
  public MotorIO getTurnMotor() {
    return turnMotor;
  }

  @Override
  public void setRotation(Rotation2d rotation) {
    turnMotor.setPosition(rotation.getRotations() * preset.turnRatio, ClosedLoopSlot.kSlot0);
  }

  @Override
  public void setVelocity(LinearVelocity velocity) {
    AngularVelocity angular = RotationsPerSecond.of(velocity.in(MetersPerSecond) / preset.distancePerRotation.in(Meters));
    driveMotor.setVelocity(angular.in(RotationsPerMinute) * preset.driveRatio, ClosedLoopSlot.kSlot0);

    Logger.recordOutput("Swerve/Modules/" + getName() + "/DriveOutput", driveMotor.get());
  }

  @Override
  public void setPosition(Distance position) {
    Angle angle = Rotations.of(position.in(Meters) / preset.distancePerRotation.in(Meters));
    driveMotor.setPosition(angle.in(Rotations) * preset.driveRatio, ClosedLoopSlot.kSlot1);
  }

  @Override
  public void stopDrive() {
    driveMotor.stop();
  }

  @Override
  public void stopTurn() {
    turnMotor.stop();
  }

  @Override
  public void resetEncoder() {
    turnMotor.setEncoderPosition(getAbsoluteRotation().getRotations() * preset.turnRatio);
  }

  @Override
  public void setTurnLoad(Torque torque) {
    turnMotor.setLoad(torque);
  }

  @Override
  public void setDriveLoad(Torque torque) {
    driveMotor.setLoad(torque);
  }

  @Override
  public void setDriveBraked(boolean isBraked) {
    driveMotor.setBraked(isBraked);
  }

  @Override
  public void setTurnBraked(boolean isBraked) {
    turnMotor.setBraked(isBraked);
  }

  @Override
  public Rotation2d getRotation() {
    return new Rotation2d(Rotations.of(turnMotor.getPosition() / preset.turnRatio));
  }

  @Override
  public Rotation2d getAbsoluteRotation() {
    if (turnMotor instanceof MotorSimIO sim) return new Rotation2d(sim.getAngularPosition());

    return getRotation();
    // double angle = turnMotor.getAnalog().getVoltage().get() / 3.3;
    // Logger.recordOutput("Swerve/Modules/" + getName() + "/EncoderVoltage",
    // turnMotor.getAnalog().getVoltage().get());
    // angle = Units.rotationsToRadians(angle);
    // angle += preset.encoderOffset;

    // return new Rotation2d(MathUtil.inputModulus(angle, -Math.PI, Math.PI));
  }

  @Override
  public LinearVelocity getVelocity() {
    AngularVelocity velocity = RotationsPerMinute.of(driveMotor.getVelocity());
    return MetersPerSecond.of(velocity.in(RotationsPerSecond) * preset.distancePerRotation.in(Meters) / preset.driveRatio);
  }

  @Override
  public Distance getPosition() {
    Angle position = Rotations.of(driveMotor.getPosition());
    return Meters.of(position.in(Rotations) * preset.distancePerRotation.in(Meters) / preset.driveRatio);
  }
}
