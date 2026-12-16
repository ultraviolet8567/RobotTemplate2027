package frc.robot.subsystems.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerMinute;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.modules.motors.SparkMax.SparkMaxIO;
import frc.robot.modules.motors.SparkMax.SparkMaxIOReal;
import frc.robot.modules.motors.SparkMax.SparkMaxIOSim;
import frc.robot.util.Data.SwerveModulePreset;
import org.littletonrobotics.junction.Logger;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class SwerveModuleIOSparkMax implements SwerveModuleIO {
  private final SparkMaxIO driveMotor, turnMotor;
  private final SparkMaxConfig driveConfig, turnConfig;
  private final SwerveModulePreset preset;

  public SwerveModuleIOSparkMax(SwerveModulePreset preset) {
    this.preset = preset;

    driveConfig = new SparkMaxConfig();
    turnConfig = new SparkMaxConfig();

    driveConfig.voltageCompensation(12.0);
    driveConfig.smartCurrentLimit(40);
    driveConfig.inverted(preset.driveInverted);
    driveConfig.idleMode(IdleMode.kBrake);
    driveConfig.closedLoop.pid(
        SwerveModuleConstants.kSparkMaxGains.drive().kP, SwerveModuleConstants.kSparkMaxGains.drive().kI, SwerveModuleConstants.kSparkMaxGains.drive().kD, ClosedLoopSlot.kSlot0);
    driveConfig.closedLoop.feedForward.kV(SwerveModuleConstants.kSparkMaxGains.driveV(), ClosedLoopSlot.kSlot0);
    driveConfig.closedLoop.pid(SwerveModuleConstants.kSparkMaxGains.lock().kP, SwerveModuleConstants.kSparkMaxGains.lock().kI, SwerveModuleConstants.kSparkMaxGains.lock().kD, ClosedLoopSlot.kSlot1);

    turnConfig.voltageCompensation(12.0);
    turnConfig.smartCurrentLimit(40);
    turnConfig.inverted(preset.turnInverted);
    turnConfig.idleMode(IdleMode.kBrake);
    turnConfig.closedLoop.positionWrappingEnabled(true);
    turnConfig.closedLoop.positionWrappingInputRange(0, preset.turnRatio);
    turnConfig.closedLoop.pid(SwerveModuleConstants.kSparkMaxGains.turn().kP, SwerveModuleConstants.kSparkMaxGains.turn().kI, SwerveModuleConstants.kSparkMaxGains.turn().kD);

    if (RobotBase.isReal()) {
      driveMotor = new SparkMaxIOReal(CANConstants.kCANPort, preset.drivePort, driveConfig);
      turnMotor = new SparkMaxIOReal(CANConstants.kCANPort, preset.turnPort, turnConfig);
    } else {
      // Avoid substep-to-substep output reversals in the simulated SPARK loops.
      driveConfig.closedLoop.d(SimulationConstants.kDriveD, ClosedLoopSlot.kSlot0);
      driveConfig.closedLoop.p(SimulationConstants.kLockP, ClosedLoopSlot.kSlot1);
      driveConfig.closedLoop.d(SimulationConstants.kLockD, ClosedLoopSlot.kSlot1);
      turnConfig.closedLoop.d(SimulationConstants.kTurnD, ClosedLoopSlot.kSlot0);
      driveMotor = new SparkMaxIOSim(CANConstants.kCANPort, preset.drivePort, driveConfig, SwerveModuleConstants.kDriveMotor, preset.driveRatio);
      turnMotor = new SparkMaxIOSim(CANConstants.kCANPort, preset.turnPort, turnConfig, SwerveModuleConstants.kTurnMotor, preset.turnRatio);
    }

    resetEncoder();
    turnMotor.setEncoderPosition(0);
  }

  public record SimMotors(SparkMaxIOSim drive, SparkMaxIOSim turn, double radius) {}

  public SimMotors getSimMotors() {
    if (driveMotor instanceof SparkMaxIOSim drive && turnMotor instanceof SparkMaxIOSim turn) {
      return new SimMotors(drive, turn, preset.wheelDiameter.in(Meters) / 2);
    }
    throw new IllegalStateException("Simulated motors are unavailable on hardware");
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
  public void setRotation(Rotation2d rotation) {
    turnMotor.setPosition(rotation.getRotations() * preset.turnRatio, ClosedLoopSlot.kSlot0);
  }

  @Override
  public void setVelocity(LinearVelocity velocity) {
    AngularVelocity angular = RotationsPerSecond.of(velocity.in(MetersPerSecond) / preset.distancePerRotation.in(Meters));
    driveMotor.setVelocity(angular.in(RotationsPerMinute) * preset.driveRatio, ClosedLoopSlot.kSlot0);

    Logger.recordOutput("Swerve/Modules/" + getName() + "/DriveOutput", driveMotor.get().get());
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
    // turnEncoder.setPosition(getAbsoluteRotation().getRotations() * preset.turnRatio);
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
    return new Rotation2d(Rotations.of(turnMotor.getPosition().get() / preset.turnRatio));
  }

  @Override
  public Rotation2d getAbsoluteRotation() {
    // Relative-only test chassis. getRotation already accounts for gearing.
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
    AngularVelocity velocity = RotationsPerMinute.of(driveMotor.getVelocity().get());
    return MetersPerSecond.of(velocity.in(RotationsPerSecond) * preset.distancePerRotation.in(Meters) / preset.driveRatio);
  }

  @Override
  public Distance getPosition() {
    Angle position = Rotations.of(driveMotor.getPosition().get());
    return Meters.of(position.in(Rotations) * preset.distancePerRotation.in(Meters) / preset.driveRatio);
  }
}
