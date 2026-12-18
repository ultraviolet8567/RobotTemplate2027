package frc.robot.mechanisms.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.ClosedLoopGeneralConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.util.Data.SwerveModulePreset;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.MathUtil;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class SwerveModuleIOTalonFX implements SwerveModuleIO {
  private final TalonFX driveMotor, turnMotor;
  private final TalonFXConfiguration driveConfig, turnConfig;
  private final CANcoder absoluteEncoder;
  private final SwerveModulePreset preset;

  public SwerveModuleIOTalonFX(SwerveModulePreset preset) {
    this.preset = preset;

    CANBus canBus = new CANBus(CANPort.CAN_S2);

    driveMotor = new TalonFX(preset.drivePort, canBus);
    turnMotor = new TalonFX(preset.turnPort, canBus);

    driveConfig = new TalonFXConfiguration();
    turnConfig = new TalonFXConfiguration();

    driveConfig.withCurrentLimits(
        new CurrentLimitsConfigs()
            .withStatorCurrentLimit(120)
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimit(40)
            .withSupplyCurrentLimitEnable(true));
    driveConfig.withVoltage(
        new VoltageConfigs()
            .withPeakForwardVoltage(RobotConstants.kNominalVoltage)
            .withPeakReverseVoltage(RobotConstants.kNominalVoltage));
    driveConfig.withMotorOutput(
        new MotorOutputConfigs()
            .withInverted(
                preset.driveInverted ? InvertedValue.CounterClockwise_Positive : InvertedValue.Clockwise_Positive)
            .withNeutralMode(NeutralModeValue.Brake));
    driveConfig.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(preset.driveRatio));
    driveConfig.withSlot0(
        new Slot0Configs()
            .withKP(SwerveModuleConstants.kTalonFXGains.drive().kP)
            .withKI(SwerveModuleConstants.kTalonFXGains.drive().kI)
            .withKD(SwerveModuleConstants.kTalonFXGains.drive().kD)
            .withKV(SwerveModuleConstants.kTalonFXGains.driveV()));
    driveConfig.withSlot1(
        new Slot1Configs()
            .withKP(SwerveModuleConstants.kTalonFXGains.lock().kP)
            .withKI(SwerveModuleConstants.kTalonFXGains.lock().kI)
            .withKD(SwerveModuleConstants.kTalonFXGains.lock().kD));

    turnConfig.withCurrentLimits(
        new CurrentLimitsConfigs()
            .withStatorCurrentLimit(120)
            .withStatorCurrentLimitEnable(true)
            .withSupplyCurrentLimit(40)
            .withSupplyCurrentLimitEnable(true));
    turnConfig.withVoltage(
        new VoltageConfigs()
            .withPeakForwardVoltage(RobotConstants.kNominalVoltage)
            .withPeakReverseVoltage(RobotConstants.kNominalVoltage));
    turnConfig.withMotorOutput(
        new MotorOutputConfigs()
            .withInverted(
                preset.turnInverted ? InvertedValue.CounterClockwise_Positive : InvertedValue.Clockwise_Positive)
            .withNeutralMode(NeutralModeValue.Brake));
    turnConfig.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(preset.turnRatio));
    turnConfig.withClosedLoopGeneral(new ClosedLoopGeneralConfigs().withContinuousWrap(true));
    turnConfig.withSlot0(
        new Slot0Configs()
            .withKP(SwerveModuleConstants.kTalonFXGains.turn().kP)
            .withKI(SwerveModuleConstants.kTalonFXGains.turn().kI)
            .withKD(SwerveModuleConstants.kTalonFXGains.turn().kD));

    absoluteEncoder = new CANcoder(preset.encoderPort, canBus);

    driveMotor.getConfigurator().apply(driveConfig);
    turnMotor.getConfigurator().apply(turnConfig);

    resetEncoder();
  }

  @Override
  public String getName() {
    return preset.name + "TalonFX";
  }

  @Override
  public void setRotation(Rotation2d rotation) {
    turnMotor.setControl(new PositionVoltage(rotation.getRotations()).withSlot(0));
  }

  @Override
  public void setVelocity(LinearVelocity velocity) {
    AngularVelocity angular =
        RotationsPerSecond.of(velocity.in(MetersPerSecond) / preset.distancePerRotation.in(Meters));
    driveMotor.setControl(new VelocityVoltage(angular).withSlot(0));
  }

  @Override
  public void setPosition(Distance position) {
    Angle angle = Rotations.of(position.in(Meters) / preset.distancePerRotation.in(Meters));
    driveMotor.setControl(new PositionVoltage(angle).withSlot(1));
  }

  @Override
  public void stopDrive() {
    driveMotor.stopMotor();
  }

  @Override
  public void stopTurn() {
    turnMotor.stopMotor();
  }

  @Override
  public void resetEncoder() {
    turnMotor.setPosition(getAbsoluteRotation().getMeasure());
  }

  @Override
  public Rotation2d getRotation() {
    return new Rotation2d(turnMotor.getPosition().getValueAsDouble());
  }

  @Override
  public Rotation2d getAbsoluteRotation() {
    double angle = absoluteEncoder.getAbsolutePosition().getValueAsDouble();
    angle = Units.rotationsToRadians(angle) + preset.encoderOffset;

    return new Rotation2d(MathUtil.inputModulus(angle, -Math.PI, Math.PI));
  }

  @Override
  public LinearVelocity getVelocity() {
    AngularVelocity velocity = driveMotor.getVelocity().getValue();
    return MetersPerSecond.of(velocity.in(RotationsPerSecond) * preset.distancePerRotation.in(Meters));
  }

  @Override
  public Distance getPosition() {
    Angle position = driveMotor.getPosition().getValue();
    return Meters.of(position.in(Rotations) * preset.distancePerRotation.in(Meters));
  }

  @Override
  public SwerveModulePreset getPreset() {
    return preset;
  }
}
