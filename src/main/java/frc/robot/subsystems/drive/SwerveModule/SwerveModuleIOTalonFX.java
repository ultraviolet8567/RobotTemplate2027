package frc.robot.subsystems.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.configs.ClosedLoopGeneralConfigs;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.util.Data.SwerveModulePreset;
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
    private final double encoderOffset;
    private final SwerveModulePreset preset;

    public SwerveModuleIOTalonFX(SwerveModulePreset preset) {
        this.preset = preset;

        driveMotor = new TalonFX(preset.drivePort, CANConstants.kCANBus);
        turnMotor = new TalonFX(preset.turnPort, CANConstants.kCANBus);

        driveConfig = new TalonFXConfiguration();
        turnConfig = new TalonFXConfiguration();

        driveConfig.withCurrentLimits(
                new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(120)
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(40)
                        .withSupplyCurrentLimitEnable(true));
        driveConfig.withMotorOutput(
                new MotorOutputConfigs()
                        .withInverted(
                                preset.driveInverted
                                        ? InvertedValue.CounterClockwise_Positive
                                        : InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Brake));
        driveConfig.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(preset.driveRatio));
        driveConfig.withSlot0(
                new Slot0Configs()
                        .withKP(SwerveModuleConstants.kTalonFXGains.drive().P())
                        .withKI(SwerveModuleConstants.kTalonFXGains.drive().I())
                        .withKD(SwerveModuleConstants.kTalonFXGains.drive().D())
                        .withKV(SwerveModuleConstants.kTalonFXGains.driveV()));
        driveConfig.withSlot1(
                new Slot1Configs()
                        .withKP(SwerveModuleConstants.kTalonFXGains.lock().P())
                        .withKI(SwerveModuleConstants.kTalonFXGains.lock().I())
                        .withKD(SwerveModuleConstants.kTalonFXGains.lock().D()));

        turnConfig.withCurrentLimits(
                new CurrentLimitsConfigs()
                        .withStatorCurrentLimit(120)
                        .withStatorCurrentLimitEnable(true)
                        .withSupplyCurrentLimit(40)
                        .withSupplyCurrentLimitEnable(true));
        turnConfig.withMotorOutput(
                new MotorOutputConfigs()
                        .withInverted(
                                preset.turnInverted
                                        ? InvertedValue.CounterClockwise_Positive
                                        : InvertedValue.Clockwise_Positive)
                        .withNeutralMode(NeutralModeValue.Brake));
        turnConfig.withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(preset.turnRatio));
        turnConfig.withClosedLoopGeneral(new ClosedLoopGeneralConfigs().withContinuousWrap(true));
        turnConfig.withSlot0(
                new Slot0Configs()
                        .withKP(SwerveModuleConstants.kTalonFXGains.turn().P())
                        .withKI(SwerveModuleConstants.kTalonFXGains.turn().I())
                        .withKD(SwerveModuleConstants.kTalonFXGains.turn().D()));

        absoluteEncoder = new CANcoder(preset.encoderPort, CANConstants.kCANBus);
        encoderOffset = preset.encoderOffset;
        turnMotor.setPosition(getAbsoluteRotation().getRotations());

        driveMotor.getConfigurator().apply(driveConfig);
        turnMotor.getConfigurator().apply(turnConfig);
    }

    public void setRotation(Rotation2d rotation) {
        turnMotor.setControl(new PositionVoltage(rotation.getRotations()));
    }

    public void setVelocity(LinearVelocity velocity) {
        AngularVelocity angular =
                RotationsPerSecond.of(velocity.in(MetersPerSecond) / preset.distancePerRotation.in(Meters));
        driveMotor.setControl(new VelocityVoltage(angular));
    }

    public void setPosition(Distance position) {
        Angle angle = Rotations.of(position.in(Meters) / preset.distancePerRotation.in(Meters));
        driveMotor.setControl(new PositionVoltage(angle));
    }

    public void resetEncoder() {
        turnMotor.setPosition(getAbsoluteRotation().getRotations());
    }

    public Rotation2d getRotation() {
        return new Rotation2d(turnMotor.getPosition().getValueAsDouble());
    }

    public Rotation2d getAbsoluteRotation() {
        double angle = absoluteEncoder.getAbsolutePosition().getValueAsDouble();
        angle = Units.rotationsToRadians(angle);
        angle += encoderOffset;

        return new Rotation2d(MathUtil.inputModulus(angle, -Math.PI, Math.PI));
    }

    public LinearVelocity getVelocity() {
        AngularVelocity velocity = driveMotor.getVelocity().getValue();
        return MetersPerSecond.of(velocity.in(RotationsPerSecond) * preset.distancePerRotation.in(Meters));
    }

    public Distance getPosition() {
        Angle position = driveMotor.getPosition().getValue();
        return Meters.of(position.in(Rotations) * preset.distancePerRotation.in(Meters));
    }
}
