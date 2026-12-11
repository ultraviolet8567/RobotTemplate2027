package frc.robot.subsystems.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerMinute;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.util.Data.SwerveModulePreset;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class SwerveModuleIOSparkMax implements SwerveModuleIO {
    private final SparkMax driveMotor, turnMotor;
    private final SparkMaxConfig driveConfig, turnConfig;
    private final RelativeEncoder driveEncoder, turnEncoder;
    private final SparkClosedLoopController driveControl, turnControl;
    private final SwerveModulePreset preset;

    public SwerveModuleIOSparkMax(SwerveModulePreset preset) {
        this.preset = preset;

        driveMotor = new SparkMax(CANConstants.kCANPort, preset.drivePort, MotorType.kBrushless);
        turnMotor = new SparkMax(CANConstants.kCANPort, preset.turnPort, MotorType.kBrushless);

        driveConfig = new SparkMaxConfig();
        turnConfig = new SparkMaxConfig();

        driveConfig.voltageCompensation(12.0);
        driveConfig.smartCurrentLimit(40);
        driveConfig.inverted(preset.driveInverted);
        driveConfig.idleMode(IdleMode.kBrake);
        driveConfig.closedLoop.pid(
                SwerveModuleConstants.kSparkMaxGains.drive().kP,
                SwerveModuleConstants.kSparkMaxGains.drive().kI,
                SwerveModuleConstants.kSparkMaxGains.drive().kD,
                ClosedLoopSlot.kSlot0);
        driveConfig.closedLoop.feedForward.kV(SwerveModuleConstants.kSparkMaxGains.driveV(), ClosedLoopSlot.kSlot0);
        driveConfig.closedLoop.pid(
                SwerveModuleConstants.kSparkMaxGains.lock().kP,
                SwerveModuleConstants.kSparkMaxGains.lock().kI,
                SwerveModuleConstants.kSparkMaxGains.lock().kD,
                ClosedLoopSlot.kSlot1);
        // driveConfig.closedLoopRampRate(0.1);

        driveEncoder = driveMotor.getEncoder();
        // driveConfig.encoder.positionConversionFactor(preset.driveRot2Meters());
        // driveConfig.encoder.velocityConversionFactor(preset.driveRPM2MetersPerSec());

        turnConfig.voltageCompensation(12.0);
        turnConfig.smartCurrentLimit(40);
        turnConfig.inverted(preset.turnInverted);
        turnConfig.idleMode(IdleMode.kBrake);
        turnConfig.closedLoop.positionWrappingEnabled(true);
        turnConfig.closedLoop.positionWrappingInputRange(0, preset.turnRatio);
        turnConfig.closedLoop.pid(
                SwerveModuleConstants.kSparkMaxGains.turn().kP,
                SwerveModuleConstants.kSparkMaxGains.turn().kI,
                SwerveModuleConstants.kSparkMaxGains.turn().kD);
        turnConfig.closedLoopRampRate(0.05);

        turnEncoder = turnMotor.getEncoder();
        // turnConfig.encoder.positionConversionFactor(preset.turnRot2Rads());
        // turnConfig.encoder.velocityConversionFactor(preset.turnRPM2RadsPerSec());

        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        driveControl = driveMotor.getClosedLoopController();
        turnControl = turnMotor.getClosedLoopController();

        resetEncoder();
        turnEncoder.setPosition(0);
    }

    @Override
    public String getName() {
        return preset.name + "SparkMax";
    }

    @Override
    public void setRotation(Rotation2d rotation) {
        turnControl.setSetpoint(rotation.getRotations() * preset.turnRatio, ControlType.kPosition);
    }

    @Override
    public void setVelocity(LinearVelocity velocity) {
        AngularVelocity angular = RotationsPerSecond.of(velocity.in(MetersPerSecond) / preset.distancePerRotation.in(Meters));
        driveControl.setSetpoint(angular.in(RotationsPerMinute) * preset.driveRatio, ControlType.kVelocity, ClosedLoopSlot.kSlot0);

        Logger.recordOutput("Swerve/Modules/" + getName() + "/DriveOutput", driveMotor.getAppliedOutput().get());
    }

    @Override
    public void setPosition(Distance position) {
        Angle angle = Rotations.of(position.in(Meters) / preset.distancePerRotation.in(Meters));
        driveControl.setSetpoint(angle.in(Rotations) * preset.driveRatio, ControlType.kPosition, ClosedLoopSlot.kSlot1);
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
        // turnEncoder.setPosition(getAbsoluteRotation().getRotations() * preset.turnRatio);
    }

    @Override
    public void setDriveBraked(boolean isBraked) {
        driveConfig.idleMode(IdleMode.kCoast);
        driveMotor.configure(driveConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public void setTurnBraked(boolean isBraked) {
        turnConfig.idleMode(IdleMode.kBrake);
        turnMotor.configure(turnConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    @Override
    public Rotation2d getRotation() {
        return new Rotation2d(Rotations.of(turnEncoder.getPosition().get() / preset.turnRatio));
    }

    @Override
    public Rotation2d getAbsoluteRotation() {
        return getRotation().div(preset.turnRatio);
        // double angle = turnMotor.getAnalog().getVoltage().get() / 3.3;
        // Logger.recordOutput("Swerve/Modules/" + getName() + "/EncoderVoltage", turnMotor.getAnalog().getVoltage().get());
        // angle = Units.rotationsToRadians(angle);
        // angle += preset.encoderOffset;

        // return new Rotation2d(MathUtil.inputModulus(angle, -Math.PI, Math.PI));
    }

    @Override
    public LinearVelocity getVelocity() {
        AngularVelocity velocity = RotationsPerMinute.of(driveEncoder.getVelocity().get());
        return MetersPerSecond.of(velocity.in(RotationsPerSecond) * preset.distancePerRotation.in(Meters) / preset.driveRatio);
    }

    @Override
    public Distance getPosition() {
        Angle position = Rotations.of(driveEncoder.getPosition().get());
        return Meters.of(position.in(Rotations) * preset.distancePerRotation.in(Meters) / preset.driveRatio);
    }
}
