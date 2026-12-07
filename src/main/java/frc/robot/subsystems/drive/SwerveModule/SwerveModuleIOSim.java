package frc.robot.subsystems.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import frc.robot.Constants.MotorPreset;
import frc.robot.util.Data.SwerveModulePreset;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class SwerveModuleIOSim implements SwerveModuleIO {
    private final DCMotorSim driveMotor, turnMotor;
    private final SwerveModulePreset preset;

    public SwerveModuleIOSim(SwerveModulePreset preset, MotorPreset driveMotor, MotorPreset turnMotor) {
        this.preset = preset;

        this.driveMotor = new DCMotorSim(driveMotor.getLinearSystem(preset.driveRatio), driveMotor.motor);
        this.turnMotor = new DCMotorSim(turnMotor.getLinearSystem(preset.turnRatio), turnMotor.motor);
    }

    public String getName() {
        return preset.name + "Simulated";
    }

    public void setRotation(Rotation2d rotation) {
        turnMotor.setAngle(rotation.getRadians());
    }

    public void setVelocity(LinearVelocity velocity) {
        AngularVelocity angular = RotationsPerSecond.of(velocity.in(MetersPerSecond) / preset.distancePerRotation.in(Meters));
        driveMotor.setAngularVelocity(angular.in(RadiansPerSecond));
    }

    public void setPosition(Distance position) {
        Angle angle = Rotations.of(position.in(Meters) / preset.distancePerRotation.in(Meters));
        driveMotor.setAngle(angle.in(Radians));
    }

    public void stopDrive() {
        driveMotor.setInputVoltage(0);
    }

    public void stopTurn() {
        turnMotor.setInputVoltage(0);
    }

    public void resetEncoder() {}

    public Rotation2d getRotation() {
        return new Rotation2d(Radians.of(turnMotor.getAngularPosition()));
    }

    public Rotation2d getAbsoluteRotation() {
        return getRotation();
    }

    public LinearVelocity getVelocity() {
        AngularVelocity velocity = RadiansPerSecond.of(driveMotor.getAngularVelocity());
        return MetersPerSecond.of(velocity.in(RotationsPerSecond) * preset.distancePerRotation.in(Meters));
    }

    public Distance getPosition() {
        Angle position = Radians.of(driveMotor.getAngularPosition());
        return Meters.of(position.in(Rotations) * preset.distancePerRotation.in(Meters));
    }
}
