package frc.robot.subsystems.drive.SwerveModule;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DCMotorSim;
import frc.robot.Constants.MotorPreset;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.Constants.SwerveModulePreset;

public class SwerveModuleIOSim implements SwerveModuleIO {
    private final DCMotorSim driveMotor, turnMotor;

    public SwerveModuleIOSim(
            SwerveModulePreset preset, MotorPreset driveMotor, MotorPreset turnMotor) {

        this.driveMotor =
                new DCMotorSim(driveMotor.getLinearSystem(preset.driveRatio), driveMotor.motor);
        this.turnMotor =
                new DCMotorSim(
                        turnMotor.getLinearSystem(SwerveModuleConstants.kTurnGearRatio),
                        turnMotor.motor);
    }

    public void setVelocity(double velocity) {}

    public void setRotation(Rotation2d rotation) {}

    public void stop() {}

    public double getVelocity() {
        return 0;
    }

    public Rotation2d getRotation() {
        return null;
    }

    public SwerveModuleVelocity getState() {
        return new SwerveModuleVelocity(getVelocity(), getRotation());
    }

    public SwerveModulePosition getPosition() {
        return null;
    }
}
