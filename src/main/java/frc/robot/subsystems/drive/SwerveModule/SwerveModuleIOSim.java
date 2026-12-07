package frc.robot.subsystems.drive.SwerveModule;

import frc.robot.Constants.MotorPreset;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.util.Data.SwerveModulePreset;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.LinearVelocity;

public class SwerveModuleIOSim implements SwerveModuleIO {
    private final DCMotorSim driveMotor, turnMotor;

    public SwerveModuleIOSim(SwerveModulePreset preset, MotorPreset driveMotor, MotorPreset turnMotor) {

        this.driveMotor = new DCMotorSim(driveMotor.getLinearSystem(preset.driveRatio), driveMotor.motor);
        this.turnMotor =
                new DCMotorSim(turnMotor.getLinearSystem(SwerveModuleConstants.kTurnGearRatio), turnMotor.motor);
    }

    public void setVelocity(double velocity) {}

    public void setRotation(Rotation2d rotation) {}

    public void stop() {}

    public LinearVelocity getVelocity() {
        return null;
    }

    public Rotation2d getRotation() {
        return null;
    }
}
