package frc.robot.subsystems.drive;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.subsystems.drive.SwerveModule.SwerveModule;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIO;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class Swerve extends SubsystemBase {
    private final SwerveModule moduleFL, moduleBL, moduleFR, moduleBR;

    public Swerve(SwerveModuleIO moduleFL, SwerveModuleIO moduleFR, SwerveModuleIO moduleBL, SwerveModuleIO moduleBR) {
        System.out.println("[Init] Creating Swerve");

        this.moduleFL = new SwerveModule(moduleFL);
        this.moduleBL = new SwerveModule(moduleBL);
        this.moduleFR = new SwerveModule(moduleFR);
        this.moduleBR = new SwerveModule(moduleBR);
    }

    @Override
    public void periodic() {
        Logger.recordOutput(getName() + "/CurrentState", getStates());
    }

    public void setStates(SwerveModuleVelocity[] moduleStates) {
        moduleStates = SwerveDriveKinematics.desaturateWheelVelocities(moduleStates, SwerveModuleConstants.kMaxSpeed);
        moduleFL.setState(moduleStates[0]);
        moduleFR.setState(moduleStates[1]);
        moduleBL.setState(moduleStates[2]);
        moduleBR.setState(moduleStates[3]);

        Logger.recordOutput(getName() + "/TargetState", moduleStates);
    }

    public void setStates(ChassisVelocities chassisVelocities) {
        SwerveModuleVelocity[] moduleStates = DriveConstants.kDriveKinematics.toSwerveModuleVelocities(chassisVelocities);
        setStates(moduleStates);
    }

    public void updatePositions() {
        moduleFL.updatePosition();
        moduleFR.updatePosition();
        moduleBL.updatePosition();
        moduleBR.updatePosition();
    }

    public void holdPosition() {
        moduleFL.holdPosition();
        moduleFR.holdPosition();
        moduleBL.holdPosition();
        moduleBR.holdPosition();
    }

    public void lockWheels() {
        setStates(DriveConstants.kLockStates);
        holdPosition();
    }

    public void resetEncoders() {
        moduleFL.resetEncoder();
        moduleFR.resetEncoder();
        moduleBL.resetEncoder();
        moduleBR.resetEncoder();
    }

    public void setBrake() {
        moduleFL.setBrake();
        moduleFR.setBrake();
        moduleBL.setBrake();
        moduleBR.setBrake();
    }

    public void setCoast() {
        moduleFL.setCoast();
        moduleFR.setCoast();
        moduleBL.setCoast();
        moduleBR.setCoast();
    }

    public void stop() {
        moduleFL.stop();
        moduleFR.stop();
        moduleBL.stop();
        moduleBR.stop();
    }

    public SwerveModulePosition[] getPositions() {
        return new SwerveModulePosition[] {
            moduleFL.getModulePosition(), moduleFR.getModulePosition(), moduleBL.getModulePosition(), moduleBR.getModulePosition()
        };
    }

    public SwerveModuleVelocity[] getStates() {
        return new SwerveModuleVelocity[] {
            moduleFL.getModuleVelocity(), moduleFR.getModuleVelocity(), moduleBL.getModuleVelocity(), moduleBR.getModuleVelocity()
        };
    }

    public ChassisVelocities getChassisVelocities() {
        return DriveConstants.kDriveKinematics.toChassisVelocities(getStates());
    }
}
