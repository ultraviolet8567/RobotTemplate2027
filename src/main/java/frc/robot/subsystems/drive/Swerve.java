package frc.robot.subsystems.drive;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.subsystems.drive.SwerveModule.SwerveModule;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIO;
import java.util.function.Consumer;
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

    private void applyToAll(Consumer<SwerveModule> call) {
        call.accept(moduleFL);
        call.accept(moduleFR);
        call.accept(moduleBL);
        call.accept(moduleBR);
    }

    public void updatePositions() {
        applyToAll(SwerveModule::updatePosition);
    }

    public void holdPosition() {
        applyToAll(SwerveModule::holdPosition);
    }

    public void lockWheels() {
        setStates(DriveConstants.kLockStates);
        holdPosition();
    }

    public void resetEncoders() {
        applyToAll(SwerveModule::resetEncoder);
    }

    public void setBrake() {
        applyToAll(SwerveModule::setBrake);
    }

    public void setCoast() {
        applyToAll(SwerveModule::setCoast);
    }

    public void stop() {
        applyToAll(SwerveModule::stop);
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
