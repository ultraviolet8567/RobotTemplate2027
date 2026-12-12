package frc.robot.subsystems.drive;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.commands.ManualTeleOp;
import frc.robot.commands.Rumble;
import frc.robot.subsystems.drive.Odometry.Odometry;
import frc.robot.subsystems.drive.SwerveModule.SwerveModule;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIO;
import frc.robot.util.Data.ChassisSpeeds;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public class Swerve implements Mechanism {
    private final SwerveModule moduleFL, moduleBL, moduleFR, moduleBR;

    private ManualTeleOp manualTeleOp;
    private Rumble leftRumble, rightRumble;

    public Swerve(SwerveModuleIO moduleFL, SwerveModuleIO moduleFR, SwerveModuleIO moduleBL, SwerveModuleIO moduleBR) {
        System.out.println("[Init] Creating Swerve");

        this.moduleFL = new SwerveModule(moduleFL);
        this.moduleBL = new SwerveModule(moduleBL);
        this.moduleFR = new SwerveModule(moduleFR);
        this.moduleBR = new SwerveModule(moduleBR);
    }

    public void initCommands(
            CommandXboxController controller,
            Odometry odometry,
            Supplier<Translation2d> driveStick,
            Supplier<Translation2d> turnStick,
            Supplier<Boolean> lockWheels,
            Supplier<Boolean> setpointTurning,
            Supplier<Boolean> slowMode,
            Supplier<ChassisSpeeds> driveSpeeds) {

        manualTeleOp = new ManualTeleOp(controller, this, odometry, driveStick, turnStick, lockWheels, setpointTurning, slowMode, driveSpeeds);

        setDefaultCommand(manualTeleOp.getCommand(this, "SwervePeriodic"));
    }

    public void setVelocities(SwerveModuleVelocity[] moduleStates) {
        moduleStates = SwerveDriveKinematics.desaturateWheelVelocities(moduleStates, SwerveModuleConstants.kMaxSpeed);
        moduleFL.setState(moduleStates[0]);
        moduleFR.setState(moduleStates[1]);
        moduleBL.setState(moduleStates[2]);
        moduleBR.setState(moduleStates[3]);

        Logger.recordOutput(getName() + "/TargetVelocities", moduleStates);
    }

    public void setVelocities(ChassisVelocities chassisVelocities) {
        SwerveModuleVelocity[] moduleStates = DriveConstants.kDriveKinematics.toSwerveModuleVelocities(chassisVelocities);
        setVelocities(moduleStates);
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

    public void holdPositions() {
        applyToAll(SwerveModule::holdPosition);
    }

    public void lockWheels() {
        setVelocities(DriveConstants.kLockStates);
        holdPositions();
    }

    public void resetEncoders() {
        applyToAll(SwerveModule::resetEncoder);
    }

    public void setDriveBraked(boolean isBraked) {
        if (isBraked) applyToAll(SwerveModule::setDriveBrake);
        else applyToAll(SwerveModule::setDriveCoast);
    }

    public void setTurnBraked(boolean isBraked) {
        if (isBraked) applyToAll(SwerveModule::setTurnBrake);
        else applyToAll(SwerveModule::setTurnCoast);
    }

    public void stopDrive() {
        applyToAll(SwerveModule::stopDrive);
    }

    public void stopTurn() {
        applyToAll(SwerveModule::stopTurn);
    }

    public void stop() {
        applyToAll(SwerveModule::stop);
    }

    public SwerveModulePosition[] getPositions() {
        return new SwerveModulePosition[] {
            moduleFL.getModulePosition(), moduleFR.getModulePosition(), moduleBL.getModulePosition(), moduleBR.getModulePosition()
        };
    }

    public SwerveModuleVelocity[] getVelocities() {
        return new SwerveModuleVelocity[] {
            moduleFL.getModuleVelocity(), moduleFR.getModuleVelocity(), moduleBL.getModuleVelocity(), moduleBR.getModuleVelocity()
        };
    }

    public ChassisVelocities getChassisVelocities() {
        return DriveConstants.kDriveKinematics.toChassisVelocities(getVelocities());
    }
}
