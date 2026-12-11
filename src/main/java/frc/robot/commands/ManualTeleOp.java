package frc.robot.commands;

import static org.wpilib.units.Units.Radians;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.subsystems.drive.Odometry.Odometry;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.Data.ChassisSpeeds;
import frc.robot.util.MathHelper;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

public class ManualTeleOp extends Command {
    private final Swerve swerve;
    private final Odometry odometry;
    private final Supplier<Translation2d> driveStick, turnStick;
    private final Supplier<Boolean> lockWheels, setpointTurning, slowMode;
    private final Supplier<ChassisSpeeds> driveSpeeds;
    private final PIDController driveController, turnController;

    public ManualTeleOp(
            Swerve swerve,
            Odometry odometry,
            Supplier<Translation2d> driveStick,
            Supplier<Translation2d> turnStick,
            Supplier<Boolean> lockWheels,
            Supplier<Boolean> setpointTurning,
            Supplier<Boolean> slowMode,
            Supplier<ChassisSpeeds> speeds) {
        this.swerve = swerve;
        this.odometry = odometry;

        this.driveStick = driveStick;
        this.turnStick = turnStick;

        this.lockWheels = lockWheels;
        this.setpointTurning = setpointTurning;
        this.slowMode = slowMode;

        this.driveSpeeds = speeds;

        this.driveController =
                new PIDController(DriveConstants.kDriveConstants.kP, DriveConstants.kDriveConstants.kI, DriveConstants.kDriveConstants.kD);
        this.turnController = new PIDController(DriveConstants.kTurnConstants.kP, DriveConstants.kTurnConstants.kI, DriveConstants.kTurnConstants.kD);

        addRequirements(swerve);
    }

    @Override
    public void execute() {
        Translation2d driveControl = driveStick.get();
        Translation2d turnControl = turnStick.get();

        Logger.recordOutput("Control/Drive", driveControl);
        Logger.recordOutput("Control/Turn", turnControl);

        ChassisSpeeds speedControl = driveSpeeds.get();
        LinearVelocity drive = speedControl.driveSpeed();
        AngularVelocity turn = speedControl.turnSpeed();
        if (slowMode.get()) {
            drive = speedControl.driveSpeedSlow();
            turn = speedControl.turnSpeedSlow();
        }

        Rotation2d heading = odometry.getHeading();

        if (Math.abs(driveControl.getX()) < OIConstants.kDeadband) driveControl = new Translation2d(0, driveControl.getY());
        if (Math.abs(driveControl.getY()) < OIConstants.kDeadband) driveControl = new Translation2d(driveControl.getX(), 0);

        if (Math.abs(turnControl.getX()) < OIConstants.kDeadband) turnControl = new Translation2d(0, turnControl.getY());
        if (Math.abs(turnControl.getY()) < OIConstants.kDeadband) turnControl = new Translation2d(turnControl.getX(), 0);

        double turnVel = turnControl.getY();

        if (setpointTurning.get() && turnControl.getAngle().isPresent()) {
            turnVel = 0;

            Rotation2d error = MathHelper.minDist360(heading, turnControl.getAngle().get());
            if (Math.abs(error.getRadians()) > DriveConstants.kAllowedTurnError.abs(Radians)) {
                double strength = turnControl.getNorm();
                turnVel = turnController.calculate(error.getRadians(), 0) * strength;

                Logger.recordOutput("Control/Strength", strength);
            }
        }

        if (driveControl.getAngle().isPresent())
            driveControl = new Translation2d(Math.clamp(Math.pow(driveControl.getNorm(), 3.0), -1, 1), driveControl.getAngle().get());

        drive = MathHelper.clamp(drive, DriveConstants.kDriveMaxSpeed.unaryMinus(), DriveConstants.kDriveMaxSpeed);
        turn = MathHelper.clamp(turn, DriveConstants.kTurnMaxSpeed.unaryMinus(), DriveConstants.kTurnMaxSpeed);

        if (lockWheels.get()) {
            swerve.lockWheels();
            return;
        }

        boolean hold =
                driveControl.getNorm() == 0
                        && turnControl.getNorm() == 0
                        && MathHelper.chassisVelocity(swerve.getChassisVelocities()).compareTo(SwerveModuleConstants.kMaxResistanceThreshold) < 0;

        Logger.recordOutput("Control/Hold?", hold);
        Logger.recordOutput("Control/DriveSpeed", drive);

        if (hold) {
            swerve.holdPositions();
            return;
        }
        swerve.updatePositions();

        ChassisVelocities chassisVelocities =
                new ChassisVelocities(drive.times(driveControl.getX()), drive.times(driveControl.getY()), turn.times(turnVel));

        if (DriveConstants.fieldOriented) chassisVelocities = chassisVelocities.toRobotRelative(heading);

        if (chassisVelocities.equals(new ChassisVelocities())) {
            swerve.stopDrive();
        } else {
            swerve.setVelocities(chassisVelocities);
        }
    }

    @Override
    public void end(boolean interrupted) {
        swerve.stop();
    }
}
