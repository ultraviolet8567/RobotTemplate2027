package frc.robot.commands;

import static org.wpilib.units.Units.Radians;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.subsystems.drive.Odometry.Odometry;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.Data.ChassisSpeeds;
import frc.robot.util.MathHelper;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

public class ManualTeleOp implements CustomCommand {
    private final Swerve swerve;
    private final Odometry odometry;
    private final Supplier<Translation2d> driveControl, turnControl;
    private final Supplier<Boolean> lockControl, setpointControl, slowControl;
    private final Supplier<ChassisSpeeds> speedControl;
    private final PIDController driveController, turnController;
    private final Trigger leftRumble, rightRumble;

    public ManualTeleOp(
            CommandXboxController controller,
            Swerve swerve,
            Odometry odometry,
            Supplier<Translation2d> driveControl,
            Supplier<Translation2d> turnControl,
            Supplier<Boolean> lockControl,
            Supplier<Boolean> setpointControl,
            Supplier<Boolean> slowControl,
            Supplier<ChassisSpeeds> speedControl) {

        this.swerve = swerve;
        this.odometry = odometry;

        this.driveControl = driveControl;
        this.turnControl = turnControl;

        this.lockControl = lockControl;
        this.setpointControl = setpointControl;
        this.slowControl = slowControl;

        this.speedControl = speedControl;

        this.driveController =
                new PIDController(DriveConstants.kDriveConstants.kP, DriveConstants.kDriveConstants.kI, DriveConstants.kDriveConstants.kD);
        this.turnController = new PIDController(DriveConstants.kTurnConstants.kP, DriveConstants.kTurnConstants.kI, DriveConstants.kTurnConstants.kD);

        this.leftRumble = new Trigger(setpointEnabled());
        this.rightRumble = new Trigger(slowEnabled());

        leftRumble.whileTrue(new Rumble(controller, RumbleType.LEFT_RUMBLE, OIConstants.kRumbleStrength).getCommand("Left Rumble"));
        rightRumble.whileTrue(new Rumble(controller, RumbleType.RIGHT_RUMBLE, OIConstants.kRumbleStrength).getCommand("Right Rumble"));
    }

    @Override
    public void execute() {
        Translation2d drive = driveControl.get();
        Translation2d turn = turnControl.get();

        Logger.recordOutput("Control/drive", drive);
        Logger.recordOutput("Control/turnVelocity", turn);

        ChassisSpeeds speed = speedControl.get();
        LinearVelocity driveVelocity = speed.driveSpeed();
        AngularVelocity turnVelocity = speed.turnSpeed();
        if (slowEnabled().getAsBoolean()) {
            driveVelocity = speed.driveSpeedSlow();
            turnVelocity = speed.turnSpeedSlow();
        }

        Rotation2d heading = odometry.getHeading();

        if (Math.abs(drive.getX()) < OIConstants.kDeadband) drive = new Translation2d(0, drive.getY());
        if (Math.abs(drive.getY()) < OIConstants.kDeadband) drive = new Translation2d(drive.getX(), 0);

        if (Math.abs(turn.getX()) < OIConstants.kDeadband) turn = new Translation2d(0, turn.getY());
        if (Math.abs(turn.getY()) < OIConstants.kDeadband) turn = new Translation2d(turn.getX(), 0);

        double turnVel = turn.getY();

        if (setpointEnabled().getAsBoolean()) {
            turnVel = 0;

            Rotation2d error = MathHelper.minDist360(heading, turn.getAngle().get());
            if (Math.abs(error.getRadians()) > DriveConstants.kAllowedTurnError.abs(Radians)) {
                double strength = turn.getNorm();
                turnVel = turnController.calculate(error.getRadians(), 0) * strength;

                Logger.recordOutput("Control/Strength", strength);
            }
        }

        if (drive.getAngle().isPresent()) drive = new Translation2d(Math.clamp(Math.pow(drive.getNorm(), 3.0), -1, 1), drive.getAngle().get());

        driveVelocity = MathHelper.clamp(driveVelocity, DriveConstants.kDriveMaxSpeed.unaryMinus(), DriveConstants.kDriveMaxSpeed);
        turnVelocity = MathHelper.clamp(turnVelocity, DriveConstants.kTurnMaxSpeed.unaryMinus(), DriveConstants.kTurnMaxSpeed);

        if (lockControl.get()) {
            swerve.lockWheels();
            return;
        }

        boolean hold =
                drive.getNorm() == 0
                        && turn.getNorm() == 0
                        && MathHelper.chassisVelocity(swerve.getChassisVelocities()).compareTo(SwerveModuleConstants.kMaxResistanceThreshold) < 0;

        Logger.recordOutput("Control/Hold?", hold);
        Logger.recordOutput("Control/DriveSpeed", driveVelocity);

        if (hold) {
            swerve.holdPositions();
            return;
        }
        swerve.updatePositions();

        ChassisVelocities chassisVelocities =
                new ChassisVelocities(driveVelocity.times(drive.getX()), driveVelocity.times(drive.getY()), turnVelocity.times(turnVel));

        if (DriveConstants.fieldOriented) chassisVelocities = chassisVelocities.toRobotRelative(heading);

        if (chassisVelocities.equals(new ChassisVelocities())) {
            swerve.stopDrive();
        } else {
            swerve.setVelocities(chassisVelocities);
        }
    }

    @Override
    public void end() {
        swerve.stop();
    }

    public BooleanSupplier setpointEnabled() {
        return () -> (setpointControl.get() && turnControl.get().getAngle().isPresent());
    }

    public BooleanSupplier slowEnabled() {
        return () -> (slowControl.get());
    }

    @Override
    public Command getCommand(Mechanism mech, String name) {
        return mech.runRepeatedly(this::execute).whenExited(this::end).named(name);
    }
}
