package frc.robot.commands;

import static org.wpilib.units.Units.Radians;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.subsystems.drive.Odometry.Odometry;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.MathHelper;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearVelocity;

public class ManualTeleOp extends Command {
    private final Swerve swerve;
    private final Odometry odometry;
    private final CommandXboxController controller;
    private final Supplier<Double> leftX, leftY, rightX, rightY;
    private final Supplier<LinearVelocity> driveSpeed;
    private final Supplier<AngularVelocity> turnSpeed;
    private final Supplier<Boolean> buttonX, leftBumper;
    private final PIDController pidController;

    public ManualTeleOp(
            Swerve swerve,
            Odometry odometry,
            CommandXboxController controller,
            Supplier<LinearVelocity> driveSpeed,
            Supplier<AngularVelocity> turnSpeed) {
        this.swerve = swerve;
        this.odometry = odometry;
        this.controller = controller;

        this.driveSpeed = driveSpeed;
        this.turnSpeed = turnSpeed;

        this.leftX = () -> -this.controller.getLeftY();
        this.leftY = () -> -this.controller.getLeftX();
        this.rightX = () -> -this.controller.getRightY();
        this.rightY = () -> -this.controller.getRightX();
        this.buttonX = () -> this.controller.x().getAsBoolean();
        this.leftBumper = () -> this.controller.leftBumper().getAsBoolean();

        this.pidController = new PIDController(0.5, 0, 0.02);

        addRequirements(swerve);
    }

    @Override
    public void execute() {
        Translation2d driveControl = new Translation2d(leftX.get(), leftY.get());
        Translation2d turnControl = new Translation2d(rightX.get(), rightY.get());

        Logger.recordOutput("Control/Drive", driveControl);
        Logger.recordOutput("Control/Turn", turnControl);

        LinearVelocity drive = driveSpeed.get();
        AngularVelocity turn = turnSpeed.get();
        Rotation2d heading = odometry.getHeading();

        if (Math.abs(driveControl.getX()) < OIConstants.kDeadband) driveControl = new Translation2d(0, driveControl.getY());
        if (Math.abs(driveControl.getY()) < OIConstants.kDeadband) driveControl = new Translation2d(driveControl.getX(), 0);

        if (Math.abs(turnControl.getX()) < OIConstants.kDeadband) turnControl = new Translation2d(0, turnControl.getY());
        if (Math.abs(turnControl.getY()) < OIConstants.kDeadband) turnControl = new Translation2d(turnControl.getX(), 0);

        double turnVel = turnControl.getY();

        if (leftBumper.get() && turnControl.getAngle().isPresent()) {
            turnVel = 0;

            Rotation2d error = MathHelper.minDist360(heading, turnControl.getAngle().get());
            if (Math.abs(error.getRadians()) > DriveConstants.kAllowedTurnError.abs(Radians)) {
                double strength = turnControl.getNorm();
                turnVel = pidController.calculate(error.getRadians(), 0) * strength;

                Logger.recordOutput("Control/Strength", strength);
            }
        }

        if (driveControl.getAngle().isPresent())
            driveControl = new Translation2d(Math.clamp(Math.pow(driveControl.getNorm(), 3.0), -1, 1), driveControl.getAngle().get());

        drive = MathHelper.clamp(drive, DriveConstants.kDriveMaxSpeed.unaryMinus(), DriveConstants.kDriveMaxSpeed);
        turn = MathHelper.clamp(turn, DriveConstants.kTurnMaxSpeed.unaryMinus(), DriveConstants.kTurnMaxSpeed);

        if (buttonX.get()) {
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
            swerve.holdPosition();
            return;
        }
        swerve.updatePositions();

        ChassisVelocities chassisSpeed =
                new ChassisVelocities(drive.times(driveControl.getX()), drive.times(driveControl.getY()), turn.times(turnVel));
        if (FieldConstants.fieldOriented) chassisSpeed = chassisSpeed.toRobotRelative(heading);
        swerve.setStates(chassisSpeed);
    }

    @Override
    public void end(boolean interrupted) {
        swerve.stop();
    }
}
