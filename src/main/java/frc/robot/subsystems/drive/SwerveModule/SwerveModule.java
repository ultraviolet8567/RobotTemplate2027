package frc.robot.subsystems.drive.SwerveModule;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;

import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.util.MathHelper;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class SwerveModule extends SubsystemBase {
    private final SwerveModuleIO io;

    private Distance targetPosition = Meters.zero();

    public SwerveModule(SwerveModuleIO io) {
        System.out.println("[Init] Creating " + io.getName());
        this.io = io;
        updatePosition();
    }

    @Override
    public void periodic() {
        if (MathHelper.atAngle(getRotation(), getAbsoluteRotation(), SwerveModuleConstants.kAllowedTurnError)) {
            resetEncoder();
        }

        Logger.recordOutputMeasure("Swerve/Modules/" + io.getName() + "/TargetPosition", targetPosition);
        Logger.recordOutputMeasure("Swerve/Modules/" + io.getName() + "/CurrentPosition", io.getPosition());
    }

    public void setRotation(Rotation2d rotation) {
        if (MathHelper.atAngle(getRotation(), rotation, SwerveModuleConstants.kAllowedTurnError)) {
            io.stopTurn();
        } else {
            io.setRotation(rotation);
        }
    }

    public void setVelocity(LinearVelocity velocity) {
        if (velocity.isNear(getVelocity(), SwerveModuleConstants.kAllowedDriveError)) {
            return;
        }
        io.setVelocity(velocity);
    }

    public void setPosition(Distance position) {
        if (position.isNear(getPosition(), SwerveModuleConstants.kAllowedPositionError)) {
            io.stopDrive();
        } else {
            io.setPosition(position);
        }
    }

    public void updatePosition() {
        targetPosition = io.getPosition();
    }

    public void holdPosition() {
        Distance error = MathHelper.abs(targetPosition.minus(io.getPosition()));
        if (error.compareTo(SwerveModuleConstants.kPositionResetOffset) > 0) {
            updatePosition();
        } else if (error.compareTo(SwerveModuleConstants.kAllowedPositionError) > 0) {
            targetPosition = MathHelper.moveToward(targetPosition, io.getPosition(), SwerveModuleConstants.kPositionCorrectionRate);
        }
        setPosition(targetPosition);
    }

    public void resetEncoder() {
        io.resetEncoder();
    }

    public void setBrake() {
        io.setBrake();
    }

    public void setCoast() {
        io.setCoast();
    }

    public void stop() {
        io.stopDrive();
        io.stopTurn();
    }

    public void setState(SwerveModuleVelocity state) {
        state = state.optimize(getRotation()).cosineScale(getRotation());
        setVelocity(MetersPerSecond.of(state.velocity));
        setRotation(state.angle);
    }

    public Rotation2d getRotation() {
        return io.getRotation();
    }

    public Rotation2d getAbsoluteRotation() {
        return io.getAbsoluteRotation();
    }

    public LinearVelocity getVelocity() {
        return io.getVelocity();
    }

    public Distance getPosition() {
        return io.getPosition();
    }

    public SwerveModuleVelocity getModuleVelocity() {
        return new SwerveModuleVelocity(getVelocity(), getRotation());
    }

    public SwerveModulePosition getModulePosition() {
        return new SwerveModulePosition(getPosition(), getRotation());
    }
}
