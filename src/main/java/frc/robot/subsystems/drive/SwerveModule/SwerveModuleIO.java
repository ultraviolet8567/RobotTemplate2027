package frc.robot.subsystems.drive.SwerveModule;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public interface SwerveModuleIO {
    public default String getName() {
        return null;
    }

    public default void setRotation(Rotation2d rotation) {}

    public default void setVelocity(LinearVelocity velocity) {}

    public default void setPosition(Distance position) {}

    public default void stopDrive() {}

    public default void stopTurn() {}

    public default void resetEncoder() {}

    public default Rotation2d getRotation() {
        return null;
    }

    public default Rotation2d getAbsoluteRotation() {
        return null;
    }

    public default LinearVelocity getVelocity() {
        return null;
    }

    public default Distance getPosition() {
        return null;
    }

    public default SwerveModuleVelocity getModuleVelocity() {
        return new SwerveModuleVelocity(getVelocity(), getRotation());
    }

    public default SwerveModulePosition getModulePosition() {
        return new SwerveModulePosition(getPosition(), getRotation());
    }
}
