package frc.robot.subsystems.drive.SwerveModule;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;

public interface SwerveModuleIO {
    public default String getName() {
        return null;
    }

    public default void setVelocity(double velocity) {}

    public default void setPosition(double position) {}

    public default void setRotation(Rotation2d rotation) {}

    public default void setState(SwerveModuleVelocity state) {
        state.optimize(getRotation());
        setVelocity(state.velocity);
        setRotation(state.angle);
    }

    public default void resetEncoder() {}

    public default void stop() {}

    public default double getVelocity() {
        return 0;
    }

    public default Rotation2d getAbsoluteRotation() {
        return null;
    }

    public default Rotation2d getRotation() {
        return null;
    }

    public default SwerveModuleVelocity getState() {
        return new SwerveModuleVelocity(getVelocity(), getRotation());
    }

    public default SwerveModulePosition getPosition() {
        return null;
    }
}
