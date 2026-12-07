package frc.robot.subsystems.drive.Odometry;

import frc.robot.util.units.Acceleration2d;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public interface OdometryIO {
    public default String getName() {
        return null;
    }

    public default void periodic() {}

    public default void setHeading(Rotation2d heading) {}

    public default void resetHeading() {}

    public default void setPose(Pose2d pose) {}

    public default Rotation2d getHeading() {
        return null;
    }

    public default Pose2d getPose() {
        return null;
    }

    public default Acceleration2d getAcceleration() {
        return null;
    }
}
