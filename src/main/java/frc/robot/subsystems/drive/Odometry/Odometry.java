package frc.robot.subsystems.drive.Odometry;

import frc.robot.util.units.Acceleration2d;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class Odometry extends SubsystemBase {
    private final OdometryIO io;

    public Odometry(OdometryIO io) {
        System.out.println("[Init] Creating " + io.getName());
        this.io = io;
    }

    @Override
    public void periodic() {
        Logger.recordOutput(getName() + "/Pose", getHeading());
        io.periodic();
    }

    public void setHeading(Rotation2d heading) {
        io.setHeading(heading);
    }

    public void resetHeading() {
        io.resetHeading();
    }

    public void setPose(Pose2d pose) {
        io.setPose(pose);
    }

    public Rotation2d getHeading() {
        return io.getHeading();
    }

    public Pose2d getPose() {
        return io.getPose();
    }

    public Acceleration2d getAcceleration() {
        return io.getAcceleration();
    }
}
