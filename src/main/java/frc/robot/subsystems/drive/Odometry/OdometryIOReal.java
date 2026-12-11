package frc.robot.subsystems.drive.Odometry;

import com.ctre.phoenix6.hardware.Pigeon2;
import frc.robot.Constants.CANConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.units.Acceleration2d;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class OdometryIOReal implements OdometryIO {
    private final Swerve swerve;
    private final Pigeon2 pigeon;
    private final SwerveDrivePoseEstimator poseEstimator;

    public OdometryIOReal(Swerve swerve) {
        this.swerve = swerve;
        this.pigeon = new Pigeon2(CANConstants.kPigeonPort, CANConstants.kCANBus);

        this.poseEstimator =
                new SwerveDrivePoseEstimator(DriveConstants.kDriveKinematics, pigeon.getRotation2d(), swerve.getPositions(), new Pose2d());
    }

    @Override
    public void update() {
        poseEstimator.update(getHeading(), swerve.getPositions());
    }

    @Override
    public String getName() {
        return "Odometry";
    }

    @Override
    public void setHeading(Rotation2d heading) {
        pigeon.setYaw(heading.getDegrees());
    }

    @Override
    public void resetHeading() {
        pigeon.setYaw(0);
    }

    @Override
    public void setPose(Pose2d pose) {
        poseEstimator.resetPosition(pigeon.getRotation2d(), swerve.getPositions(), pose);
    }

    @Override
    public Rotation2d getHeading() {
        return pigeon.getRotation2d();
    }

    @Override
    public Pose2d getPose() {
        return poseEstimator.getEstimatedPosition();
    }

    @Override
    public Acceleration2d getAcceleration() {
        return new Acceleration2d(pigeon.getAccelerationX().getValue(), pigeon.getAccelerationY().getValue());
    }
}
