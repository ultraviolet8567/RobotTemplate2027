package frc.robot.subsystems.drive.Odometry;

import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.units.Acceleration2d;

public class OdometryIOSim implements OdometryIO {
	private final Swerve swerve;
  private final SwerveDrivePoseEstimator poseEstimator;

  public OdometryIOSim(Swerve swerve) {
    this.swerve = swerve;

    this.poseEstimator = new SwerveDrivePoseEstimator(DriveConstants.kDriveKinematics, new Rotation2d(), swerve.getPositions(), new Pose2d());
  }

  @Override
  public void update(double dt) {
    poseEstimator.update(getHeading(), swerve.getPositions());
  }

  @Override
  public String getName() {
    return "Odometry";
  }

  @Override
  public void setHeading(Rotation2d heading) {
  
  }

  @Override
  public void resetHeading() {

  }

  @Override
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(new Rotation2d(), swerve.getPositions(), pose);
  }

  @Override
  public Rotation2d getHeading() {
		return null;
  }

  @Override
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  @Override
  public Acceleration2d getAcceleration() {
    return null;
  }
}
