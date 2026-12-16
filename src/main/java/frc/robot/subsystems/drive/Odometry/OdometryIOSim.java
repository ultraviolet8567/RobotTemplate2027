package frc.robot.subsystems.drive.Odometry;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.util.units.Acceleration2d;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class OdometryIOSim implements OdometryIO {
  private final Swerve swerve;
  private final SwerveDrivePoseEstimator poseEstimator;
  private Rotation2d gyro = SimulationConstants.kStartPose.getRotation();
  private Rotation2d headingOffset = new Rotation2d();
  private Acceleration2d acceleration = Acceleration2d.ZERO;

  public OdometryIOSim(Swerve swerve) {
    this.swerve = swerve;

    this.poseEstimator = new SwerveDrivePoseEstimator(DriveConstants.kDriveKinematics, getHeading(), swerve.getPositions(), SimulationConstants.kStartPose);
  }

  public void updateSensors(Rotation2d gyro, Acceleration2d acceleration) {
    this.gyro = gyro;
    this.acceleration = acceleration;
  }

  @Override
  public void update(double dt) {
    poseEstimator.update(getHeading(), swerve.getPositions());
    Logger.recordOutput("Simulation/ModuleVelocities", swerve.getVelocities());
  }

  @Override
  public String getName() {
    return "Odometry";
  }

  @Override
  public void setHeading(Rotation2d heading) {
    headingOffset = heading.minus(gyro);
    setPose(new Pose2d(getPose().getTranslation(), heading));
  }

  @Override
  public void resetHeading() {
    setHeading(new Rotation2d());
  }

  @Override
  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(getHeading(), swerve.getPositions(), pose);
  }

  @Override
  public Rotation2d getHeading() {
    return gyro.plus(headingOffset);
  }

  @Override
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  @Override
  public Acceleration2d getAcceleration() {
    return acceleration;
  }
}
