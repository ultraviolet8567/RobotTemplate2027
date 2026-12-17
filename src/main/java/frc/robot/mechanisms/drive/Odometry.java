package frc.robot.mechanisms.drive;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OdometryConstants;
import frc.robot.modules.gyros.GyroIO;
import frc.robot.util.geometry.Acceleration2d;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

import com.ctre.phoenix6.hardware.Pigeon2;

public class Odometry implements Mechanism {
  private final Swerve swerve;
  private final GyroIO gyro;
  private final SwerveDrivePoseEstimator poseEstimator;

  public Odometry(Swerve swerve,GyroIO gyro) {
    System.out.println("[Init] Creating Odometry");
    
		this.swerve = swerve;
		this.gyro = gyro;
		poseEstimator = new SwerveDrivePoseEstimator(DriveConstants.kDriveKinematics, gyro.getHeading(), swerve.getPositions(), new Pose2d());

    Scheduler.getDefault().addPeriodic(this::periodic);
  }

  public Command resetHeadingCommand() {
    return run(
            coroutine -> {
              resetHeading();
            })
        .named("ResetHeading");
  }

  public void periodic() {
    Logger.recordOutput(getName() + "/CurrentPose", getPose());

		poseEstimator.update(getHeading(), swerve.getPositions());
  }

  public void setHeading(Rotation2d heading) {
    gyro.setHeading(heading);
  }

  public void resetHeading() {
    gyro.resetHeading();
  }

  public void setPose(Pose2d pose) {
    poseEstimator.resetPosition(gyro.getHeading(), swerve.getPositions(), pose);
  }

  public Rotation2d getHeading() {
    return gyro.getHeading();
  }

  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  public Acceleration2d getAcceleration() {
    return gyro.getAcceleration();
  }
}
