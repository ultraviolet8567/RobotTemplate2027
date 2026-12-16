package frc.robot.mechanisms.drive.Odometry;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.OdometryConstants;
import frc.robot.util.units.Acceleration2d;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

public class Odometry implements Mechanism {
  private final OdometryIO io;

  public Odometry(OdometryIO io) {
    System.out.println("[Init] Creating " + io.getName());
    this.io = io;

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
    io.update(OdometryConstants.kOdometryPeriod.in(Seconds));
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
