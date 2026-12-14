package frc.robot.opmodes;

import frc.robot.Constants.DriveConstants;
import frc.robot.Robot;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

@Teleop(name = "TeleOp Mode")
public class TeleOpMode extends PeriodicOpMode {
  private final Robot robot;

  public TeleOpMode(Robot robot) {
    this.robot = robot;
  }

  @Override
  public void start() {
    robot.container.setDriveSpeeds(DriveConstants.kTeleOpSpeeds);
    robot.container.swerve.setTurnBraked(true);
  }

  @Override
  public void end() {
    robot.container.swerve.setTurnBraked(false);
  }
}
