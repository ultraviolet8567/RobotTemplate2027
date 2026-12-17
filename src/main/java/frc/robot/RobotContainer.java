package frc.robot;

import frc.robot.Constants.CANConstants;
import frc.robot.Constants.DriveConstants;
import frc.robot.mechanisms.drive.Odometry;
import frc.robot.mechanisms.drive.Swerve;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModuleIOSparkMax;
import frc.robot.modules.gyros.GyroIOPigeon2;
import frc.robot.modules.gyros.GyroIOSim;
import frc.robot.simulation.Simulation;
import frc.robot.simulation.bodies.RobotBody;
import frc.robot.util.Data.ChassisSpeeds;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Translation2d;

public class RobotContainer {
  public final Swerve swerve;
  public final Odometry odometry;

  public static final CommandXboxController driver =
      new CommandXboxController(Constants.OIConstants.kDriverControllerPort);
  public static final CommandXboxController operator =
      new CommandXboxController(Constants.OIConstants.kOperatorControllerPort);

  private ChassisSpeeds driveSpeeds = DriveConstants.kTeleOpSpeeds;

  public RobotContainer() {
    swerve =
        new Swerve(
            new SwerveModuleIOSparkMax(DriveConstants.kModuleFL),
            new SwerveModuleIOSparkMax(DriveConstants.kModuleFR),
            new SwerveModuleIOSparkMax(DriveConstants.kModuleBL),
            new SwerveModuleIOSparkMax(DriveConstants.kModuleBR));
    if (RobotBase.isSimulation()) {
      Simulation.init();

      RobotBody robot = new RobotBody("TestRobot", swerve, true);
      Simulation.world.addBody(robot);

      odometry = new Odometry(swerve, new GyroIOSim(robot));
    } else {
      odometry = new Odometry(swerve, new GyroIOPigeon2(CANConstants.kPigeonPort, CANPort.CAN_S2));
    }

    // AutoBuilder.configure(
    //        odometry::getPose,
    //        odometry::setPose,
    //        swerve::getChassisVelocities,
    //        swerve::setVelocities,
    //        DriveConstants.kHolonomicController,
    //        DriveConstants.kDriveConfig,
    //        () -> {
    //            if (MatchState.getAlliance().isPresent()) {
    //                return MatchState.getAlliance().get() == Alliance.RED;
    //            }
    //            return false;
    //        },
    //        swerve);

    configureAutos();
    configureBindings();
  }

  private void configureAutos() {}

  private void configureBindings() {
    swerve.initCommands(
        driver,
        odometry,
        () -> (new Translation2d(-driver.getLeftY(), -driver.getLeftX())),
        () -> (new Translation2d(-driver.getRightY(), -driver.getRightX())),
        () -> (driver.x().getAsBoolean()),
        () -> (driver.leftBumper().getAsBoolean()),
        () -> (driver.rightBumper().getAsBoolean()),
        () -> (driveSpeeds));
    driver.menu().onTrue(odometry.resetHeadingCommand());
  }

  public void setDriveSpeeds(ChassisSpeeds speeds) {
    driveSpeeds = speeds;
  }
}
