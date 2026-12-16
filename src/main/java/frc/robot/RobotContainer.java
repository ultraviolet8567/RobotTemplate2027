package frc.robot;

import frc.robot.Constants.DriveConstants;
import frc.robot.subsystems.drive.Odometry.Odometry;
import frc.robot.subsystems.drive.Odometry.OdometryIOReal;
import frc.robot.subsystems.drive.Odometry.OdometryIOSim;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.subsystems.drive.SwerveDriveSim;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIOSparkMax;
import frc.robot.util.Data.ChassisSpeeds;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Translation2d;

public class RobotContainer {
  public final Swerve swerve;
  public final Odometry odometry;

  public static final CommandXboxController driver = new CommandXboxController(Constants.OIConstants.kDriverControllerPort);
  public static final CommandXboxController operator = new CommandXboxController(Constants.OIConstants.kOperatorControllerPort);

  private final SwerveDriveSim sim;
  private final OdometryIOSim odometrySim;
  private ChassisSpeeds driveSpeeds = DriveConstants.kTeleOpSpeeds;

  public RobotContainer() {
    var moduleFL = new SwerveModuleIOSparkMax(DriveConstants.kModuleFL);
    var moduleFR = new SwerveModuleIOSparkMax(DriveConstants.kModuleFR);
    var moduleBL = new SwerveModuleIOSparkMax(DriveConstants.kModuleBL);
    var moduleBR = new SwerveModuleIOSparkMax(DriveConstants.kModuleBR);
    swerve = new Swerve(moduleFL, moduleFR, moduleBL, moduleBR);
    if (RobotBase.isSimulation()) {
      sim = new SwerveDriveSim(moduleFL, moduleFR, moduleBL, moduleBR);
      odometrySim = new OdometryIOSim(swerve);
      odometry = new Odometry(odometrySim);
    } else {
      sim = null;
      odometrySim = null;
      odometry = new Odometry(new OdometryIOReal(swerve));
    }

    // AutoBuilder.configure(
    //        odometry::getPose,
    //        odometry::setPose,
    //        swerve::getChassisVelocities,
    //        swerve::setVelocities,
    //        DriveConstants.kHolonomicController,
    //        DriveConstants.kRobotConfig,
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

  public void simulationPeriodic() {
    if (sim == null) return;
    sim.update();
    odometrySim.updateSensors(sim.getPose().getRotation(), sim.getAcceleration());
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
