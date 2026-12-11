package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.OIConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.commands.ManualTeleOp;
import frc.robot.commands.Rumble;
import frc.robot.subsystems.drive.Odometry.Odometry;
import frc.robot.subsystems.drive.Odometry.OdometryIOReal;
import frc.robot.subsystems.drive.Odometry.OdometryIOSim;
import frc.robot.subsystems.drive.Swerve;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIOSim;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIOSparkMax;
import frc.robot.util.Data.ChassisSpeeds;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.RobotBase;
import org.wpilib.math.geometry.Translation2d;

public class RobotContainer {
    public final Swerve swerve;
    public final Odometry odometry;

    public static final CommandXboxController driver = new CommandXboxController(Constants.OIConstants.kDriverControllerPort);
    public static final CommandXboxController operator = new CommandXboxController(Constants.OIConstants.kOperatorControllerPort);

    private ChassisSpeeds driveSpeeds = DriveConstants.kTeleOpSpeeds;

    public RobotContainer() {
        if (RobotBase.isSimulation()) {
            swerve =
                    new Swerve(
                            new SwerveModuleIOSim(DriveConstants.kModuleFL, SwerveModuleConstants.kPresetNEO, SwerveModuleConstants.kPresetNEO),
                            new SwerveModuleIOSim(DriveConstants.kModuleFR, SwerveModuleConstants.kPresetNEO, SwerveModuleConstants.kPresetNEO),
                            new SwerveModuleIOSim(DriveConstants.kModuleBL, SwerveModuleConstants.kPresetNEO, SwerveModuleConstants.kPresetNEO),
                            new SwerveModuleIOSim(DriveConstants.kModuleBR, SwerveModuleConstants.kPresetNEO, SwerveModuleConstants.kPresetNEO));
            odometry = new Odometry(new OdometryIOSim(swerve));
        } else {
            swerve =
                    new Swerve(
                            new SwerveModuleIOSparkMax(DriveConstants.kModuleFL),
                            new SwerveModuleIOSparkMax(DriveConstants.kModuleFR),
                            new SwerveModuleIOSparkMax(DriveConstants.kModuleBL),
                            new SwerveModuleIOSparkMax(DriveConstants.kModuleBR));
            odometry = new Odometry(new OdometryIOReal(swerve));
        }

        AutoBuilder.configure(
                odometry::getPose,
                odometry::setPose,
                swerve::getChassisVelocities,
                swerve::setAutoVelocities,
                DriveConstants.kHolonomicController,
                DriveConstants.kRobotConfig,
                () -> {
                    if (MatchState.getAlliance().isPresent()) {
                        return MatchState.getAlliance().get() == Alliance.RED;
                    }
                    return false;
                },
                swerve);

        configureAutos();
        configureBindings();
    }

    private void configureAutos() {}

    private void configureBindings() {
        swerve.setDefaultCommand(
                new ManualTeleOp(
                        swerve,
                        odometry,
                        () -> (new Translation2d(driver.getLeftX(), driver.getLeftY())),
                        () -> (new Translation2d(driver.getRightX(), driver.getRightY())),
                        () -> (driver.x().getAsBoolean()),
                        () -> (driver.leftBumper().getAsBoolean()),
                        () -> (driver.rightBumper().getAsBoolean()),
                        () -> (driveSpeeds)));
        driver.rightBumper().whileTrue(new Rumble(driver, RumbleType.RIGHT_RUMBLE, OIConstants.kRumbleStrength));
        driver.leftBumper().whileTrue(new Rumble(driver, RumbleType.LEFT_RUMBLE, OIConstants.kRumbleStrength));
        driver.menu().onTrue(new InstantCommand(() -> odometry.resetHeading()));
    }

    public void setDriveSpeeds(ChassisSpeeds speeds) {
        driveSpeeds = speeds;
    }
}
