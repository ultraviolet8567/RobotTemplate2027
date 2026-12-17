package frc.robot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Volts;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import frc.robot.util.Data.ChassisSpeeds;
import frc.robot.util.Data.SwerveModuleGains;
import frc.robot.util.Data.SwerveModulePreset;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;
import org.wpilib.units.measure.Voltage;

public class Constants {
  public static class RobotConstants {
    public static final Time kRobotPeriod = Milliseconds.of(20);
    public static final Time kPhysicsPeriod = Milliseconds.of(1);
    public static final Voltage kNominalVoltage = Volts.of(12);

    public static final Mass kRobotMass = Kilograms.of(50);
    public static final MomentOfInertia kRobotMOI = KilogramSquareMeters.of(5);
  }

  public static class FieldConstants {
    public static final Distance kFieldLength = Feet.of(54);
    public static final Distance kFieldWidth = Feet.of(26);
    public static final Distance kWallWidth = Feet.of(0.5);
    public static final LinearAcceleration kGravity = MetersPerSecondPerSecond.of(9.81);
  }

  public static class SimulationConstants {
    public static final double kSlipEpsilon = 0.1;
  }

  public static class OIConstants {
    public static final ControllerType controllerTypeDriver = ControllerType.XBOX;
    public static final ControllerType controllerTypeOperator = ControllerType.XBOX;

    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;

    public static final double kDeadband = 0.11;
    public static final double kRumbleStrength = 0.025;
  }

  public static class MotorConstants {
    public static final DCMotor kPresetNEO = DCMotor.getNEO(1);
    public static final DCMotor kPresetKrakenX60 = DCMotor.getKrakenX60(1);
    public static final DCMotor kPresetKrakenX44 = DCMotor.getKrakenX44(1);
  }

  public static class DriveConstants {
    public static final int kGear = 1;
    public static final boolean fieldOriented = true;

    public static final LinearVelocity kDriveMaxSpeed = MetersPerSecond.of(5);
    public static final AngularVelocity kTurnMaxSpeed = RadiansPerSecond.of(5 * Math.PI);

    public static final ChassisSpeeds kTeleOpSpeeds =
        new ChassisSpeeds(
            MetersPerSecond.of(5),
            MetersPerSecond.of(1.5),
            RadiansPerSecond.of(3 * Math.PI),
            RadiansPerSecond.of(1 * Math.PI));
    public static final ChassisSpeeds kDemoSpeeds =
        new ChassisSpeeds(
            MetersPerSecond.of(2),
            MetersPerSecond.of(0.5),
            RadiansPerSecond.of(Math.PI / 2),
            RadiansPerSecond.of(Math.PI / 4));

    public static final Angle kAllowedTurnError = Radians.of(0.1);

    public static final LinearAcceleration kMaximumLockAcceleration = MetersPerSecondPerSecond.of(0.01);

    public static final Distance kTrackWidth = Inches.of(21.75);
    public static final Distance kWheelBase = Inches.of(21.75);

    public static final Distance kBumperWidth = Inches.of(32);
    public static final Distance kBumperLength = Inches.of(32);
    public static final Translation2d kSize = new Translation2d(kBumperWidth, kBumperLength);

    public static final String[] kModuleNames =
        new String[] {"SwerveModuleFL", "SwerveModuleFR", "SwerveModuleBL", "SwerveModuleBR"};

    public static final SwerveDriveKinematics kDriveKinematics =
        new SwerveDriveKinematics(
            new Translation2d(kWheelBase.div(2), kTrackWidth.div(2)), // Front left (+/+)
            new Translation2d(kWheelBase.div(2), kTrackWidth.div(-2)), // Front right (+/-)
            new Translation2d(kWheelBase.div(-2), kTrackWidth.div(2)), // Back left (-/+)
            new Translation2d(kWheelBase.div(-2), kTrackWidth.div(-2))); // Back right (-/-)

    public static final SwerveModulePreset kModuleFL =
        new SwerveModulePreset(
            "SwerveModuleFL",
            CANConstants.kDriveMotorPortFL,
            CANConstants.kTurnMotorPortFL,
            SwerveModuleConstants.kMK4NDriveGearRatios[kGear],
            SwerveModuleConstants.kMK4NTurnGearRatio,
            SwerveModuleConstants.kWheelDiameter,
            false,
            true,
            0,
            0.714 - 1.325);
    public static final SwerveModulePreset kModuleFR =
        new SwerveModulePreset(
            "SwerveModuleFR",
            CANConstants.kDriveMotorPortFR,
            CANConstants.kTurnMotorPortFR,
            SwerveModuleConstants.kMK4NDriveGearRatios[kGear],
            SwerveModuleConstants.kMK4NTurnGearRatio,
            SwerveModuleConstants.kWheelDiameter,
            true,
            true,
            1,
            -1.745 - 0.009);
    public static final SwerveModulePreset kModuleBL =
        new SwerveModulePreset(
            "SwerveModuleBL",
            CANConstants.kDriveMotorPortBL,
            CANConstants.kTurnMotorPortBL,
            SwerveModuleConstants.kMK4NDriveGearRatios[kGear],
            SwerveModuleConstants.kMK4NTurnGearRatio,
            SwerveModuleConstants.kWheelDiameter,
            false,
            true,
            2,
            -0.106 + 0.014);
    public static final SwerveModulePreset kModuleBR =
        new SwerveModulePreset(
            "SwerveModuleBR",
            CANConstants.kDriveMotorPortBR,
            CANConstants.kTurnMotorPortBR,
            SwerveModuleConstants.kMK4NDriveGearRatios[kGear],
            SwerveModuleConstants.kMK4NTurnGearRatio,
            SwerveModuleConstants.kWheelDiameter,
            true,
            true,
            3,
            0.048 + 0.412);

    public static final PIDConstants kDriveConstants = new PIDConstants(1.5, 0, 0);
    public static final PIDConstants kTurnConstants = new PIDConstants(0.5, 0, 0.02);
    public static final PPHolonomicDriveController kHolonomicController =
        new PPHolonomicDriveController(kDriveConstants, kTurnConstants);

    public static final SwerveModuleVelocity[] kLockStates =
        new SwerveModuleVelocity[] {
          new SwerveModuleVelocity(0, new Rotation2d(Math.PI / 4)),
          new SwerveModuleVelocity(0, new Rotation2d(-Math.PI / 4)),
          new SwerveModuleVelocity(0, new Rotation2d(-Math.PI / 4)),
          new SwerveModuleVelocity(0, new Rotation2d(Math.PI / 4))
        };

    public static final RobotConfig kDriveConfig =
        new RobotConfig(
            RobotConstants.kRobotMass, RobotConstants.kRobotMOI, SwerveModuleConstants.kModuleConfig, kTrackWidth);
  }

  public static final class SwerveModuleConstants {
    public static final Distance kWheelDiameter = Inches.of(3.75);

    public static final LinearVelocity kMaxSpeed = MetersPerSecond.of(5);
    public static final LinearVelocity kMaxResistanceThreshold = MetersPerSecond.of(0.07);

    public static final Distance kAllowedPositionError = Meters.of(0.001);
    public static final Distance kPositionCorrectionRate = Meters.of(0.00005);

    public static final Angle kAllowedTurnError = Radians.of(0.03);

    public static final double[] kMK5NDriveGearRatios = {
      1, // Filler
      225.0 / 32.0,
      675.0 / 112.0,
      675.0 / 128.0
    };

    public static final double[] kMK4NDriveGearRatios = {
      1, // Filler
      5.9
    };

    public static final double kMK5NTurnGearRatio = 287.0 / 11.0;
    public static final double kMK4NTurnGearRatio = 75.0 / 4.0;

    public static final MomentOfInertia kMK5NDriveMOI = KilogramSquareMeters.of(1);
    public static final MomentOfInertia kMK5NTurnMOI = KilogramSquareMeters.of(1);

    public static final MomentOfInertia kMK4NDriveMOI = KilogramSquareMeters.of(0.0005);
    public static final MomentOfInertia kMK4NTurnMOI = KilogramSquareMeters.of(0.004);

    public static final double[] kDriveGearRatios = kMK4NDriveGearRatios;
    public static final double kTurnGearRatio = kMK4NTurnGearRatio;
    public static final MomentOfInertia kDriveMOI = kMK4NDriveMOI;
    public static final MomentOfInertia kTurnMOI = kMK4NTurnMOI;

    public static final double kBilletKineticCOF = 1.426;
    public static final double kBilletStaticCOF = 1.426;

    public static final double kSpikeKineticCOF = 1.426;
    public static final double kSpikeStaticCOF = 1.426;

    public static final double kKineticCOF = kBilletKineticCOF;
    public static final double kStaticCOF = kBilletStaticCOF;

    public static final DCMotor kTurnMotor = MotorConstants.kPresetNEO;
    public static final DCMotor kDriveMotor = MotorConstants.kPresetNEO;

    // public static final SwerveModuleGains kSparkMaxGains =
    //     new SwerveModuleGains(
    //         new PIDConstants(0.3, 0.0001, 0.1),
    //         new PIDConstants(0.0001, 0.0000005, 0.0001),
    //         0.00215,
    //         new PIDConstants(2, 0.00005, 1));

    public static final SwerveModuleGains kSparkMaxGains =
        new SwerveModuleGains(
            new PIDConstants(0.3, 0.0001, 0),
            new PIDConstants(0.0001, 0.0000005, 0.0001),
            0.00215,
            new PIDConstants(2, 0.00005, 1));

    public static final SwerveModuleGains kTalonFXGains =
        new SwerveModuleGains(new PIDConstants(1, 0, 1), new PIDConstants(0.05, 0, 1), 0.2, new PIDConstants(4, 0, 12));

    public static final ModuleConfig kModuleConfig =
        new ModuleConfig(kWheelDiameter.div(2), kMaxSpeed, 1, kDriveMotor, Amps.of(40), 1);
  }

  public static class OdometryConstants {
    public static final Time kOdometryPeriod = Milliseconds.of(20);
  }

  public static class CANConstants {
    public static final int kDriveMotorPortFL = 10;
    public static final int kTurnMotorPortFL = 20;

    public static final int kDriveMotorPortFR = 11;
    public static final int kTurnMotorPortFR = 21;

    public static final int kDriveMotorPortBL = 12;
    public static final int kTurnMotorPortBL = 22;

    public static final int kDriveMotorPortBR = 13;
    public static final int kTurnMotorPortBR = 23;

    public static final int kPigeonPort = 31;
  }

  public static enum ControllerType {
    XBOX,
    LOGITECH,
    JOYSTICK
  }

  public static enum GearboxType {
    MK4N,
    MK5N
  }

  public static enum RenderMode {
    ROBOT_MAIN,
    ROBOT,
    WIREFRAME
  }
}
