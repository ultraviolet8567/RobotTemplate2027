package frc.robot;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Inches;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Milliseconds;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.CANBus;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import frc.robot.Constants.MotorPreset;
import frc.robot.util.Data.ChassisSpeeds;
import frc.robot.util.Data.SwerveModuleGains;
import frc.robot.util.Data.SwerveModulePreset;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.*;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearAcceleration;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Mass;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Time;

public class Constants {
  public static class OIConstants {
    public static final ControllerType controllerTypeDriver = ControllerType.XBOX;
    public static final ControllerType controllerTypeOperator = ControllerType.XBOX;

    public static final int kDriverControllerPort = 0;
    public static final int kOperatorControllerPort = 1;

    public static final double kDeadband = 0.11;
    public static final double kRumbleStrength = 0.025;
  }

  public static class MotorPreset {
    public final DCMotor motor;
    public final double momentInertia;

    public MotorPreset(DCMotor motor, double momentInertia) {
      this.motor = motor;
      this.momentInertia = momentInertia;
    }

    public LinearSystem<N2, N1, N2> getLinearSystem(double gearing) {
      return Models.singleJointedArmFromPhysicalConstants(motor, momentInertia, gearing);
    }

    public DCMotorSim getMotorSim(double gearing) {
      return new DCMotorSim(getLinearSystem(gearing), motor);
    }
  }

  public static class MotorConstants {
    public static final MotorPreset kPresetNEO = new MotorPreset(DCMotor.getNEO(1), 0.005);
    public static final MotorPreset kPresetKrakenX60 = new MotorPreset(DCMotor.getKrakenX60(1), 0.005);
    public static final MotorPreset kPresetKrakenX44 = new MotorPreset(DCMotor.getKrakenX44(1), 0.005);
  }

  public static class DriveConstants {
    public static final int kGear = 1;
    public static final boolean fieldOriented = true;

    public static final LinearVelocity kDriveMaxSpeed = MetersPerSecond.of(5);
    public static final AngularVelocity kTurnMaxSpeed = RadiansPerSecond.of(5 * Math.PI);

    public static final ChassisSpeeds kTeleOpSpeeds = new ChassisSpeeds(MetersPerSecond.of(5), MetersPerSecond.of(1.5), RadiansPerSecond.of(3 * Math.PI), RadiansPerSecond.of(1 * Math.PI));
    public static final ChassisSpeeds kDemoSpeeds = new ChassisSpeeds(MetersPerSecond.of(2), MetersPerSecond.of(0.5), RadiansPerSecond.of(Math.PI / 2), RadiansPerSecond.of(Math.PI / 4));

    public static final Angle kAllowedTurnError = Radians.of(0.1);

    public static final LinearAcceleration kMaximumLockAcceleration = MetersPerSecondPerSecond.of(0.01);

    public static final Distance kTrackWidth = Inches.of(21.75);
    public static final Distance kWheelBase = Inches.of(21.75);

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

    public static final Mass kRobotMass = Kilograms.of(50);
    public static final MomentOfInertia kRobotMOI = KilogramSquareMeters.of(1.29);

    public static final PIDConstants kDriveConstants = new PIDConstants(1.5, 0, 0);
    public static final PIDConstants kTurnConstants = new PIDConstants(0.5, 0, 0.02);
    public static final PPHolonomicDriveController kHolonomicController = new PPHolonomicDriveController(kDriveConstants, kTurnConstants);

    public static final SwerveModuleVelocity[] kLockStates =
        new SwerveModuleVelocity[] {
          new SwerveModuleVelocity(0, new Rotation2d(Math.PI / 4)),
          new SwerveModuleVelocity(0, new Rotation2d(-Math.PI / 4)),
          new SwerveModuleVelocity(0, new Rotation2d(-Math.PI / 4)),
          new SwerveModuleVelocity(0, new Rotation2d(Math.PI / 4))
        };

    public static final RobotConfig kRobotConfig = new RobotConfig(kRobotMass, kRobotMOI, SwerveModuleConstants.kModuleConfig, kTrackWidth);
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

    public static final double[] kDriveGearRatios = kMK4NDriveGearRatios;
    public static final double kTurnGearRatio = kMK4NTurnGearRatio;

    public static final MotorPreset kTurnMotor = MotorConstants.kPresetNEO;
    public static final MotorPreset kDriveMotor = MotorConstants.kPresetNEO;

    public static final SwerveModuleGains kSparkMaxGains =
        new SwerveModuleGains(new PIDConstants(0.3, 0.0001, 0.1), new PIDConstants(0.0001, 0.0000005, 0.0001), 0.00215, new PIDConstants(2, 0.00005, 1));

    public static final SwerveModuleGains kTalonFXGains = new SwerveModuleGains(new PIDConstants(1, 0, 1), new PIDConstants(0.05, 0, 1), 0.2, new PIDConstants(4, 0, 12));

    public static final ModuleConfig kModuleConfig = new ModuleConfig(kWheelDiameter.div(2), kMaxSpeed, 1, kDriveMotor.motor, Amps.of(40), 1);
  }

  public static final class SimulationConstants {
    public static final double kLoopSeconds = Robot.DEFAULT_PERIOD;
    public static final int kSubsteps = 20;

    // Simulation-only gains for the 1 ms REV controller updates
    public static final double kDriveD = 1e-7;
    public static final double kTurnD = 0.0001;
    public static final double kLockP = 0.4;
    public static final double kLockD = 0.03;

    // Starting estimates for the battery and tire model
    public static final double kBatteryVoltage = 12.6;
    public static final double kBatteryResistance = 0.018; // Ohms
    public static final double kLongitudinalStiffness = 1100.0; // N per m/s of slip
    public static final double kLateralStiffness = 1100.0;

    // Field and outside bumper dimensions in meters
    public static final double kFieldLength = 16.54;
    public static final double kFieldWidth = 8.21;
    public static final double kBumperLength = 0.86;
    public static final double kBumperWidth = 0.86;
    public static final Pose2d kStartPose = new Pose2d(2.0, kFieldWidth / 2, new Rotation2d());
  }

  public static class OdometryConstants {
    public static final Time kOdometryPeriod = Milliseconds.of(5);
  }

  public static class CANConstants {
    public static final CANPort kCANPort = CANPort.CAN_S1;
    public static final CANBus kCANBus = new CANBus(kCANPort);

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
}
