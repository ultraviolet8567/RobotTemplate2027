package frc.robot.util;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SwerveModuleConstants;
import org.dyn4j.dynamics.Force;
import org.dyn4j.geometry.Rotation;
import org.dyn4j.geometry.Transform;
import org.dyn4j.geometry.Vector2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class SimulationHelper {
  public static Pose2d transformToPose(Transform transform) {
    return new Pose2d(
        transform.getTranslationX(), transform.getTranslationY(), new Rotation2d(transform.getRotationAngle()));
  }

  public static Transform poseToTransform(Pose2d pose) {
    Transform transform = new Transform();

    transform.setTranslationX(pose.getX());
    transform.setTranslationY(pose.getY());
    transform.setRotation(pose.getRotation().getRadians());

    return transform;
  }

  public static Translation2d vectorToTranslation(Vector2 vector) {
    return new Translation2d(vector.x, vector.y);
  }

  public static Vector2 translationToVector(Translation2d translation) {
    return new Vector2(translation.getX(), translation.getY());
  }

  public static Rotation2d rotationToRotation2d(Rotation rotation) {
    return new Rotation2d(rotation.toRadians());
  }

  public static Rotation rotation2dToRotation(Rotation2d rotation) {
    return new Rotation(rotation.getRadians());
  }

  public static Force calculateWheelForce(double driveVelocity, Vector2 forward, Vector2 velocity, Vector2 offset) {
    double dt = RobotConstants.kPhysicsPeriod.in(Seconds);

    // Unit vectors based on the angle of the wheel
    // Fore points in the same direction as the angle, and side is perpendicular to fore.
    Vector2 side = new Vector2(forward.y, -forward.x);

    // Slip is the difference in velocity between two objects in contact
    // For the forward slip (direction wheel rolls), compare the velocity of the wheel with the velocity the module
    // For the side slip, you only need to consider the velocity of the module
    double foreSlip = driveVelocity - velocity.dot(forward);
    double sideSlip = -velocity.dot(side);

    // Mass distributed on each of the 4 wheels
    double mass = RobotConstants.kRobotMass.in(Kilograms) / 4;

    // As the wheel turns slip goes down, reducing the effective mass
    double radius = SwerveModuleConstants.kWheelDiameter.in(Meters) / 2;
    double driveMOI = SwerveModuleConstants.kDriveMOI.in(KilogramSquareMeters);
    double robotMOI = RobotConstants.kRobotMOI.in(KilogramSquareMeters) / 4;

    double foreCross = offset.cross(forward);
    double sideCross = offset.cross(side);

    double foreEffective = 1 / (1 / mass + foreCross * foreCross / robotMOI + radius * radius / driveMOI);
    double sideEffective = 1 / (1 / mass + sideCross * sideCross / robotMOI);

    // This is the simulated felt based on the slip
    Vector2 slipForce = forward.product(foreEffective * foreSlip / dt).add(side.product(sideEffective * sideSlip / dt));

    // If the static force could overcome the force, that means static is in play
    // Otherwise, the wheel must slip and therefore kinetic is in play
    // Why can't we use the slip value we already calculated? Fuck off
    double gravity = FieldConstants.kGravity.in(MetersPerSecondPerSecond);
    double weight = gravity * mass;
    if (slipForce.getMagnitude() > SwerveModuleConstants.kStaticCOF * weight) {
      slipForce.setMagnitude(SwerveModuleConstants.kKineticCOF * weight);
    }
    return new Force(slipForce);
  }
}
