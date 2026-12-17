package frc.robot.util;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModuleIO;
import org.dyn4j.dynamics.Force;
import org.dyn4j.geometry.Rotation;
import org.dyn4j.geometry.Transform;
import org.dyn4j.geometry.Vector2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

public class SimulationHelper {
  public static Pose2d transformToPose(Transform transform) {
    return new Pose2d(transform.getTranslationX(), transform.getTranslationY(), new Rotation2d(transform.getRotationAngle()));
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

  public static Vector2 calculateWheelForce(Vector2 forward, Vector2 velocity, double wheelSpeed, double dt) {
    Vector2 side = new Vector2(-forward.y, forward.x);
    double slip = wheelSpeed - velocity.dot(forward);
    double mass = RobotConstants.kRobotMass.in(Kilograms) / 4;
    double normal = mass * FieldConstants.kGravity.in(MetersPerSecondPerSecond);

    // A forward impulse accelerates the chassis AND slows the wheel. Both reduce slip.
    double radius = SwerveModuleConstants.kWheelDiameter.in(Meters) / 2;
    double inertia = SwerveModuleConstants.kDriveMOI.in(KilogramSquareMeters);
    double effectiveMass = 1 / (1 / mass + radius * radius / inertia);
    Vector2 force = forward.product(effectiveMass * slip / dt).add(side.product(-mass * velocity.dot(side) / dt));

    if (force.getMagnitude() > SwerveModuleConstants.kStaticCOF * normal) {
      force.setMagnitude(SwerveModuleConstants.kKineticCOF * normal);
    }
    return force;
  }
}
