package frc.robot.util;

import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModule;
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

  public static Force calculateWheelForce(SwerveModule module, Vector2 velocity, Rotation heading) {
    double turnAngle = module.targetRotation.getRadians() + heading.toRadians();
    double dt = RobotConstants.kRobotPeriod.in(Seconds) / SimulationConstants.kSubsteps;

    // Unit vectors based on the angle of the wheel
    // Fore points in the same direction as the angle, and side is perpendicular to fore.
    Vector2 fore = new Vector2(Math.cos(turnAngle), Math.sin(turnAngle));
    Vector2 side = new Vector2(fore.y, -fore.x);

    // Slip is the difference in velocity between two objects in contact
    // For the forward slip (direction wheel rolls), compare the velocity of the wheel with the velocity the module
    // For the side slip, you only need to consider the velocity of the module
    double foreSlip = module.io.getVelocity().in(MetersPerSecond) - velocity.dot(fore);
    double sideSlip = -velocity.dot(side);
    Vector2 slip = fore.product(foreSlip).add(side.product(sideSlip));

    // Weight/Force distributed on each of the 4 wheels
    double gravity = FieldConstants.kGravity.in(MetersPerSecondPerSecond);
    double mass = RobotConstants.kRobotMass.in(Kilograms) / 4;
    double weight = gravity * mass;

    // This is the simulated felt based on the slip
    Vector2 force = slip.product(mass / dt);

    // This is the maximum force the wheel can output (since static > kinetic friction in strength)
    double staticForce = SwerveModuleConstants.kStaticCOF * weight;

    // If the static force could overcome the force, that means static is in play
    // Otherwise, the wheel must slip and therefore kinetic is in play
    // Why can't we use the slip value we already calculated? Fuck off
    if (staticForce > force.getMagnitude()) {
      // Static
      return new Force(force);
    } else {
      // Kinetic
      return new Force(force.getNormalized().multiply(SwerveModuleConstants.kKineticCOF * weight));
    }

    // Manually written comments ftw
  }
}
