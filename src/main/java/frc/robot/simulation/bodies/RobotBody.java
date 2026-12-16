package frc.robot.simulation.bodies;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.NewtonMeters;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.RenderMode;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.mechanisms.drive.Swerve;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModule;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModuleIO;
import frc.robot.modules.gyros.GyroIOSim;
import frc.robot.modules.motors.MotorSimIO;
import frc.robot.simulation.FieldBody;
import frc.robot.util.SimulationHelper;
import org.dyn4j.dynamics.Force;
import org.dyn4j.geometry.Mass;
import org.dyn4j.geometry.Rectangle;
import org.dyn4j.geometry.Transform;
import org.dyn4j.geometry.Vector2;
import org.wpilib.math.geometry.Translation2d;

public class RobotBody extends FieldBody {
  private final Swerve swerve;
  private final GyroIOSim gyro;
  private final SwerveModuleIO[] modules;

  public RobotBody(String name, Swerve swerve, GyroIOSim gyro, boolean isMain) {
    super("Robot" + name, isMain ? RenderMode.ROBOT_MAIN : RenderMode.ROBOT);
    this.swerve = swerve;
    this.gyro = gyro;
    this.modules = new SwerveModuleIO[4];

    SwerveModule[] moduleWrappers = swerve.getModules();
    for (int i = 0; i < 4; i++) {
      this.modules[i] = moduleWrappers[i].io;
    }

    addFixture(new Rectangle(DriveConstants.kSize.getX(), DriveConstants.kSize.getY()));
    setMass(new Mass(new Vector2(), RobotConstants.kRobotMass.in(Kilograms), RobotConstants.kRobotMOI.in(KilogramSquareMeters)));
    setAtRestDetectionEnabled(false);
    setLinearDamping(0.08);
  }

  @Override
  public void update(double dt) {
    Translation2d[] kinematics = DriveConstants.kDriveKinematics.getModules();

    Transform transform = getTransform();

    for (int i = 0; i < 4; i++) {
      SwerveModuleIO module = modules[i];

      // Swerve modules are NOT centered on the robot, meaning they provide force AND torque
      // This means the force needs to be applied at an offset from the center

      Vector2 offset = SimulationHelper.translationToVector(kinematics[i]);
      offset.rotate(transform.getRotation());

      Vector2 position = transform.getTranslation().add(offset);
      Vector2 velocity = getLinearVelocity();

      // Also also this means if the robot rotates the module gains tangential linear velocity
      // This model does however assume the COM is the direct center of the robot which uhhhh
      // ig???

      Vector2 tangent = offset.getNormalized().getLeftHandOrthogonalVector();
      tangent.multiply(getAngularVelocity() * offset.getMagnitude());
      velocity.add(tangent);

      // This WILL throw an error if the motor entered is not a Sim motor
      Force wheelForce = SimulationHelper.calculateWheelForce(module, velocity, transform.getRotation());

      // Step 1: Apply the force to the simulated robot
      applyForce(wheelForce.getForce(), position);

      // Step 2: Simulate the load of the force on the wheel
      double torque = wheelForce.getForce().getMagnitude() * SwerveModuleConstants.kWheelDiameter.in(Meters) / 2;
      Vector2 forward = new Vector2(module.getRotation().getRadians() + transform.getRotationAngle());
      Vector2 forceDirection = wheelForce.getForce().getNormalized();

      MotorSimIO driveMotor = (MotorSimIO) module.getDriveMotor();
      driveMotor.setLoad(NewtonMeters.of(torque * forward.dot(forceDirection)));
    }
  }
}
