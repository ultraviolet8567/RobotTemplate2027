package frc.robot.simulation.bodies;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.NewtonMeters;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.RenderMode;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.mechanisms.drive.Swerve;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModule;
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
  private final SwerveModule[] modules;

  public RobotBody(String name, Swerve swerve, boolean isMain) {
    super("Robot" + name, isMain ? RenderMode.ROBOT_MAIN : RenderMode.ROBOT);
    this.swerve = swerve;
    this.modules = swerve.getModules();

    addFixture(new Rectangle(DriveConstants.kSize.getX(), DriveConstants.kSize.getY()));
    setMass(
        new Mass(
            new Vector2(), RobotConstants.kRobotMass.in(Kilograms), RobotConstants.kRobotMOI.in(KilogramSquareMeters)));
    setAtRestDetectionEnabled(false);
  }

  @Override
  public void update(double dt) {
    Translation2d[] kinematics = DriveConstants.kDriveKinematics.getModules();

    Transform transform = getTransform();

    for (int i = 0; i < 4; i++) {
      SwerveModule module = modules[i];

      // Swerve modules are NOT centered on the robot, meaning they provide force AND torque
      // This means the force needs to be applied at an offset from the center
      // Also also this means if the robot rotates the module gains tangential linear velocity
      // This model does however assume the COM is the direct center of the robot which uhhhh
      // ig???

      Vector2 offset = getWorldVector(SimulationHelper.translationToVector(kinematics[i]));

      Vector2 position = transform.getTranslation().add(offset);
      Vector2 velocity = getLinearVelocity(position);

      double turnAngle = module.getRotation().getRadians();
      Vector2 forward = new Vector2(transform.getRotationAngle() + turnAngle);
      
      MotorSimIO driveMotor = (MotorSimIO) module.io.getDriveMotor();

      double driveVelocity = driveMotor.getFreeAngularVelocity(dt) * SwerveModuleConstants.kWheelDiameter.in(Meters) / 2;

      // This WILL throw an error if the motor entered is not a Sim motor
      Force wheelForce = SimulationHelper.calculateWheelForce(driveVelocity, forward, velocity, offset);

      // if (i == 0) {
      //   System.out.println(wheelForce.getForce().getMagnitude());
      // }

      applyForce(wheelForce.getForce(), position);

      double torque = wheelForce.getForce().getMagnitude() * SwerveModuleConstants.kWheelDiameter.in(Meters) / 2;
      Vector2 forceDirection = wheelForce.getForce().getNormalized();

      MotorSimIO turnMotor = (MotorSimIO) module.io.getTurnMotor();

      driveMotor.setLoad(NewtonMeters.of(torque * forward.dot(forceDirection)));

      driveMotor.update();
      turnMotor.update();
    }
  }
}
