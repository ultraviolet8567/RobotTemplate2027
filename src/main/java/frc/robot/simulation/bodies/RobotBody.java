package frc.robot.simulation.bodies;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.RenderMode;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.mechanisms.drive.Swerve;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModule;
import frc.robot.mechanisms.drive.SwerveModule.SwerveModuleIO;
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
  private final SwerveModuleIO[] modules;
  private final Vector2[] offsets;
  private double radius = SwerveModuleConstants.kWheelDiameter.in(Meters) / 2;

  public RobotBody(String name, Swerve swerve, boolean isMain) {
    super("Robot" + name, isMain ? RenderMode.ROBOT_MAIN : RenderMode.ROBOT);

    SwerveModule[] wrappers = swerve.getModules();
    Translation2d[] locations = DriveConstants.kDriveKinematics.getModules();

    modules = new SwerveModuleIO[4];
    offsets = new Vector2[4];

    for (int i = 0; i < 4; i++) {
      this.modules[i] = wrappers[i].io;
      offsets[i] = SimulationHelper.translationToVector(locations[i]);
    }

    addFixture(new Rectangle(DriveConstants.kSize.getX(), DriveConstants.kSize.getY()));
    setMass(new Mass(new Vector2(), RobotConstants.kRobotMass.in(Kilograms), RobotConstants.kRobotMOI.in(KilogramSquareMeters)));
    setAtRestDetectionEnabled(false);
  }

  @Override
  public void update(double dt) {
    double heading = getTransform().getRotationAngle();

    for (int i = 0; i < 4; i++) {
      SwerveModuleIO module = modules[i];
      MotorSimIO drive = (MotorSimIO) module.getDriveMotor();
      MotorSimIO turn = (MotorSimIO) module.getTurnMotor();

      Vector2 point = getWorldPoint(offsets[i]);
      Vector2 forward = new Vector2(heading + turn.getAngularPosition().in(Radians));

      double speed = drive.getAngularVelocity().in(RadiansPerSecond) * radius;
      Vector2 force = SimulationHelper.calculateWheelForce(forward, getLinearVelocity(point), speed, dt);

      applyForce(force, point);

      module.setDriveLoad(NewtonMeters.of(force.dot(forward) * radius));
      module.update(dt);
    }
  }
}
