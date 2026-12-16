package frc.robot.subsystems.drive;

import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.Kilograms;
import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.SimulationConstants;
import frc.robot.Constants.SwerveModuleConstants;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIOSparkMax;
import frc.robot.subsystems.drive.SwerveModule.SwerveModuleIOSparkMax.SimMotors;
import frc.robot.util.units.Acceleration2d;
import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Geometry;
import org.dyn4j.geometry.Mass;
import org.dyn4j.geometry.MassType;
import org.dyn4j.geometry.Vector2;
import org.dyn4j.world.World;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.BatterySim;
import org.wpilib.simulation.RoboRioSim;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

public class SwerveDriveSim {
  private final SwerveModuleIOSparkMax[] modules;
  private final SimMotors[] motors;
  private final Vector2[] offsets;
  private final World<Body> world = new World<>();
  private final Field2d field = new Field2d();
  private final Body robot = new Body();
  private final double maxForce;
  private Acceleration2d acceleration = Acceleration2d.ZERO;

  public SwerveDriveSim(SwerveModuleIOSparkMax moduleFL, SwerveModuleIOSparkMax moduleFR, SwerveModuleIOSparkMax moduleBL, SwerveModuleIOSparkMax moduleBR) {
    modules = new SwerveModuleIOSparkMax[] {moduleFL, moduleFR, moduleBL, moduleBR};
    motors = new SimMotors[modules.length];
    offsets = new Vector2[modules.length];
    maxForce = DriveConstants.kRobotMass.in(Kilograms) * 9.81 * SwerveModuleConstants.kModuleConfig.wheelCOF / modules.length;
    RoboRioSim.setVInVoltage(SimulationConstants.kBatteryVoltage);
    Translation2d[] locations = DriveConstants.kDriveKinematics.getModules();
    for (int i = 0; i < modules.length; i++) {
      motors[i] = modules[i].getSimMotors();
      offsets[i] = new Vector2(locations[i].getX(), locations[i].getY());
    }

    world.setGravity(0, 0);
    double length = SimulationConstants.kFieldLength;
    double width = SimulationConstants.kFieldWidth;
    addWall(-0.1, width / 2, 0.2, width);
    addWall(length + 0.1, width / 2, 0.2, width);
    addWall(length / 2, -0.1, length, 0.2);
    addWall(length / 2, width + 0.1, length, 0.2);

    robot.addFixture(Geometry.createRectangle(SimulationConstants.kBumperLength, SimulationConstants.kBumperWidth)).setRestitution(0.05);
    robot.setMass(new Mass(new Vector2(), DriveConstants.kRobotMass.in(Kilograms), DriveConstants.kRobotMOI.in(KilogramSquareMeters)));
    robot.setAtRestDetectionEnabled(false);
    robot.setLinearDamping(0.08);
    Pose2d start = SimulationConstants.kStartPose;
    robot.rotate(start.getRotation().getRadians());
    robot.translate(start.getX(), start.getY());
    world.addBody(robot);
  }

  private void addWall(double x, double y, double length, double width) {
    Body wall = new Body();
    wall.addFixture(Geometry.createRectangle(length, width)).setRestitution(0);
    wall.setMass(MassType.INFINITE);
    wall.translate(x, y);
    world.addBody(wall);
  }

  private Vector2 getWheelForce(SimMotors motor, Vector2 velocity, double heading) {
    double angle = heading + motor.turn().getAngularPosition();
    Vector2 forward = new Vector2(Math.cos(angle), Math.sin(angle));
    Vector2 sideways = new Vector2(-forward.y, forward.x);
    double slip = motor.drive().getAngularVelocity() * motor.radius() - velocity.dot(forward);
    double driveForce = SimulationConstants.kLongitudinalStiffness * slip;
    double sideForce = -SimulationConstants.kLateralStiffness * velocity.dot(sideways);

    // Both axes share the available tire grip. The wheel feels the opposite torque
    Vector2 force = forward.product(driveForce).add(sideways.product(sideForce));
    if (force.getMagnitude() > maxForce) force.setMagnitude(maxForce);
    motor.drive().setLoadTorque(force.dot(forward) * motor.radius());
    return force;
  }

  public void update() {
    Vector2 previous = robot.getLinearVelocity().copy();
    double dt = SimulationConstants.kLoopSeconds / SimulationConstants.kSubsteps;
    double supplyCurrent = 0;
    for (int step = 0; step < SimulationConstants.kSubsteps; step++) {
      double heading = robot.getTransform().getRotationAngle();
      for (int i = 0; i < modules.length; i++) {
        Vector2 point = robot.getWorldPoint(offsets[i]);
        Vector2 force = getWheelForce(motors[i], robot.getLinearVelocity(point), heading);
        robot.applyForce(force, point);
        modules[i].update(dt);
        supplyCurrent += motors[i].drive().getSupplyCurrent() + motors[i].turn().getSupplyCurrent();
      }
      world.step(1, dt);
    }
    // One battery supplies all eight motors. Average the PWM load over this robot cycle
    supplyCurrent /= SimulationConstants.kSubsteps;
    double batteryVoltage = BatterySim.calculateLoadedBatteryVoltage(SimulationConstants.kBatteryVoltage, SimulationConstants.kBatteryResistance, supplyCurrent);

    RoboRioSim.setVInVoltage(batteryVoltage);
    Pose2d pose = getPose();
    field.setRobotPose(pose);
    Telemetry.log("Field", field);
    Logger.recordOutput("Simulation/RobotPose", pose);
    Logger.recordOutput("Simulation/SpeedMetersPerSecond", getSpeed());
    Logger.recordOutput("Simulation/BatteryVolts", batteryVoltage);
    Logger.recordOutput("Simulation/SupplyAmps", supplyCurrent);

    Vector2 change = robot.getLinearVelocity().difference(previous).rotate(-robot.getTransform().getRotationAngle());
    acceleration = new Acceleration2d(MetersPerSecondPerSecond.of(change.x / SimulationConstants.kLoopSeconds), MetersPerSecondPerSecond.of(change.y / SimulationConstants.kLoopSeconds));
  }

  public Pose2d getPose() {
    Vector2 center = robot.getWorldCenter();
    return new Pose2d(center.x, center.y, new Rotation2d(robot.getTransform().getRotationAngle()));
  }

  public double getSpeed() {
    return robot.getLinearVelocity().getMagnitude();
  }

  public Acceleration2d getAcceleration() {
    return acceleration;
  }
}
