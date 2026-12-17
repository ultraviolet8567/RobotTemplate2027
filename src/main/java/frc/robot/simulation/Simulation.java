package frc.robot.simulation;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.simulation.bodies.StaticBody;
import org.dyn4j.collision.AxisAlignedBounds;
import org.dyn4j.geometry.Rectangle;
import org.dyn4j.geometry.Rotation;
import org.dyn4j.geometry.Vector2;
import org.dyn4j.world.World;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

public class Simulation {
  public static final World<FieldBody> world = new World<>();
  public static final Field2d field = new Field2d();

  public static void init() {
    world.setBounds(
        new AxisAlignedBounds(
            FieldConstants.kFieldLength.plus(FieldConstants.kWallWidth.times(2)).in(Meters),
            FieldConstants.kFieldWidth.plus(FieldConstants.kWallWidth.times(2)).in(Meters)));

    Rectangle lengthWall = new Rectangle(FieldConstants.kFieldLength.in(Meters), FieldConstants.kWallWidth.in(Meters));
    Rectangle widthWall = new Rectangle(FieldConstants.kWallWidth.in(Meters), FieldConstants.kFieldWidth.in(Meters));

    double length = FieldConstants.kFieldLength.plus(FieldConstants.kWallWidth).div(2).in(Meters);
    double width = FieldConstants.kFieldWidth.plus(FieldConstants.kWallWidth).div(2).in(Meters);

    new StaticBody("WallTop", lengthWall).addTo(world, new Vector2(0, width), new Rotation());
    new StaticBody("WallBot", lengthWall).addTo(world, new Vector2(0, -width), new Rotation());
    new StaticBody("WallRed", widthWall).addTo(world, new Vector2(length, 0), new Rotation());
    new StaticBody("WallBlu", widthWall).addTo(world, new Vector2(-length, 0), new Rotation());

    world.setGravity(0, 0);
  }

  public static void update(double dt) {
    double simulationPeriod = RobotConstants.kPhysicsPeriod.in(Seconds);
    int steps = (int) Math.round(dt / simulationPeriod);

    for (int step = 0; step < steps; step++) {
      for (FieldBody body : world.getBodies()) {
        body.update(simulationPeriod);
      }
      world.step(1, simulationPeriod);
    }

    for (FieldBody body : world.getBodies()) {
      body.render(field);
    }

    Telemetry.log("Simulation/Field", field);
  }
}
