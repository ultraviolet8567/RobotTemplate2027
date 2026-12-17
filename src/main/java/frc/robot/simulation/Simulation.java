package frc.robot.simulation;

import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.FieldConstants;
import frc.robot.Constants.RobotConstants;
import frc.robot.Constants.SimulationConstants;
import org.dyn4j.collision.AxisAlignedBounds;
import org.dyn4j.world.World;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

public class Simulation {
  public static final World<FieldBody> world = new World<>();
  public static final Field2d field = new Field2d();

  public static void init() {
    world.setBounds(new AxisAlignedBounds(FieldConstants.kFieldLength.in(Meters), FieldConstants.kFieldWidth.in(Meters)));
    world.setGravity(0, 0);
  }

  public static void update() {
    double dt = RobotConstants.kRobotPeriod.in(Seconds) / SimulationConstants.kSubsteps;
    for (int step = 0; step < SimulationConstants.kSubsteps; step++) {
      for (FieldBody body : world.getBodies()) {
        body.update(dt);
      }
      world.step(1, dt);
    }

    for (FieldBody body : world.getBodies()) {
      body.render(field);
    }

    Telemetry.log("Simulation/Field", field);
  }
}
