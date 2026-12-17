package frc.robot.simulation.bodies;

import frc.robot.Constants.RenderMode;
import frc.robot.simulation.FieldBody;
import org.dyn4j.geometry.Convex;
import org.dyn4j.geometry.Mass;

public class ConvexBody extends FieldBody {
  public ConvexBody(String name, Convex shape, Mass mass) {
    super(name, RenderMode.WIREFRAME);
    addFixture(shape);
    setMass(mass);
  }
}
