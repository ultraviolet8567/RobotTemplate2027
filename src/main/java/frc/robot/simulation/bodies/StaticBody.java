package frc.robot.simulation.bodies;

import org.dyn4j.geometry.Convex;
import org.dyn4j.geometry.Mass;
import org.dyn4j.geometry.MassType;

public class StaticBody extends ConvexBody {
  public StaticBody(String name, Convex shape) {
    super(name, shape, new Mass());
    setMassType(MassType.INFINITE);
  }
}
