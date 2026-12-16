package frc.robot.simulation;

import org.dyn4j.world.World;
import org.wpilib.smartdashboard.Field2d;

public class Simulation {
	private final World<FieldBody> world;
	private final Field2d field;

	public Simulation() {
		world = new World<>();
		field = new Field2d();
	}
}
