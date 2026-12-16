package frc.robot.simulation;

import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Vector2;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.util.Color;

import frc.robot.Constants.RenderMode;

public class FieldBody extends Body {
	private String name;
	private Color color;
	private RenderMode renderMode;

	public FieldBody(String name,Color color,RenderMode renderMode) {
		super();
		this.name = name;
		this.color = color;
		this.renderMode = renderMode;
	}

	public void setName(String name) {
		this.name = name;
	}

	public void setColor(Color color) {
		this.color = color;
	}

	public void setRenderMode(RenderMode renderMode) {
		this.renderMode = renderMode;
	}

	public String getName() {
		return this.name;
	}

	public Color getColor() {
		return this.color;
	}

	public RenderMode getRenderMode() {
		return this.renderMode;
	}

	public Pose2d getPose() {
		Vector2 worldCenter = super.getWorldCenter();
		return new Pose2d(worldCenter.x, worldCenter.y, null);
	}

	public void render(Field2d field) {

	}

	private void renderRobotMain(Field2d field) {
		field.getRobotObject().setPose(null);
	}
}
