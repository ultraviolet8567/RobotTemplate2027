package frc.robot.simulation;

import frc.robot.Constants.RenderMode;
import frc.robot.util.SimulationHelper;
import org.dyn4j.dynamics.Body;
import org.dyn4j.geometry.Rotation;
import org.dyn4j.geometry.Transform;
import org.dyn4j.geometry.Vector2;
import org.dyn4j.world.World;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.smartdashboard.FieldObject2d;

public class FieldBody extends Body {
  private String name;
  private RenderMode renderMode;

  public FieldBody(String name, RenderMode renderMode) {
    super();
    this.name = name;
    this.renderMode = renderMode;
  }

  public FieldBody(FieldBody body) {
    super();
    this.name = body.name;
    this.renderMode = body.renderMode;
  }

  public void update(double dt) {}

  public void setName(String name) {
    this.name = name;
  }

  public void setRenderMode(RenderMode renderMode) {
    this.renderMode = renderMode;
  }

  public void setPose(Pose2d pose) {
    setTransform(SimulationHelper.poseToTransform(pose));
  }

  public String getName() {
    return this.name;
  }

  public RenderMode getRenderMode() {
    return this.renderMode;
  }

  public Pose2d getPose() {
    Transform transform = getTransform();
    return new Pose2d(
        transform.getTranslationX(), transform.getTranslationY(), new Rotation2d(transform.getRotationAngle()));
  }

  public void render(Field2d field) {
    switch (renderMode) {
      case ROBOT_MAIN:
        renderRobotMain(field);
        break;
      case ROBOT:
        renderRobot(field);
        break;
      case WIREFRAME:
        renderRobot(field);
        break;
      default:
        break;
    }
  }

  private void renderRobotMain(Field2d field) {
    FieldObject2d object = field.getRobotObject();
    renderRobot(object);
  }

  private void renderRobot(Field2d field) {
    FieldObject2d object = field.getObject(this.name);
    renderRobot(object);
  }

  private void renderWireframe(Field2d field) {}

  private void renderRobot(FieldObject2d object) {
    object.setPose(SimulationHelper.transformToPose(getTransform()));
  }

  public void addTo(World<FieldBody> world) {
    world.addBody(this);
  }

  public void addTo(World<FieldBody> world, Transform transform) {
    setTransform(transform);
    world.addBody(this);
  }

  public void addTo(World<FieldBody> world, Vector2 position, Rotation rotation) {
    Transform transform = new Transform();
    transform.setTranslation(position);
    transform.setRotation(rotation);
    addTo(world, transform);
  }

  public FieldBody copy() {
    return new FieldBody(this);
  }
}
