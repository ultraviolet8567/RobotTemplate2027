package frc.robot.modules.gyros;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import frc.robot.util.geometry.Acceleration2d;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.geometry.Rotation2d;

public class GyroIOPigeon2 implements GyroIO {
  private final Pigeon2 pigeon;

  public GyroIOPigeon2(int port, CANPort can) {
    pigeon = new Pigeon2(port, new CANBus(can));
  }

  public void setHeading(Rotation2d heading) {
    pigeon.setYaw(heading.getDegrees());
  }

  public void resetHeading() {
    pigeon.setYaw(0);
  }

  public Rotation2d getHeading() {
    return pigeon.getRotation2d();
  }

  public Acceleration2d getAcceleration() {
    return new Acceleration2d(pigeon.getAccelerationX().getValue(), pigeon.getAccelerationY().getValue());
  }
}
