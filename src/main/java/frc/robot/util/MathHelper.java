package frc.robot.util;

import static org.wpilib.units.Units.MetersPerSecond;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.MathUtil;
import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.LinearVelocity;

public class MathHelper {
  public static Rotation2d minDist180(Rotation2d rot1, Rotation2d rot2) {
    double mod1 = MathUtil.inputModulus(rot1.getRadians(), -Math.PI / 2, Math.PI / 2);
    double mod2 = MathUtil.inputModulus(rot2.getRadians(), -Math.PI / 2, Math.PI / 2);

    double diff = mod1 - mod2;

    if (diff > Math.PI / 2) diff = -Math.PI + diff;
    if (diff < -Math.PI / 2) diff = diff + Math.PI;
    return new Rotation2d(Math.clamp(diff, -Math.PI / 2, Math.PI / 2));
  }

  public static Rotation2d minDist360(Rotation2d rot1, Rotation2d rot2) {
    double mod1 = MathUtil.inputModulus(rot1.getRadians(), -Math.PI, Math.PI);
    double mod2 = MathUtil.inputModulus(rot2.getRadians(), -Math.PI, Math.PI);

    double diff = mod1 - mod2;

    if (diff > Math.PI) diff = -2 * Math.PI + diff;
    if (diff < -Math.PI) diff = diff + 2 * Math.PI;
    return new Rotation2d(Math.clamp(diff, -Math.PI, Math.PI));
  }

  public static double moveToward(double from, double to, double rate) {
    if (Math.abs(to - from) < rate) {
      return to;
    } else if (from < to) {
      return from + rate;
    } else if (from > to) {
      return from - rate;
    }
    return from;
  }

  public static <U extends Unit, M extends Measure<U>> M moveToward(M from, M to, M rate) {
    U unit = rate.unit();
    @SuppressWarnings("unchecked")
    M result = (M) unit.of(moveToward(from.in(unit), to.in(unit), rate.in(unit)));
    return result;
  }

  public static double length(double x, double y) {
    return Math.sqrt(x * x + y * y);
  }

  public static LinearVelocity chassisVelocity(ChassisVelocities velocities) {
    return MetersPerSecond.of(length(velocities.vx, velocities.vy));
  }

  public static <U extends Unit, M extends Measure<U>> M abs(M value) {
    U unit = value.unit();
    @SuppressWarnings("unchecked")
    M result = (M) unit.of(Math.abs(value.in(unit)));
    return result;
  }

  public static <U extends Unit, M extends Measure<U>> M clamp(M value, M low, M high) {
    U unit = value.unit();
    @SuppressWarnings("unchecked")
    M result = (M) unit.of(Math.clamp(value.in(unit), low.in(unit), high.in(unit)));
    return result;
  }

  public static boolean atAngle(Rotation2d value, Rotation2d target, Angle tolerance) {
    return abs(minDist360(value, target).getMeasure()).compareTo(tolerance) < 0;
  }

  public static LinearVelocity maxWheelSpeed(SwerveModuleVelocity[] velocities) {
    double max = 0;
    for (var module : velocities) {
      max = Math.max(max, Math.abs(module.velocity));
    }
    return MetersPerSecond.of(max);
  }
}
