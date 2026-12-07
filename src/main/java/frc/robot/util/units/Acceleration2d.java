package frc.robot.util.units;

import static org.wpilib.units.Units.MetersPerSecondPerSecond;

import java.util.Objects;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.LinearAcceleration;

public class Acceleration2d {
    public static final Acceleration2d ZERO = new Acceleration2d();

    private Translation2d base;

    public Acceleration2d() {
        base = new Translation2d();
    }

    public Acceleration2d(LinearAcceleration x, LinearAcceleration y) {
        base = new Translation2d(x.in(MetersPerSecondPerSecond), y.in(MetersPerSecondPerSecond));
    }

    private Acceleration2d(Translation2d base) {
        this.base = base;
    }

    public LinearAcceleration getAccel() {
        return MetersPerSecondPerSecond.of(base.getNorm());
    }

    public Rotation2d getAngle() {
        return base.getAngle().get();
    }

    public LinearAcceleration getX() {
        return MetersPerSecondPerSecond.of(base.getX());
    }

    public LinearAcceleration getY() {
        return MetersPerSecondPerSecond.of(base.getY());
    }

    public Acceleration2d plus(Acceleration2d other) {
        return new Acceleration2d(base.plus(other.base));
    }

    public Acceleration2d minus(Acceleration2d other) {
        return new Acceleration2d(base.minus(other.base));
    }

    public Acceleration2d unaryMinus(Acceleration2d other) {
        return new Acceleration2d(base.unaryMinus());
    }

    public Acceleration2d times(double scalar) {
        return new Acceleration2d(base.times(scalar));
    }

    public Acceleration2d div(double scalar) {
        return new Acceleration2d(base.div(scalar));
    }

    public Acceleration2d rotateBy(Rotation2d angle) {
        return new Acceleration2d(base.rotateBy(angle));
    }

    @Override
    public String toString() {
        return String.format("Acceleration2d(X: %.2f m/s^2, Y: %.2f m/s^2)", getX(), getY());
    }

    @Override
    public boolean equals(Object obj) {
        if (!(obj instanceof Acceleration2d)) return false;

        Acceleration2d other = (Acceleration2d) obj;
        return base.equals(other.base);
    }

    @Override
    public int hashCode() {
        return Objects.hash(base);
    }
}
