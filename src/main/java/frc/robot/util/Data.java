package frc.robot.util;

import com.pathplanner.lib.config.PIDConstants;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;

public class Data {
    public static record ChassisSpeeds(
            LinearVelocity driveSpeed, LinearVelocity driveSpeedSlow, AngularVelocity turnSpeed, AngularVelocity turnSpeedSlow) {}

    public static record SwerveModuleGains(PIDConstants turn, PIDConstants drive, double driveV, PIDConstants lock) {}

    public static class SwerveModulePreset {
        public final String name;
        public final int drivePort, turnPort, encoderPort;
        public final Distance wheelDiameter, distancePerRotation;
        public final double driveRatio, turnRatio, encoderOffset;
        public final boolean driveInverted, turnInverted;

        public SwerveModulePreset(
                String name,
                int drivePort,
                int turnPort,
                double driveRatio,
                double turnRatio,
                Distance wheelDiameter,
                boolean driveInverted,
                boolean turnInverted,
                int encoderPort,
                double encoderOffset) {

            this.name = name;

            this.drivePort = drivePort;
            this.turnPort = turnPort;

            this.driveRatio = driveRatio;
            this.turnRatio = turnRatio;
            this.wheelDiameter = wheelDiameter;

            this.driveInverted = driveInverted;
            this.turnInverted = turnInverted;

            this.encoderPort = encoderPort;
            this.encoderOffset = encoderOffset;

            this.distancePerRotation = wheelDiameter.times(Math.PI);
        }
    }
}
