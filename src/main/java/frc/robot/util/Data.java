package frc.robot.util;

import org.wpilib.units.measure.Distance;

public class Data {
    public static record Gains(double P, double I, double D) {}

    public static record SwerveModuleGains(Gains turn, Gains drive, double driveV, Gains lock) {}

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

            this.distancePerRotation = wheelDiameter.times(driveRatio * Math.PI);
        }
    }
}
