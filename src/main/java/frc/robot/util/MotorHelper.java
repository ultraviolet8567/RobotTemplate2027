package frc.robot.util;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.KilogramSquareMeters;
import static org.wpilib.units.Units.NewtonMeters;
import static org.wpilib.units.Units.Ohms;

import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.system.Models;
import org.wpilib.simulation.DCMotorSim;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.MomentOfInertia;
import org.wpilib.units.measure.Torque;
import org.wpilib.units.measure.Voltage;

public class MotorHelper {
  public static LinearSystem<N2, N1, N2> getLinearSystem(DCMotor motor, double gearing, MomentOfInertia momentInertia) {
    return Models.singleJointedArmFromPhysicalConstants(motor, momentInertia.in(KilogramSquareMeters), gearing);
  }

  public static DCMotorSim getMotorSim(DCMotor motor, double gearing, MomentOfInertia momentInertia) {
    return new DCMotorSim(getLinearSystem(motor, gearing, momentInertia), motor);
  }

  public static Current getLoadCurrent(DCMotorSim plant, Torque torque) {
    DCMotor simMotor = plant.getGearbox().withReduction(plant.getGearing());
    double motorCurrent = simMotor.getCurrent(torque.in(NewtonMeters));

    return Amps.of(motorCurrent);
  }

  public static Voltage getLoadVoltage(DCMotorSim plant, Current current) {
    return current.times(Ohms.of(plant.getGearbox().R));
  }
}
