// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import frc.robot.Constants.RobotConstants;
import frc.robot.simulation.Simulation;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;
import org.wpilib.framework.RobotBase;

public class Robot extends LoggedOpModeRobot {
  public final RobotContainer container;

  public Robot() {
    if (RobotBase.isReal()) Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs/"));
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();

    container = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    if (RobotBase.isSimulation()) {
      Simulation.update(RobotConstants.kRobotPeriod.in(Seconds));
    }
    Scheduler.getDefault().run();
  }
}
