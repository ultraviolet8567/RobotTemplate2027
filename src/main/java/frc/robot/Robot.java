// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Scheduler;

public class Robot extends LoggedOpModeRobot {
  public final RobotContainer container;

  public Robot() {
    if (isReal()) Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs/"));
    Logger.addDataReceiver(new NT4Publisher());
    Logger.start();

    container = new RobotContainer();
  }

  @Override
  public void robotPeriodic() {
    Scheduler.getDefault().run();
  }

  @Override
  public void simulationPeriodic() {
    container.simulationPeriodic();
  }
}
