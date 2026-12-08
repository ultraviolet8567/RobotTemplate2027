// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.CommandScheduler;

public class Robot extends LoggedRobot {
    private final RobotContainer robotContainer;

    public Robot() {
        Logger.addDataReceiver(new WPILOGWriter("/home/systemcore/logs/"));
        Logger.addDataReceiver(new NT4Publisher());

        Logger.start();

        robotContainer = new RobotContainer();
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();
    }

    @Override
    public void autonomousInit() {
        robotContainer.swerve.setBrake();
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {
        robotContainer.swerve.setBrake();
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void disabledInit() {
        robotContainer.swerve.setCoast();
    }

    @Override
    public void disabledPeriodic() {}

    @Override
    public void utilityInit() {}

    @Override
    public void utilityPeriodic() {}

    @Override
    public void simulationInit() {}

    @Override
    public void simulationPeriodic() {}
}
