package frc.robot.commands;

import org.wpilib.command2.Command;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;

public class Rumble extends Command {
    private final CommandXboxController controller;
    private final RumbleType type;
    private final double strength;

    public Rumble(CommandXboxController controller, RumbleType type, double strength) {
        this.controller = controller;
        this.type = type;
        this.strength = strength;
    }

    @Override
    public void initialize() {
        controller.getHID().setRumble(type, strength);
    }

    @Override
    public void end(boolean interrupted) {
        controller.getHID().setRumble(type, 0);
    }
}
