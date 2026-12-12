package frc.robot.commands;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.driverstation.GenericHID.RumbleType;

public class Rumble implements CustomCommand {
    private final CommandXboxController controller;
    private final RumbleType type;
    private final double strength;

    public Rumble(CommandXboxController controller, RumbleType type, double strength) {
        this.controller = controller;
        this.type = type;
        this.strength = strength;
    }

    @Override
    public void execute() {
        controller.getHID().setRumble(type, strength);
    }

    @Override
    public void end() {
        controller.getHID().setRumble(type, 0);
    }

    @Override
    public Command getCommand(String name) {
        return Command.noRequirements(coroutine -> execute()).whenExited(this::end).named(name);
    }
}
