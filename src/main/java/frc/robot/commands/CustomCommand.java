package frc.robot.commands;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

public interface CustomCommand {
    public default void execute() {}

    public default void end() {}

    public default Command getCommand(Mechanism mech, String name) {
        return null;
    }

    public default Command getCommand(String name) {
        return null;
    }
}
