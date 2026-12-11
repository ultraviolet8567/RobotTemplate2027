package frc.robot.commands;

import java.util.function.Consumer;

import org.wpilib.command3.Coroutine;

public interface Command {
    public default void init() {}
    public default void execute() {}
    public default void end() {}

    public default Consumer<Coroutine> getCoroutine() {
        return coroutine -> {
            init();
            execute();
            end();
        };
    }
}
