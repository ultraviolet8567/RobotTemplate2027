package frc.robot.opmodes;

import com.pathplanner.lib.commands.PathPlannerAuto;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.opmode.PeriodicOpMode;

public class AutoMode extends PeriodicOpMode {
    public PathPlannerAuto path;

    @Override
    public void start() {
        if (path == null) {
            return;
        }
        CommandScheduler.getInstance().schedule(path);
    }
}
