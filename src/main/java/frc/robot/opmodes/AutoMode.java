package frc.robot.opmodes;

import com.pathplanner.lib.commands.PathPlannerAuto;
import org.wpilib.opmode.PeriodicOpMode;

public class AutoMode extends PeriodicOpMode {
    public PathPlannerAuto path;

    @Override
    public void start() {
        if (path == null) {
            return;
        }
        // Scheduler.getDefault().schedule(path);
    }
}
