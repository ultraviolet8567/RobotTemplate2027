package frc.robot.opmodes.autos.testgroup2;

import com.pathplanner.lib.commands.PathPlannerAuto;
import frc.robot.opmodes.AutoMode;
import org.wpilib.opmode.Autonomous;

@Autonomous(group = "Test Group 2", name = "Test Auto 2")
public class TestAuto2 extends AutoMode {
    public TestAuto2() {
        super.path = new PathPlannerAuto("test_auto_2");
    }
}
