package frc.robot.opmodes.autos.testgroup1;

import com.pathplanner.lib.commands.PathPlannerAuto;
import frc.robot.opmodes.AutoMode;
import org.wpilib.opmode.Autonomous;

@Autonomous(group = "Test Group 1", name = "Test Auto 1")
public class TestAuto1 extends AutoMode {
    public TestAuto1() {
        super.path = new PathPlannerAuto("test_auto_1");
    }
}
