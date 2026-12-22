package biobuzz;

import java.util.Properties;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.robot.*;
import static org.junit.Assert.*;

public class SmokeTest {
    @Test public void actualHardwareMap() {
        Rig rig = new Rig(new Scenario(new Properties()));
        assertFalse(rig.liveConfig().autoConfigureAscope);
        RobotHardware hw = new RobotHardware();
        hw.init(rig.map);
        assertSame(hw.intakeMotor, hw.turretEncoder);
        assertSame(rig.battery, hw.voltageSensor);
        assertTrue(hw.turretHallEffect.isPressed());
        hw.triggerMotor.setVelocity(2380);
        rig.map.update();
        rig.trigger.update(.01);
        assertTrue(hw.triggerMotor.getVelocity() > 0 && hw.triggerMotor.getVelocity() < 2380);
        rig.trigger.update(.5);
        assertEquals(2380, hw.triggerMotor.getVelocity(), 0.01);
        assertTrue(hw.exitPollenBeam.getState());
        assertTrue(hw.intakeQueueBeam.getState());
        // BeamBreakTest reads this channel directly from hardwareMap.
        com.qualcomm.robotcore.hardware.DigitalChannel mouth = rig.map.get(
                com.qualcomm.robotcore.hardware.DigitalChannel.class, RobotConfig.INTAKE_MOUTH_BEAM);
        assertTrue(mouth.getState());
        rig.flow.step(.02, 0, 1, 0, 0);
        assertFalse(mouth.getState());
        assertTrue(hw.intakeQueueBeam.getState());
    }
}
