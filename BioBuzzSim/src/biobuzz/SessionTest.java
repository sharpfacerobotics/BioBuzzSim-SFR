package biobuzz;

import org.codeblooded.ftcodesim.hardware.devices.SimTelemetry;
import org.codeblooded.ftcodesim.simulator.OpModeRegister;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.auto.ParallelAutoInsideBlue;
import org.firstinspires.ftc.teamcode.robot.DataStorage;
import org.junit.Test;

import static org.junit.Assert.*;

public class SessionTest {
    @Test public void driverStationDiscoveryAndStopRequest() throws Exception {
        Live.enableDiscovery();
        OpModeRegister registry = new OpModeRegister();
        OpMode auto = registry.getOpMode(registry.toPacket(ParallelAutoInsideBlue.class));
        assertTrue(auto instanceof ParallelAutoInsideBlue);
        Rig rig = new Rig(MechanismsTest.scenario("vision", "missing"));
        Session session = new Session(rig);
        boolean[] stopped = {false};
        init(auto, rig);
        session.attach(auto, () -> stopped[0] = true);
        assertEquals(4, rig.flow.count);
        assertEquals(4, rig.signals.storage.getAmt());
        assertNotNull(rig.signals.turret);
        assertNotNull(rig.signals.launcher);
        auto.start();
        auto.loop();
        assertNull(rig.vision.camera.getLatestResult());
        auto.requestOpModeStop();
        assertTrue(stopped[0]);
        auto.stop();
        rig.map.reset();
    }

    @Test public void teleOpDrivesRealIntakeAndTrigger() throws Exception {
        org.junit.Assume.assumeFalse(Boolean.getBoolean("biobuzz.autoOnly"));
        Live.enableDiscovery();
        Class<? extends OpMode> type = Class.forName("org.firstinspires.ftc.teamcode.teleop.CompTeleopBlue")
                .asSubclass(OpMode.class);
        OpModeRegister registry = new OpModeRegister();
        OpMode tele = registry.getOpMode(registry.toPacket(type));
        Rig rig = new Rig(MechanismsTest.scenario("supply", "bench"));
        new DataStorage().clearPoseStoragePose();
        init(tele, rig);
        new Session(rig).attach(tele, () -> {});
        tele.start();
        assertEquals(0, rig.flow.count);
        tele.gamepad1.right_trigger = 1;
        tele.loop();
        assertEquals(1, rig.intake.getPower(), .001);
        for (int i = 0; i < 160; i++) MechanismsTest.stepRollers(rig);
        assertEquals(4, rig.flow.count);
        tele.gamepad1.right_trigger = 0;
        tele.gamepad2.y = true;
        tele.loop();
        rig.trigger.update(.01);
        assertTrue(rig.trigger.getVelocity() > 0);
        for (int i = 0; i < 110; i++) MechanismsTest.stepRollers(rig);
        assertEquals(4, rig.flow.exited);
        tele.stop();
        rig.map.reset();
    }

    @Test public void onlyTheNextTeleOpInheritsRemainingPiecesAndField() throws Exception {
        org.junit.Assume.assumeFalse(Boolean.getBoolean("biobuzz.autoOnly"));
        Rig rig = new Rig(MechanismsTest.scenario());
        Session session = new Session(rig);
        OpMode auto = new ParallelAutoInsideBlue();
        init(auto, rig);
        session.attach(auto, () -> {});
        // Leave three pieces inside and one flower partly depleted.
        rig.flow.field.take(0);
        for (int i = 0; i < 18; i++) rig.flow.step(.01, -1, 0, 2380, 1350);
        assertEquals(3, rig.flow.count);
        auto.stop();
        rig.map.reset();
        Class<? extends OpMode> type = Class.forName("org.firstinspires.ftc.teamcode.teleop.CompTeleopBlue")
                .asSubclass(OpMode.class);
        for (int i = 0; i < 2; i++) {
            OpMode tele = type.getDeclaredConstructor().newInstance();
            init(tele, rig);
            session.attach(tele, () -> {});
            assertEquals(i == 0 ? 3 : 0, rig.flow.count);
            assertEquals(i == 0 ? 3 : 4, rig.flow.field.remaining[0]);
            assertFalse(rig.flow.exitBlocked());
            tele.stop();
            rig.map.reset();
        }
    }

    private static void init(OpMode op, Rig rig) {
        op.hardwareMap = rig.map;
        op.telemetry = new SimTelemetry();
        op.gamepad1 = new Gamepad();
        op.gamepad2 = new Gamepad();
        op.init();
    }
}
