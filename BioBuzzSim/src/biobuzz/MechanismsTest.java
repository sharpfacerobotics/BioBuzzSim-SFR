package biobuzz;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.robot.*;
import org.junit.Test;

import java.util.Properties;
import static org.junit.Assert.*;

public class MechanismsTest {
    static Scenario scenario(String... pairs) {
        Properties p = new Properties();
        for (int i = 0; i < pairs.length; i += 2) p.setProperty("biobuzz." + pairs[i], pairs[i + 1]);
        return new Scenario(p);
    }

    // Deterministic FTCodeSim device order. Tests can hold the flywheel at a known release speed.
    static void stepRollers(Rig rig) {
        rig.intake.update(.01);
        rig.trigger.update(.01);
        rig.update(.01);
    }

    @Test public void fourThenFourAndNoPhantomFifth() {
        Scenario s = scenario("supply", "bench", "feedSeconds", "0.7");
        PollenFlow f = new PollenFlow(s, new PollenField(s.supply), 0);
        int edges = 0;
        for (int i = 1; i <= 1500; i++) {
            boolean was = f.queueBlocked();
            f.step(.001, PollenField.SOURCES.length, 1, 0, 0);
            if (!was && f.queueBlocked()) edges++;
            assertEquals(i / 375, f.count);
        }
        assertEquals(4, edges);
        for (int i = 1; i <= 900; i++) {
            boolean exit = f.step(.001, -1, 1, 2380, 1350);
            assertEquals(i <= 700 && i % 175 == 0, exit);
            if (exit) assertTrue(f.exitBlocked());
        }
        assertEquals(4, f.exited);
        assertEquals(0, f.count);
        assertEquals(0, f.coldFeeds);
        assertFalse(f.exitBlocked());
    }

    @Test public void continuousFeedPreservesTheMeasuredBurstAndHandlesSimultaneousBeams() {
        Scenario s = scenario("supply", "BENCH", "burst", "3");
        PollenFlow f = new PollenFlow(s, new PollenField(s.supply), 4);
        int[] times = {175, 342, 742, 1042, 1217, 1384};
        for (int ms = 1; ms <= 1600; ms++) {
            int source = f.collected < 2 ? PollenField.SOURCES.length : -1;
            if (f.step(.001, source, 1, 2380, 1400)) assertEquals(times[f.exited-1], ms);
        }
        assertEquals(6, f.exited);
        assertEquals(0, f.count);

        // Both beams can trip in the same update when transport rates match.
        s = scenario("pickupSeconds", "0.8", "feedSeconds", "0.8");
        f = new PollenFlow(s, new PollenField(s.supply), 2);
        for (int i = 0; i < 20; i++) f.step(.01, 0, 1, 2380, 1400);
        assertTrue(f.exitBlocked() && f.queueBlocked());
        assertEquals(2, f.count);
        assertEquals(1, f.exited);
        assertEquals(1, f.collected);
    }

    @Test public void practiceCadenceAndReload() {
        assertEquals(3, scenario().feed.burst);
        double[] spans = {.7000, .7017, .8667, 1.0000, 1.1016};
        for (int burst = 1; burst <= spans.length; burst++) {
            Scenario s = scenario("burst", Integer.toString(burst), "supply", "BENCH");
            assertEquals(.175 + spans[burst - 1], s.feed.seconds, 1e-6);
            PollenFlow f = new PollenFlow(s, new PollenField(s.supply), 4);
            int edges = 0;
            for (int ms = 1; ms <= 1400; ms++) {
                boolean was = f.exitBlocked();
                boolean exited = f.step(.001, -1, 0, 2380, 1350);
                if (f.exitBlocked() && !was) edges++;
                if (burst == 3) assertEquals(ms == 175 || ms == 342 || ms == 742 || ms == 1042, exited);
            }
            assertEquals(4, edges);
            for (int i = 0; i < 375; i++) f.step(.001, PollenField.SOURCES.length, 1, 0, 0);
            for (int i = 1; i <= 175; i++) assertEquals(i == 175, f.step(.001, -1, 0, 2380, 1350));
            assertEquals(5, f.exited);
        }
    }

    @Test public void reversePauseAndDisconnectedSensors() {
        Scenario s = scenario("beams", "missing");
        PollenFlow f = new PollenFlow(s, new PollenField(s.supply), 2);
        for (int i = 0; i < 10; i++) f.step(.01, -1, 0, 2380, 0);
        for (int i = 0; i < 50; i++) f.step(.01, -1, 0, 0, 0);
        assertEquals(2, f.count);
        for (int i = 0; i < 8; i++) f.step(.01, -1, 0, 2380, 0);
        assertEquals(1, f.coldFeeds);
        assertFalse(f.exitBlocked());
        for (int i = 0; i < 80; i++) f.step(.01, -1, -1, -2800, 0);
        assertEquals(0, f.count);
        assertEquals(1, f.ejected);
        assertEquals(1, f.exited);
        assertFalse(f.queueBlocked());
    }

    @Test public void flowersNeedContactDeploymentAndStockOnBothAlliances() {
        PollenField field = new PollenField(Scenario.Supply.FIELD);
        double[][] poses = {{50.288,130.855,90}, {128.579,95.46,0}, {91.212,10.645,270},
                {12.921,46.04,180}, {7.492,13.908,270}, {134.008,127.592,90}};
        for (int i = 0; i < poses.length; i++) {
            double[] p = poses[i];
            MotionVector pose = new MotionVector(p[0],p[1],Math.toRadians(p[2]));
            if (i < 4) assertEquals(-1, field.contact(pose, false));
            assertEquals(-1, field.contact(pose.withHeading(pose.theta + Math.PI), true));
            for (int j = 0; j < 4; j++) {
                assertEquals(i, field.contact(pose, true));
                field.take(i);
            }
            assertEquals(-1, field.contact(pose, true));
        }
        assertEquals(-1, new PollenField(Scenario.Supply.FIELD).contact(new MotionVector(70,70), true));
    }

    @Test public void realTurretHomesFromOffsetAndIgnoresIntakeShaft() {
        Rig rig = new Rig(scenario("turretStart", "2"));
        RobotHardware hw = new RobotHardware();
        hw.init(rig.map);
        Turret turret = new Turret(hw.turretServo, hw.turretServo2, hw.turretEncoder, hw.turretHallEffect);
        hw.intakeMotor.setPower(1);
        int initial = hw.turretEncoder.getCurrentPosition();
        rig.intake.update(1);
        assertEquals(initial, hw.turretEncoder.getCurrentPosition());
        assertFalse(hw.turretHallEffect.isPressed());
        for (int i = 0; i < 400 && !hw.turretHallEffect.isPressed(); i++) {
            turret.updateTurret();
            rig.update(.01);
        }
        assertTrue(hw.turretHallEffect.isPressed());
        turret.updateTurret();
        assertEquals("AIMING", turret.getTurretState().name());
        assertEquals(0, turret.getCurrPos(), 0.01);
        hw.turretServo.setPower(1);
        hw.turretServo2.setPower(1);
        double travel = (RobotConfig.MAX_TURRET_TICKS - RobotConfig.MIN_TURRET_TICKS)
                / (TurretAxis.TICKS_PER_DEG * rig.scenario.turretMax);
        double reversal = (rig.scenario.turretDelayMs + 2 * rig.scenario.turretResponseMs) / 1000;
        int steps = (int) Math.ceil((travel + reversal) / .01) + 1;
        for (int i = 0; i < steps; i++) rig.update(.01);
        assertEquals(-RobotConfig.MAX_TURRET_TICKS, hw.turretEncoder.getCurrentPosition(), 1);
        hw.turretServo.setPower(-1);
        hw.turretServo2.setPower(-1);
        for (int i = 0; i < steps; i++) rig.update(.01);
        assertEquals(-RobotConfig.MIN_TURRET_TICKS, hw.turretEncoder.getCurrentPosition(), 1);
    }

    @Test public void flywheelEncoderMeasuresInStepsButTheWheelSpinsContinuously() {
        MechanismMotor.Flywheel motor = new Rig(scenario()).flywheel;
        motor.speed = 1489;
        assertEquals(1480, motor.getVelocity(), 0);
        double launch = motor.launchSpeed();
        motor.speed = 1491;
        assertEquals(1500, motor.getVelocity(), 0);
        assertEquals(launch * 1491 / 1489, motor.launchSpeed(), 1e-9);
        motor.speed = 1511;
        assertEquals(1520, motor.getVelocity(), 0);
        motor.speed = -1511;
        assertEquals(-1520, motor.getVelocity(), 0);
        motor = new Rig(scenario("flywheelStepTicksPerSec", "0")).flywheel;
        motor.speed = 1491.25;
        assertEquals(1491.25, motor.getVelocity(), 0);
    }

    @Test public void realLauncherAndTriggerReachReadinessAndRecover() {
        Rig rig = new Rig(scenario("preload", "4"));
        RobotHardware hw = new RobotHardware();
        hw.init(rig.map);
        PollenLauncher launcher = new PollenLauncher(hw.launchMotorPollen, hw.voltageSensor);
        Trigger trigger = new Trigger(hw.triggerMotor);
        for (int i = 0; i < 280; i++) {
            launcher.setLauncher(1400);
            rig.flywheel.update(.01);
            rig.update(.01);
        }
        assertTrue(launcher.goodShooterConfig());
        assertFalse(trigger.fire(true, false));
        assertFalse(trigger.fire(false, true));
        assertTrue(trigger.fire(true, true));
        double before = rig.flywheel.speed;
        for (int i = 0; i < 18; i++) stepRollers(rig);
        assertEquals(4, rig.flow.count);
        for (int i = 0; i < 5; i++) stepRollers(rig);
        assertEquals(before * 40 / 3000, before - rig.flywheel.speed, .01);
        assertEquals(0, hw.launchMotorPollen.getVelocity() % 20, 0);
        assertEquals(3, rig.flow.count);
        trigger.stopFiring();
        for (int i = 0; i < 50; i++) {
            launcher.setLauncher(1400);
            rig.flywheel.update(.01);
            stepRollers(rig);
        }
        assertTrue(launcher.goodShooterConfig());
        assertEquals(0, rig.trigger.getVelocity(), 0);
        assertEquals(3, rig.flow.count);
        rig.map.reset();
        assertEquals(0, rig.flywheel.getVelocity(), 0);
        assertEquals(0, rig.trigger.getVelocity(), 0);
        assertEquals(4, rig.flow.count);
    }

    @Test public void realStorageReadsPlannedBeamsAndDrivesLights() throws Exception {
        Rig rig = new Rig(scenario());
        RobotHardware hw = new RobotHardware();
        hw.init(rig.map);
        Storage storage = new Storage(hw, new Lights(hw.light));
        Intake intake = new Intake(hw.intakeMotor, hw.flowerRampServoLeft, hw.flowerRampServoRight);
        intake.lowerRamp();
        intake.setIntakePower(1);
        rig.drive.setPosition(new MotionVector(50.288, 130.855, Math.PI / 2));
        for (int i = 0; i < 60; i++) rig.update(.01);
        assertTrue(rig.ramp < 1);
        assertEquals(0, rig.flow.count);
        // Storage uses SDK ElapsedTime. Keep the beam test on a real clock.
        long deadline = System.nanoTime() + 4_000_000_000L;
        while (storage.getAmt() < 4 && System.nanoTime() < deadline) {
            rig.map.update();
            storage.readBeamBreaks();
            Thread.sleep(5);
        }
        assertEquals(4, storage.getAmt());
        assertEquals(4, rig.flow.count);
        assertEquals(Lights.LightColor.RED.position, rig.lightPosition, .001);
        hw.triggerMotor.setVelocity(2380);
        deadline = System.nanoTime() + 2_000_000_000L;
        while (storage.getAmt() > 0 && System.nanoTime() < deadline) {
            rig.map.update();
            storage.readBeamBreaks();
            Thread.sleep(5);
        }
        assertEquals(0, storage.getAmt());
        assertEquals(4, rig.flow.exited);
        assertEquals(Lights.LightColor.VIOLET.position, rig.lightPosition, .001);
    }

    @Test public void syntheticTagsReachRealHiveVision() {
        for (String side : new String[]{"PARK","GARDEN"}) {
            Rig rig = new Rig(scenario("vision", side));
            RobotHardware hw = new RobotHardware();
            hw.init(rig.map);
            HiveVision vision = new HiveVision(hw);
            hw.limelight.start();
            for (RobotConfig.AllianceColor color : RobotConfig.AllianceColor.values()) {
                vision.updateRead(color);
                assertEquals(side, vision.getHiveTipState(color).name());
            }
            hw.limelight.stop();
            assertNull(hw.limelight.getLatestResult());
        }
    }
}
