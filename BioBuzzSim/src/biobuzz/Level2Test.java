package biobuzz;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.robot.*;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;
import org.psilynx.psikit.core.wpi.math.Pose3d;

import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Properties;

import static biobuzz.MechanismsTest.scenario;
import static biobuzz.TurretAxis.TICKS_PER_DEG;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;
import static org.junit.Assert.*;

public class Level2Test {
    @Rule public TemporaryFolder temp = new TemporaryFolder();

    @Test public void canChooseTheViewerPerRunWithoutDisablingCamerasOrPhysics() throws Exception {
        Path file = temp.newFile().toPath();
        Files.write(file, "viewer=false\nphysics=BRIDGE\ncameraFrames=true\nfloorScatter=.75\n".getBytes("UTF-8"));
        Properties overrides = new Properties();
        Scenario off = Scenario.load(file, overrides);
        assertFalse(off.viewer);
        assertTrue(off.cameraFrames);
        assertTrue(PhysicsBridge.tuning(off, 7).contains("\"floorScatter\":0.75"));
        overrides.setProperty("biobuzz.viewer", "true");
        assertTrue(Scenario.load(file, overrides).viewer);
    }

    @Test public void tuningFileIsValidAndOneRunOverridesWin() throws Exception {
        Scenario.load(Paths.get("tuning.properties"), new Properties());
        Path file = temp.newFile().toPath();
        Files.write(file, "driveForward=71\nturretRate=700\nburst=2\n".getBytes("UTF-8"));
        Properties overrides = new Properties();
        overrides.setProperty("biobuzz.turretRate", "810");
        overrides.setProperty("biobuzz.feedSeconds", "0.9");
        Scenario s = Scenario.load(file, overrides);
        assertEquals(71, s.driveForward, 0);
        assertEquals(810, s.turretRate, 0);
        assertEquals(.9, s.feed.seconds, 1e-9);
        for (String bad : new String[]{"driveFoward=78", "driveForward=NaN", "driveForward=70 ips",
                "rampUpSeconds=0", "turretDelayMs=-1", "viewer=maybe", "floorScatter=-1"}) {
            Files.write(file, bad.getBytes("UTF-8"));
            try {
                Scenario.load(file, new Properties());
                fail("Invalid tuning accepted " + bad);
            } catch (IllegalArgumentException expected) {
                assertTrue(expected.getMessage().contains(bad.split("=")[0]));
            }
        }
    }

    @Test public void turretWaitsCoastsReversesAndStopsInDeadband() {
        TurretAxis axis = new TurretAxis(scenario());
        axis.step(.035, .2, .2);
        assertEquals(0, axis.ticks, 1e-9);
        axis.step(.4, .2, .2);
        double before = axis.ticks;
        assertEquals(157, axis.ticksPerSecond / TICKS_PER_DEG, 2);
        axis.step(.1, 0, 0);
        assertTrue(axis.ticks > before + 10 * TICKS_PER_DEG);
        assertTrue(axis.ticksPerSecond > 0);
        axis.step(.2, -.2, -.2);
        assertTrue(axis.ticksPerSecond < 0);
        axis.step(2, .01, .01);
        assertEquals(0, axis.ticksPerSecond, 1e-4);
    }

    @Test public void slippedEncoderCanReportReadyWhilePhysicalShotIsOff() {
        Rig r = new Rig(scenario("encoderSlipDegrees", "10", "slipAfterDegrees", "0"));
        RobotHardware hw = new RobotHardware();
        hw.init(r.map);
        Turret controller = new Turret(hw.turretServo, hw.turretServo2, hw.turretEncoder, hw.turretHallEffect);
        controller.updateTurret(); // Home on the actual shaft before the fault.
        r.update(.01);
        assertTrue(r.turret.hall());
        assertEquals(0, MechanismPoses.yaw(r), 1e-9);
        assertEquals(-10 * TICKS_PER_DEG, hw.turretEncoder.getCurrentPosition(), 1);
        double heading = ShooterConfig.currentRobotHeading;
        try {
            double[] v = ShooterConfig.pollenElementVelocity;
            ShooterConfig.currentRobotHeading = Math.toDegrees(Math.atan2(v[1], v[0])) - 10;
            controller.updateTurretVals();
            assertTrue(controller.goodTurretConfig());
            r.signals.turret = controller;
            r.signals.onExit(r);
            assertEquals(10, r.signals.lastExitError, .05);
            assertEquals(1, r.signals.exitsReadyButOff);
            r.map.reset();
            assertEquals(0, r.turret.slipDegrees, 0);
        } finally {
            ShooterConfig.currentRobotHeading = heading;
        }
    }

    @Test public void slipUsesTravelIncludingReversalsAndHappensOnlyOnce() {
        TurretAxis axis = new TurretAxis(scenario("turretRate", "100", "turretDelayMs", "0",
                "turretResponseMs", "0", "encoderSlipDegrees", "-11", "slipAfterDegrees", "25"));
        axis.step(.2, 1, 1);
        assertEquals(0, axis.slipDegrees, 0);
        axis.step(.2, -1, -1);
        assertTrue(axis.hall());
        assertEquals(-11, axis.encoderTicks() / TICKS_PER_DEG, .001);
        axis.step(.4, 1, 1);
        assertEquals(29, axis.encoderTicks() / TICKS_PER_DEG, .001);
    }

    @Test public void reversingRampBrakesBeforeChangingDirection() {
        Rig r = new Rig(scenario("rampDownSeconds", "1", "rampUpSeconds", "1"));
        r.left.setPosition(FLOWER_RAMP_LEFT_LOWERED_POS);
        r.right.setPosition(FLOWER_RAMP_RIGHT_LOWERED_POS);
        for (int i=0; i<6; i++) r.update(.05);
        double before = r.ramp;
        r.left.setPosition(FLOWER_RAMP_LEFT_RETRACTED_POS);
        r.update(.01);
        assertTrue(r.ramp > before);
        for (int i=0; i<30; i++) r.update(.05);
        assertEquals(0, r.ramp, 1e-9);
    }

    @Test public void independentRampStrokesRequireBothCommandsAndFullTravel() {
        Rig r = new Rig(scenario("rampDownSeconds", "1.2", "rampUpSeconds", "0.8"));
        r.left.setPosition(FLOWER_RAMP_LEFT_LOWERED_POS);
        r.update(.05);
        assertEquals(0, r.ramp, 0);
        r.right.setPosition(FLOWER_RAMP_RIGHT_LOWERED_POS);
        for (int i=0; i<12; i++) r.update(.05);
        assertEquals(.5, r.ramp, 1e-9);
        assertFalse(r.rampDown);
        for (int i=0; i<12; i++) r.update(.05);
        assertTrue(r.rampDown);
        r.left.setPosition(FLOWER_RAMP_LEFT_RETRACTED_POS);
        r.update(.05);
        assertFalse(r.rampDown);
        assertTrue(r.ramp > .95);
        for (int i=0; i<15; i++) r.update(.05);
        assertEquals(0, r.ramp, 1e-9);
    }

    private static void drivePower(Rig r, double fl, double fr, double bl, double br) {
        r.map.get(DcMotorEx.class, FRONT_LEFT_MOTOR_NAME).setPower(fl);
        r.map.get(DcMotorEx.class, FRONT_RIGHT_MOTOR_NAME).setPower(fr);
        r.map.get(DcMotorEx.class, BACK_LEFT_MOTOR_NAME).setPower(bl);
        r.map.get(DcMotorEx.class, BACK_RIGHT_MOTOR_NAME).setPower(br);
    }

    private static MotionVector driveFor(Rig r, int steps) {
        r.drive.setPosition(new MotionVector(70, 70, 0));
        for (int i = 0; i < steps; i++) {
            r.drive.update(.005);
            r.update(.005);
        }
        return r.drive.getVelocity().toRobotFrame(r.drive.getPosition().theta);
    }

    @Test public void greaterMassSlowsAccelerationForTheSameMotorEffort() {
        Rig normal = new Rig(scenario("volts", "12"));
        Rig heavy = new Rig(scenario("volts", "12", "robotMassKg", "22"));
        drivePower(normal, 1, 1, 1, 1);
        drivePower(heavy, 1, 1, 1, 1);
        assertTrue(driveFor(heavy, 20).x < .85 * driveFor(normal, 20).x);
    }

    @Test public void independentDriveTuningChangesActualMecanumMotion() {
        double original = Constants.foresightConfig.maxAchievableForwardVelocity.get();
        Rig r = new Rig(scenario("volts", "12"));
        drivePower(r, 1, 1, 1, 1);
        double forward = driveFor(r, 150).x;
        assertEquals(73, forward, 1);
        Rig slow = new Rig(scenario("volts", "12", "driveForward", "60", "driveAccel", "160"));
        drivePower(slow, 1, 1, 1, 1);
        assertTrue(driveFor(slow, 150).x < forward - 15);
        r.map.reset();
        drivePower(r, -1, 1, 1, -1);
        assertEquals(59, driveFor(r, 150).y, 1);
        r.map.reset();
        drivePower(r, -1, 1, -1, 1);
        assertEquals(271, Math.toDegrees(driveFor(r, 150).theta), 3);
        assertEquals(original, Constants.foresightConfig.maxAchievableForwardVelocity.get(), 0);
        assertEquals(12, r.map.getVoltage(), 0);
    }

    @Test public void loadedSupplySagsLimitsRegulatedRollerAndRecovers() {
        Rig r = new Rig(scenario());
        drivePower(r, 1, 1, 1, 1);
        r.flywheel.setPower(1);
        r.trigger.setVelocity(2600);
        for (int i=0; i<25; i++) {
            r.trigger.update(.01);
            r.flywheel.update(.01);
            r.update(.01); // Wheels stalled.
        }
        assertTrue(r.map.getVoltage() < 10);
        assertTrue(r.trigger.getVelocity() < 2300);
        drivePower(r, 0, 0, 0, 0);
        r.flywheel.setPower(0);
        for (int i=0; i<125; i++) {
            r.trigger.update(.01);
            r.update(.01);
        }
        assertTrue(r.battery.getVoltage() > 12);
        assertEquals(2600, r.trigger.getVelocity(), .01);
        r.map.reset();
        assertEquals(r.scenario.volts, r.battery.getVoltage(), 0);
    }

    @Test public void discInertiaAndCompressionChangeSpinupAndRecovery() {
        Rig normal = new Rig(scenario("volts", "12"));
        Rig light = new Rig(scenario("volts", "12", "discGrams", "750"));
        Rig loose = new Rig(scenario("volts", "12", "compression", "0.85"));
        for (Rig r : new Rig[]{normal, light, loose}) {
            r.flywheel.setPower(1);
            r.flywheel.update(2);
        }
        assertEquals(1400, normal.flywheel.getVelocity(), .001);
        assertTrue(light.flywheel.getVelocity() > 1700); // friction caps every stack near 1990 at 12 V
        light.flywheel.speed = 1400;
        assertEquals(.85 * normal.flywheel.launchSpeed(), loose.flywheel.launchSpeed(), .001);
        for (Rig r : new Rig[]{normal, light, loose}) r.flywheel.feed();
        assertEquals(1400 - 40 * 28.0 / 60, normal.flywheel.speed, .001);
        assertTrue(light.flywheel.speed < normal.flywheel.speed);
        assertTrue(loose.flywheel.speed > normal.flywheel.speed);
    }

    private static Pose3d shot(String compression, String drag) {
        Rig r = new Rig(scenario("supply", "empty", "compression", compression, "dragPerMeter", drag));
        r.drive.setPosition(new MotionVector(70.75, 70.75, -Math.PI/2));
        r.flywheel.speed = 1400;
        PollenScene scene = r.flow.field.scene;
        scene.release(r, false);
        scene.advance(.5);
        return scene.pollen(r)[0];
    }

    @Test public void projectileFollowsGravityAndLosesRangeToDragAndSlip() {
        Pose3d free = shot("1", "0"), drag = shot("1", ".1"), slip = shot("0.8", ".1");
        double v = 50 * 2 * Math.PI * .036 * MechanismMotor.Flywheel.TRANSFER;
        assertEquals(MechanismPoses.RELEASE_Z + .5*v*Math.sin(Math.toRadians(76)) - 9.81/8, free.getZ(), 1e-6);
        assertTrue(free.getX() > drag.getX() && drag.getX() > slip.getX());
        assertTrue(free.getZ() > drag.getZ() && drag.getZ() > slip.getZ());
    }
}
