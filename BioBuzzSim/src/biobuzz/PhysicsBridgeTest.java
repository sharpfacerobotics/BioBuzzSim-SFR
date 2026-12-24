package biobuzz;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimDrivetrainMotor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.robot.HiveVision;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.junit.Assume;
import org.junit.Test;
import org.psilynx.psikit.core.wpi.math.Pose3d;

import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Arrays;
import java.util.List;
import java.util.Map;
import java.util.Properties;

import static biobuzz.MechanismsTest.scenario;
import static biobuzz.MechanismsTest.stepRollers;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;
import static org.junit.Assert.*;

public class PhysicsBridgeTest {
    private static final double FIELD_HALF = 3.6576 / 2, ROBOT_HALF = .4064 / 2;

    /** The real helper once BioBuzzSim/physics exists; the crude stand-in before that or on request. */
    static Path helper() {
        Assume.assumeTrue("SKIPPED: physics=BRIDGE tests need Node.js on PATH or -Dbiobuzz.node", PhysicsBridge.nodeAvailable());
        Path fake = Paths.get("src", "biobuzz", "testdata", "fake-bridge.mjs");
        boolean useFake = Boolean.getBoolean("biobuzz.fakeHelper") || !Files.isRegularFile(PhysicsBridge.SCRIPT);
        Assume.assumeTrue("SKIPPED: run ./BioBuzzSim/run setup once to test physics=BRIDGE",
                useFake || LineProcess.installed(PhysicsBridge.SCRIPT));
        System.out.println("Physics bridge tests use " + (useFake ? fake : PhysicsBridge.SCRIPT).toAbsolutePath());
        return useFake ? fake : PhysicsBridge.SCRIPT;
    }

    private static Rig bridged(String... pairs) {
        String[] all = Arrays.copyOf(pairs, pairs.length + 2);
        all[pairs.length] = "physics";
        all[pairs.length + 1] = "bridge";
        return new Rig(scenario(all), helper());
    }

    @Test public void scriptedIsTheDefaultAndStartsNoHelper() throws Exception {
        assertEquals(Scenario.Physics.SCRIPTED, scenario().physics);
        Path defaults = Paths.get("src", "biobuzz", "testdata", "defaults.properties");
        assertEquals(Scenario.Physics.SCRIPTED, Scenario.load(defaults, new Properties()).physics);
        assertNull(new Rig(scenario()).physics);
        assertFalse(new Rig(scenario()).drive.bridged);
    }

    @Test public void missingHelperFailsWithAReadableMessage() {
        try {
            PhysicsBridge.start(Paths.get("no-such-folder", "bridge.mjs"));
            fail("Started a helper that does not exist");
        } catch (IllegalStateException expected) {
            assertTrue(expected.getMessage().contains("physics=SCRIPTED"));
        }
    }

    @Test public void roundTripSpeaksTheProtocol() {
        try (PhysicsBridge bridge = PhysicsBridge.start(helper())) {
            List<PhysicsBridge.Tag> tags = bridge.place(false, -1.25, 0, Math.PI / 2, true, 0);
            assertFalse(tags.isEmpty());
            for (PhysicsBridge.Tag t : tags) assertEquals(1, Math.sqrt(t.n[0]*t.n[0] + t.n[1]*t.n[1] + t.n[2]*t.n[2]), 1e-3);
            Map<String, Object> reply = bridge.request("{\"op\":\"step\",\"dt\":0.01,\"drive\":{\"vx\":0,\"vy\":0.5,\"omega\":0},"
                    + "\"intake\":{\"power\":0,\"room\":4,\"mouth\":{\"x\":0.265,\"y\":0,\"halfWidth\":0.127}},"
                    + "\"launches\":[],\"ejects\":[]}");
            Map<String, Object> robot = Json.object(reply.get("robot"));
            assertEquals(-1.25, Json.number(robot, "x", Double.NaN), .01);
            assertTrue(Json.number(robot, "y", Double.NaN) > 0);
            try {
                bridge.request("{\"op\":\"nonsense\"}");
                fail("Helper accepted an unknown op");
            } catch (IllegalStateException expected) {
                assertTrue(expected.getMessage().contains("physics helper reported"));
            }
            assertTrue(bridge.alive());
        }
    }

    @Test public void drivingAtTheWallStopsAndDrawsStallCurrent() {
        Rig r = bridged("volts", "12");
        try {
            // Pedro (70.75, 120) heading 0 is FTC (-1.25, 0) facing +Y: a clear lane to the +Y wall.
            r.drive.setPosition(new MotionVector(70.75, 120, 0));
            for (String m : new String[]{FRONT_LEFT_MOTOR_NAME, FRONT_RIGHT_MOTOR_NAME, BACK_LEFT_MOTOR_NAME, BACK_RIGHT_MOTOR_NAME}) {
                r.map.get(DcMotorEx.class, m).setPower(1);
            }
            double peakPush = 0;
            for (int i = 0; i < 300; i++) {
                r.drive.update(.01);
                r.update(.01);
                peakPush = Math.max(peakPush, r.physics.pushNewtons);
            }
            double[] at = PhysicsWorld.toFtc(r.drive.getPosition());
            assertEquals(-1.25, at[0], .05);
            assertTrue("Robot went through the wall: y=" + at[1], at[1] <= FIELD_HALF - ROBOT_HALF + .02);
            assertTrue("Robot never reached the wall: y=" + at[1], at[1] > FIELD_HALF - ROBOT_HALF - .1);
            assertTrue(r.physics.contact);
            assertEquals(0, r.drive.getVelocity().magnitude(), 2);
            // The free model still wants full speed. That is the stall that loads the battery.
            assertTrue(r.drive.commanded().magnitude() > 40);
            assertTrue(peakPush > 0);
            assertTrue(r.drive.pushAmps(r.physics.pushNewtons) > 0);
            GoBildaPinpointDriver pinpoint = r.map.get(GoBildaPinpointDriver.class, PINPOINT);
            pinpoint.update();
            assertEquals(r.drive.getPosition().x, pinpoint.getPosX(DistanceUnit.INCH), 1e-9);
            assertEquals(r.drive.getPosition().y, pinpoint.getPosY(DistanceUnit.INCH), 1e-9);
        } finally {
            r.physics.close();
        }
    }

    @Test public void pushCurrentIsTorqueOverKtCappedAtStall() {
        Rig r = new Rig(scenario("volts", "12"));
        double free = 435 * Math.PI / 30;
        for (String m : new String[]{FRONT_LEFT_MOTOR_NAME, FRONT_RIGHT_MOTOR_NAME, BACK_LEFT_MOTOR_NAME, BACK_RIGHT_MOTOR_NAME}) {
            SimDrivetrainMotor motor = (SimDrivetrainMotor) r.map.get(DcMotorEx.class, m);
            motor.setPower(1);
            motor.setVelocity(free);
        }
        assertEquals(6, r.drive.amps(), 1e-9);
        assertEquals(0, r.drive.pushAmps(0), 0);
        assertEquals(50 * Drive.WHEEL_METERS / Drive.TORQUE_PER_AMP, r.drive.pushAmps(50), 1e-9);
        assertEquals(42 - 6, r.drive.pushAmps(1e4), 1e-9);
    }

    @Test public void nominalShotsEnterNearTheMiddleOfTheInclinedOpening() {
        Assume.assumeTrue(helper().equals(PhysicsBridge.SCRIPT));
        Rig r = bridged("supply","empty","preload","1","spinRatio",".25");
        try {
            // Resting red CELL A. Distances are muzzle X in metres and measured
            // speed inputs in ticks/s. No controller target enters the model.
            for (double[] sample : new double[][]{{1.06,1310},{1.14,1340},{1.40,1445},{1.54,1500}}) {
                r.physics.newMatch();
                r.drive.setPosition(PhysicsWorld.toPedro(sample[0]+MechanismPoses.PIVOT_X+.020,-.32375,Math.PI));
                r.update(.01);
                r.flywheel.speed = sample[1];
                r.physics.launches.add(PollenScene.launch(r,false));
                double height = Double.NaN;
                for (int i=0; i<220; i++) {
                    r.update(.005);
                    Pose3d ball = r.physics.pollen[0];
                    double x = ball.getX(), z = ball.getZ()-1.1165;
                    if (i > 75 && x*Math.cos(Math.PI/6) + z*.5 <= .54505) {
                        height = z*Math.cos(Math.PI/6) - x*.5 + .037;
                        break;
                    }
                }
                assertEquals("entry at muzzle x=" + sample[0], .17775, height, .048);
            }
        } finally { r.close(); }
    }

    @Test public void launchedBallBecomesAPublishedPiece() {
        Rig r = bridged("supply", "empty", "preload", "1");
        try {
            r.drive.setPosition(new MotionVector(70.75, 120, 0));
            r.update(.01);
            assertEquals(0, r.physics.pollen.length);
            r.trigger.setVelocity(2380);
            r.flywheel.speed = 1400;
            for (int i = 0; i < 40 && r.flow.exited == 0; i++) stepRollers(r);
            assertEquals(1, r.flow.exited);
            double top = 0;
            for (int i = 0; i < 20; i++) {
                stepRollers(r);
                for (Pose3d p : r.physics.pollen) top = Math.max(top, p.getZ());
            }
            assertEquals(1, r.physics.pollen.length);
            assertTrue("Ball did not rise: " + top, top > .6);
            assertEquals(0, PollenScene.carried(r).length);
        } finally {
            r.physics.close();
        }
    }

    private static PhysicsBridge.Tag tag(int id, double x, double y, double z, double nx) {
        return new PhysicsBridge.Tag(id, new double[]{x, y, z}, new double[]{nx, 0, 0}, new double[]{0, 0, 1}, .08255);
    }

    @Test public void cameraSeesTheTagAheadAndNotBehindOrFacingAway() {
        // Robot at the origin facing +X. 30 ahead faces us, 34 is behind us, 42 is ahead but faces away.
        List<PhysicsBridge.Tag> tags = Arrays.asList(tag(30, 2, 0, 1.2, -1), tag(34, -2, 0, 1.2, 1), tag(42, 2.2, .1, 1.2, 1));
        TagCamera camera = new TagCamera(TagCamera.MOUNT);
        List<VisionSource.Sighting> seen = camera.look(0, 0, 0, 0, tags);
        assertEquals(1, seen.size());
        VisionSource.Sighting s = seen.get(0);
        assertEquals(30, s.id);
        assertEquals(0, s.tx, 1e-9);
        double f = 2 - MechanismPoses.PIVOT_X - TagCamera.MOUNT[0], dz = 1.2 - TagCamera.MOUNT[2], p = Math.toRadians(TagCamera.MOUNT[4]);
        assertEquals(Math.toDegrees(Math.atan2(-f * Math.sin(p) + dz * Math.cos(p), f * Math.cos(p) + dz * Math.sin(p))), s.ty, 1e-9);
        assertTrue(s.area > 0 && s.area < 1);
        assertEquals(2, s.robotInTag[2], 1e-9); // distance out of the tag face
        assertEquals(1.2, s.robotInTag[1], 1e-9); // the floor is below the tag

        // The real HiveVision reads those results: red park-side tags win, then garden-side once turned.
        SimVision vision = new SimVision(Scenario.Vision.PARK, camera);
        RobotHardware hw = new RobotHardware();
        hw.limelight = vision.camera;
        HiveVision hive = new HiveVision(hw);
        hw.limelight.start();
        vision.show(view(camera.look(0, 0, 0, 0, tags), 0));
        hive.updateRead(RobotConfig.AllianceColor.RED);
        assertEquals(RobotConfig.TipState.PARK, hive.getHiveTipState(RobotConfig.AllianceColor.RED));
        assertEquals(Arrays.asList(30), vision.visibleIds());
        vision.show(view(camera.look(0, 0, Math.PI, 0, tags), Math.PI));
        assertEquals(Arrays.asList(34), vision.visibleIds());
        hive.updateRead(RobotConfig.AllianceColor.RED);
        assertEquals(RobotConfig.TipState.GARDEN, hive.getHiveTipState(RobotConfig.AllianceColor.RED));
        vision.show(view(camera.look(0, 0, Math.PI / 2, 0, tags), Math.PI / 2));
        assertNull(hw.limelight.getLatestResult().getBotpose());
        assertFalse(hw.limelight.getLatestResult().isValid());
    }

    @Test public void theLimelightTurnsWithTheTurret() {
        TagCamera camera = new TagCamera(TagCamera.MOUNT);
        List<PhysicsBridge.Tag> behind = Arrays.asList(tag(34, -2, 0, 1.2, 1));
        assertTrue(camera.look(0, 0, 0, 0, behind).isEmpty());
        List<VisionSource.Sighting> seen = camera.look(0, 0, 0, Math.PI, behind);
        assertEquals(1, seen.size());
        assertEquals(0, seen.get(0).tx, 1e-9);
        // Turning the turret moves the camera, not the chassis centre HiveVision asks about.
        assertEquals(2, seen.get(0).robotInTag[2], 1e-9);
        // Turned a quarter left: 0.045 m behind the pivot becomes 0.045 m to the right of it.
        assertArrayEquals(new double[] {MechanismPoses.PIVOT_X, -.045, .40, 90, 30},
                TagCamera.onChassis(TagCamera.MOUNT, Math.PI / 2), 1e-9);
    }

    private static VisionSource.View view(List<VisionSource.Sighting> seen, double heading) {
        return new VisionSource.View(seen, 0, 0, heading, 0, true);
    }

    @Test public void preloadLeavesFortyPollenInPlay() {
        Assume.assumeTrue("SKIPPED: the stand-in helper has no full field", helper().equals(PhysicsBridge.SCRIPT));
        for (String preload : new String[] {"0", "4"}) {
            Rig r = bridged("preload", preload);
            try {
                r.drive.setPosition(new MotionVector(70.75, 120, 0));
                r.update(.01);
                assertEquals(Integer.parseInt(preload), r.flow.count);
                assertEquals("preload " + preload, 40, r.physics.pollen.length + r.flow.count + r.physics.mouth.size());
                // Session's automatic Auto preload reseeds with the count it sets.
                r.flow = new PollenFlow(r.scenario, new PollenField(r.scenario.supply), 4);
                r.physics.newMatch();
                r.update(.01);
                assertEquals(40, r.physics.pollen.length + r.flow.count + r.physics.mouth.size());
            } finally {
                r.close();
            }
        }
    }

    @Test public void missingVisionStaysMissingInBridgeMode() {
        SimVision vision = new SimVision(Scenario.Vision.MISSING, new TagCamera(TagCamera.MOUNT));
        vision.camera.start();
        assertNull(vision.camera.getLatestResult());
    }
}
