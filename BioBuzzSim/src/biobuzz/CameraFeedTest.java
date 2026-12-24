package biobuzz;

import com.qualcomm.hardware.limelightvision.LLResult;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.robot.ElementVision;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.junit.Assume;
import org.junit.Test;
import org.psilynx.psikit.core.wpi.math.Pose3d;

import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Properties;
import java.util.Set;
import java.util.TreeSet;

import static biobuzz.MechanismsTest.scenario;
import static org.junit.Assert.*;
import static org.mockito.Mockito.mock;

public class CameraFeedTest {
    private static final Pose3d[] NONE = new Pose3d[0];
    private static final Path TESTDATA = Paths.get("src", "biobuzz", "testdata");

    /** Turret yaw for the picture tests: off centre, so a camera fixed to the chassis would fail them. */
    private static final double TURN = .6;

    /** The real camera helper once BioBuzzSim/camera/camera.mjs exists; the geometric stand-in before that. */
    static Path camera() {
        Assume.assumeTrue("SKIPPED: camera tests need Node.js on PATH or -Dbiobuzz.node", LineProcess.nodeAvailable());
        boolean fake = Boolean.getBoolean("biobuzz.fakeCamera") || !Files.isRegularFile(CameraFeed.SCRIPT);
        Path p = fake ? TESTDATA.resolve("fake-camera.mjs") : CameraFeed.SCRIPT;
        Assume.assumeTrue("SKIPPED: run ./BioBuzzSim/run setup once to test cameraFrames", LineProcess.installed(p));
        System.out.println("Camera tests use " + p.toAbsolutePath());
        return p;
    }

    private static boolean realCamera() { return camera().equals(CameraFeed.SCRIPT); }

    private static Scenario cameras(String... more) {
        List<String> all = new ArrayList<>(Arrays.asList("physics", "bridge", "cameraFrames", "true"));
        all.addAll(Arrays.asList(more));
        return scenario(all.toArray(new String[0]));
    }

    private static CameraFeed.Snapshot at(double x, double y, double heading, Pose3d[] pollen, double red, double blue,
                                          List<PhysicsBridge.Tag> tags) {
        return new CameraFeed.Snapshot(0, x, y, heading, TURN, pollen, NONE, NONE, red, blue, tags);
    }

    /** The helper's live tags at rest, as the physics bridge reports them. */
    private static List<PhysicsBridge.Tag> restingTags() {
        if (!PhysicsBridgeTest.helper().equals(PhysicsBridge.SCRIPT)) {
            // The stand-in physics helper has no HIVEs: one wall tag ahead of the origin instead.
            return Collections.singletonList(new PhysicsBridge.Tag(34, new double[] {2, 0, 1.2},
                    new double[] {-1, 0, 0}, new double[] {0, 0, 1}, .08255));
        }
        try (PhysicsBridge bridge = PhysicsBridge.start(PhysicsBridgeTest.helper())) {
            return bridge.place(false, 0, 0, 0, false, 0);
        }
    }

    /** First pose on a coarse grid where the geometric camera sees a tag from 0.8 to 2.5 m, centred-ish. */
    private static double[] poseSeeing(List<PhysicsBridge.Tag> tags, TagCamera geometry, int lowId, int highId) {
        for (double x = -1.5; x <= 1.5; x += .25) {
            for (double y = -1.5; y <= 1.5; y += .25) {
                for (int k = 0; k < 16; k++) {
                    double h = k * Math.PI / 8;
                    for (VisionSource.Sighting s : geometry.look(x, y, h, TURN, tags)) {
                        double range = Math.sqrt(s.robotInTag[0] * s.robotInTag[0] + s.robotInTag[2] * s.robotInTag[2]);
                        if (s.id >= lowId && s.id <= highId && Math.abs(s.tx) < 15 && Math.abs(s.ty) < 12
                                && range > .8 && range < 2.5) return new double[] {x, y, h};
                    }
                }
            }
        }
        throw new AssertionError("No pose on the grid sees tags " + lowId + ".." + highId);
    }

    private static Set<Integer> ids(CameraFeed.Frame f) {
        Set<Integer> ids = new TreeSet<>();
        for (VisionSource.Sighting s : f.tags) ids.add(s.id);
        return ids;
    }

    @Test public void defaultsDrawNoPictures() throws Exception {
        assertFalse(scenario().cameraFrames);
        assertFalse(Scenario.load(TESTDATA.resolve("defaults.properties"), new Properties()).cameraFrames);
        assertEquals(20, scenario().cameraFps, 0);
        assertArrayEquals(TagCamera.MOUNT, scenario().limelight, 0);
        assertNull(new Rig(scenario()).cameras);
        try {
            scenario("cameraFrames", "true");
            fail("cameraFrames=true accepted without physics=BRIDGE");
        } catch (IllegalArgumentException expected) {
            assertTrue(expected.getMessage().contains("physics=BRIDGE"));
        }
    }

    @Test public void roundTripAndFrameRateInAMatch() throws Exception {
        Rig r = new Rig(cameras(), PhysicsBridgeTest.helper(), camera());
        try {
            r.drive.setPosition(new MotionVector(70.75, 40, Math.PI / 2));
            r.lightPosition = org.firstinspires.ftc.teamcode.robot.Lights.LightColor.BLUE.position;
            r.update(.01); // the physics helper's init, before the clock starts
            long start = System.nanoTime(), worst = 0;
            List<Long> steps = new ArrayList<>();
            double latency = 0, draw = 0;
            int samples = 0;
            long last = -1;
            // Two wall-clock seconds of a 100 Hz loop, as Live runs it.
            while (System.nanoTime() - start < 2_000_000_000L) {
                long t0 = System.nanoTime();
                r.update(.01);
                worst = Math.max(worst, System.nanoTime() - t0);
                steps.add(System.nanoTime() - t0);
                CameraFeed.Frame f = r.cameras.limelight();
                if (f != null && f.number != last) {
                    last = f.number;
                    latency += f.latencyMs;
                    draw += f.drawMs;
                    samples++;
                }
                Thread.sleep(Math.max(0, 10 - (System.nanoTime() - t0) / 1_000_000));
            }
            double seconds = (System.nanoTime() - start) / 1e9;
            assertTrue(r.cameras.alive());
            assertTrue("Too few pictures: " + r.cameras.frames(CameraFeed.LIMELIGHT), r.cameras.frames(CameraFeed.LIMELIGHT) >= 5);
            assertTrue(samples > 0);
            Collections.sort(steps);
            CameraFeed.Frame w = r.cameras.webcam();
            System.out.printf("Camera feed: limelight %.1f, webcam %.1f pictures/s (target %.0f), %d dropped limelight slots, limelight draw %.1f ms,"
                            + " latency %.1f ms, webcam draw %.1f ms latency %.1f ms; sim step median %.2f ms, p99 %.2f ms,"
                            + " slowest %.1f ms%n", r.cameras.frames(CameraFeed.LIMELIGHT) / seconds,
                    r.cameras.frames(CameraFeed.WEBCAM) / seconds, r.scenario.cameraFps, r.cameras.dropped(CameraFeed.LIMELIGHT),
                    draw / samples, latency / samples, w.drawMs, w.latencyMs, steps.get(steps.size() / 2) / 1e6,
                    steps.get(steps.size() * 99 / 100) / 1e6, worst / 1e6);
            CameraFeed.Frame f = r.cameras.limelight();
            assertEquals("BLUE", f.from.lamp);
            assertEquals("BLUE", w.from.lamp);
            assertTrue(f.latencyMs >= 0 && f.latencyMs < 2000);
            assertTrue(Double.isFinite(f.drawMs));
        } finally {
            r.close();
        }
    }

    @Test public void pictureTagsMatchTheGeometry() throws Exception {
        List<PhysicsBridge.Tag> tags = restingTags();
        TagCamera geometry = new TagCamera(TagCamera.MOUNT);
        // The geometric FOV has no occlusion model. From the far corner the
        // center sign clips tag 38. Use an unobstructed ray for the angle check.
        double[] pose = tags.size() == 16 ? new double[]{-1, -.5, 0} : poseSeeing(tags, geometry, 30, 45);
        try (CameraFeed feed = new CameraFeed(cameras(), camera())) {
            feed.publish(at(pose[0], pose[1], pose[2], NONE, 0, 0, tags));
            CameraFeed.Frame f = feed.awaitFresh(CameraFeed.LIMELIGHT, 5000);
            assertNotNull("No picture: " + feed.failure(), f);
            List<VisionSource.Sighting> expected = geometry.look(pose[0], pose[1], pose[2], TURN, tags);
            VisionSource.Sighting want = expected.get(0);
            VisionSource.Sighting got = null;
            for (VisionSource.Sighting s : f.tags) if (s.id == want.id) got = s;
            assertNotNull("Tag " + want.id + " not decoded at " + Arrays.toString(pose) + "; saw " + ids(f), got);
            System.out.printf("Tag %d: picture tx %.2f ty %.2f ta %.3f robotInTag %s; geometry tx %.2f ty %.2f ta %.3f robotInTag %s%n",
                    got.id, got.tx, got.ty, got.area, Arrays.toString(got.robotInTag), want.tx, want.ty, want.area,
                    Arrays.toString(want.robotInTag));
            assertEquals(want.tx, got.tx, 1.0);
            assertEquals(want.ty, got.ty, 1.0);

            // The Limelight mock answers only from that picture, with the picture's own pose and latency.
            SimVision vision = new SimVision(Scenario.Vision.PARK, new CameraTags(feed));
            vision.camera.start();
            vision.see(9, 9, 9, 9, null);
            LLResult result = vision.camera.getLatestResult();
            assertTrue(result.isValid());
            assertEquals(ids(f), new TreeSet<>(vision.visibleIds()));
            assertEquals(pose[0], result.getBotpose().getPosition().x, 1e-9);
            assertTrue(result.getStaleness() >= 0);
        }
    }

    @Test public void aTippedHiveChangesTheTagsSeen() throws Exception {
        Assume.assumeTrue("SKIPPED: the stand-in camera does not place tags from HIVE angles", realCamera());
        List<PhysicsBridge.Tag> tags = restingTags();
        double[] pose = poseSeeing(tags, new TagCamera(TagCamera.MOUNT), 30, 37);
        try (CameraFeed feed = new CameraFeed(cameras(), camera())) {
            feed.publish(at(pose[0], pose[1], pose[2], NONE, 0, 0, null));
            Set<Integer> rest = ids(feed.awaitFresh(CameraFeed.LIMELIGHT, 5000));
            feed.publish(at(pose[0], pose[1], pose[2], NONE, -Math.PI / 3, 0, null));
            Set<Integer> tipped = ids(feed.awaitFresh(CameraFeed.LIMELIGHT, 5000));
            System.out.println("Red HIVE at rest: tags " + rest + "; tipped: " + tipped);
            assertFalse(rest.isEmpty());
            assertNotEquals(rest, tipped);
        }
    }

    @Test public void elementVisionFindsYellowPollenOnTheRightSide() throws Exception {
        // ElementVision is the team's unedited class. These must be the desktop stand-ins, not the SDK's.
        for (Class<?> c : new Class<?>[] {VisionPortal.class, ColorBlobLocatorProcessor.class}) {
            String from = c.getProtectionDomain().getCodeSource().getLocation().toString();
            System.out.println(c.getName() + " loaded from " + from);
            assertFalse(c + " came from the SDK: " + from, from.endsWith(".jar") || from.endsWith(".aar"));
        }
        try (CameraFeed feed = new CameraFeed(cameras(), camera())) {
            DesktopVision.use(feed);
            ElementVision vision = new ElementVision(mock(WebcamName.class));
            vision.beginAutoFind();
            // Robot at the origin facing +X. FTC +Y is to its left.
            double[][] spots = {{.6, -.15}, {.6, .15}};
            double[] sign = {1, -1};
            for (int i = 0; i < spots.length; i++) {
                Pose3d ball = new Pose3d(spots[i][0], spots[i][1], .0635, new org.psilynx.psikit.core.wpi.math.Rotation3d());
                feed.publish(at(0, 0, 0, new Pose3d[] {ball}, 0, 0, Collections.<PhysicsBridge.Tag>emptyList()));
                assertNotNull(feed.failure(), feed.awaitFresh(CameraFeed.WEBCAM, 5000));
                vision.update();
                assertEquals("Yellow", vision.getElementColor());
                assertEquals(sign[i], Math.signum(vision.getElementDeltaX()), 0);
            }
            feed.publish(at(0, 0, 0, NONE, 0, 0, Collections.<PhysicsBridge.Tag>emptyList()));
            feed.awaitFresh(CameraFeed.WEBCAM, 5000);
            vision.update();
            assertEquals("None", vision.getElementColor());
            vision.close();
        } finally {
            DesktopVision.use(null);
        }
    }

    @Test public void slowCameraNeverStallsTheSimulation() throws Exception {
        Rig r = new Rig(cameras(), PhysicsBridgeTest.helper(), TESTDATA.resolve("fake-camera-slow.mjs"));
        try {
            r.vision.camera.start();
            long worst = 0;
            for (int i = 0; i < 150; i++) {
                long t0 = System.nanoTime();
                r.update(.01);
                worst = Math.max(worst, System.nanoTime() - t0);
            }
            assertTrue("A sim step waited for a picture: " + worst / 1e6 + " ms", worst < 200_000_000L);
            assertTrue(r.cameras.alive());
            assertTrue(r.cameras.frames(CameraFeed.LIMELIGHT) <= 6);
            CameraFeed.Frame f = r.cameras.limelight();
            if (f != null) assertTrue("Latency hides the slow picture: " + f.latencyMs, f.latencyMs >= 400);
        } finally {
            r.close();
        }
    }

    @Test public void deadCameraGoesDarkWithoutCrashing() throws Exception {
        Rig r = new Rig(cameras(), PhysicsBridgeTest.helper(), TESTDATA.resolve("fake-camera-dead.mjs"));
        try {
            r.vision.camera.start();
            long end = System.nanoTime() + 3_000_000_000L;
            while (r.cameras.failure() == null && System.nanoTime() < end) {
                r.update(.01);
                Thread.sleep(5);
            }
            assertNotNull("The camera never died", r.cameras.failure());
            for (int i = 0; i < 20; i++) r.update(.01);
            assertFalse(r.cameras.alive());
            assertNull(r.vision.camera.getLatestResult());
        } finally {
            r.close();
        }
    }
}
