package biobuzz;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Quaternion;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * physics=BRIDGE: one helper step per Rig update. The drive model supplies the commanded velocity,
 * the helper returns the pose, free pieces, HIVE angles and how many POLLEN the mouth swallowed.
 * PollenFlow still owns transport timing: swallowed pieces wait in the mouth until it counts them.
 */
final class PhysicsWorld implements AutoCloseable {
    private static final double INCH = 39.37, HALF_FIELD = 141.5 / 2; // FTCodeSim's toFtcCoords
    private static final Pose3d[] NONE = new Pose3d[0];
    // Robot-relative mouth in metres: the PollenScene path end, with the intake plates' half gap.
    private static final String MOUTH = "{\"x\":0.265,\"y\":0,\"halfWidth\":0.127}";
    final PhysicsBridge bridge;
    final MatchScore score = new MatchScore();
    private final boolean fieldPieces;
    List<PhysicsBridge.Tag> tags = new ArrayList<>();
    static final int MOUTH_CAPACITY = 2;
    final Funnel funnel;
    int intakeContacts, peakContacts;
    // Robot-relative {x,y,z,vx,vy,vz} before the queue beam.
    final List<double[]> mouth = new ArrayList<>(MOUTH_CAPACITY);
    final List<double[]> launches = new ArrayList<>(), ejects = new ArrayList<>();
    Pose3d[] pollen = NONE, redNectar = NONE, blueNectar = NONE;
    double time, pushNewtons, redAngle, blueAngle;
    String redState = "rest", blueState = "rest";
    boolean contact, slipping, redStuck, blueStuck, redMiscalibrated, blueMiscalibrated;
    double frameImpulse, frameYaw, maxWallFlexMm;
    Pose3d[] flowers = MatchScore.restingFlowers();
    double[][] walls = new double[12][3];
    int steps, redTips, blueTips, hiveSticks;
    private boolean started, fresh = true;
    private MotionVector placed, teleport;

    PhysicsWorld(Scenario scenario, Path script) {
        funnel = new Funnel(scenario);
        bridge = PhysicsBridge.start(script);
        // BENCH keeps its endless scripted supply at the mouth. EMPTY means nothing to collect.
        fieldPieces = scenario.supply == Scenario.Supply.FIELD;
    }

    static double[] toFtc(MotionVector pedro) {
        MotionVector f = pedro.toFtcCoords();
        return new double[] {f.x, f.y, Math.IEEEremainder(f.theta, 2 * Math.PI)};
    }

    static MotionVector toPedro(double x, double y, double heading) {
        return new MotionVector(y * INCH + HALF_FIELD, HALF_FIELD - x * INCH, heading - Math.PI / 2);
    }

    /** A new match with fresh pieces. The next step re-seeds the helper at the drive's pose. */
    void newMatch() { fresh = true; mouth.clear(); }

    /** Flow source for this substep: the bench, or the mouth when the helper delivered POLLEN. */
    int source(Rig r) {
        if (r.scenario.supply == Scenario.Supply.BENCH) return PollenField.SOURCES.length;
        return !mouth.isEmpty() && !funnel.enteringPair() ? PollenField.SOURCES.length : -1;
    }

    void step(Rig r, double dt) {
        Drive drive = r.drive;
        MotionVector pose = drive.getPosition();
        if (fresh || !started) {
            seed(r, pose);
        } else if (moved(pose, placed)) {
            // Robot code moved FTCodeSim's true pose (Pinpoint setPosition at init). The protocol's
            // "place" moves the box and keeps every piece.
            teleport = pose;
        }
        double[] at = toFtc(pose);
        if (!r.flow.jammed && r.flow.pickupProgress() == 0 && r.intake.rollerFraction() < -.05) {
            // Reversing pushes back out anything still waiting in the mouth.
            for (int i = 0; i < mouth.size(); i++) {
                double[] out = PollenScene.launch(r, true);
                Pose3d start = PollenScene.waiting(pose.toFtcCoords(), mouth.get(i));
                out[0] = start.getX();
                out[1] = start.getY();
                out[2] = start.getZ();
                ejects.add(out);
            }
            mouth.clear();
        }
        MotionVector v = drive.commanded();
        StringBuilder b = new StringBuilder(512).append("{\"op\":\"step\",\"rotations\":true,\"dt\":").append(Json.num(dt))
                .append(",\"drive\":{\"vx\":").append(Json.num(-v.y / INCH))
                .append(",\"vy\":").append(Json.num(v.x / INCH))
                .append(",\"omega\":").append(Json.num(v.theta)).append('}');
        // Only two pieces fit side by side ahead of the four internal slots.
        int room = r.flow.jammed ? 0 : Math.max(0, MOUTH_CAPACITY - mouth.size());
        // FLOWER POLLEN needs the ramp fully down, as in PollenField.contact .
        b.append(",\"intake\":{\"power\":").append(Json.num(r.intake.rollerFraction()))
                .append(",\"gripSeconds\":").append(Json.num(r.scenario.intakeGripMs / 1000))
                .append(",\"room\":").append(room).append(",\"ramp\":").append(r.rampDown)
                .append(",\"mouth\":").append(MOUTH).append('}');
        String rest = ",\"launches\":" + vectors(launches, r.scenario.dragPerMeter) + ",\"ejects\":" + vectors(ejects, null) + "}";
        launches.clear();
        ejects.clear();
        Map<String, Object> reply;
        if (teleport == null) {
            reply = bridge.request(b + rest);
        } else {
            String place = ",\"place\":{\"x\":" + Json.num(at[0]) + ",\"y\":" + Json.num(at[1])
                    + ",\"heading\":" + Json.num(at[2]) + "}";
            reply = bridge.request(b + place + rest);
            teleport = null;
        }
        steps++;
        funnel.step(mouth, r.flow, r.intake.rollerFraction(), dt);
        read(r, reply);
    }

    // init the first time, reset afterwards. The protocol's reset also restores the starting pieces.
    private void seed(Rig r, MotionVector pose) {
        double[] at = toFtc(pose);
        tags = bridge.place(started, at[0], at[1], at[2], fieldPieces, Math.min(PollenFlow.CAPACITY, r.flow.count),
                PhysicsBridge.tuning(r.scenario, r.flow.shots.seed), r.scenario.robotMassKg);
        funnel.reset();
        intakeContacts = peakContacts = hiveSticks = 0;
        redStuck = blueStuck = false;
        started = true;
        fresh = false;
        mouth.clear();
        placed = pose;
        launches.clear();
        ejects.clear();
    }

    // 0.02 in or 0.01 degree, Pedro units: above the JSON round trip, below any deliberate teleport.
    private static boolean moved(MotionVector a, MotionVector b) {
        return Math.hypot(a.x - b.x, a.y - b.y) > .02 || Math.abs(Math.IEEEremainder(a.theta - b.theta, 2 * Math.PI)) > 2e-4;
    }

    private void read(Rig r, Map<String, Object> reply) {
        time = Json.number(reply, "t", time);
        Map<String, Object> robot = Json.object(reply.get("robot"));
        double x = Json.number(robot, "x", 0), y = Json.number(robot, "y", 0), h = Json.number(robot, "heading", 0);
        double vx = Json.number(robot, "vx", 0), vy = Json.number(robot, "vy", 0);
        contact = Boolean.TRUE.equals(robot.get("contact"));
        slipping = Boolean.TRUE.equals(robot.get("slipping"));
        frameImpulse = Json.number(reply, "frameImpulse", 0);
        frameYaw = Json.number(reply, "frameYaw", 0);
        flowers = reply.get("flowers") == null ? MatchScore.restingFlowers() : pieces(reply.get("flowers"));
        if (flowers.length != 4) throw new IllegalStateException("Expected four flower poses");
        // Publish a new immutable set so a delayed camera frame keeps its own wall poses.
        walls = new double[12][3];
        maxWallFlexMm = 0;
        if (reply.get("walls") != null) {
            List<Object> poses = Json.list(reply.get("walls"));
            if (poses.size() != walls.length) throw new IllegalStateException("Expected twelve wall panels");
            for (int i=0; i<walls.length; i++) {
                List<Object> panel = Json.list(poses.get(i));
                for (int j=0; j<3; j++) walls[i][j] = ((Number) panel.get(j)).doubleValue();
                maxWallFlexMm = Math.max(maxWallFlexMm, 1000*Math.hypot(walls[i][0], walls[i][1]));
            }
        }
        pushNewtons = Math.max(0, Json.number(robot, "pushNewtons", 0));
        placed = toPedro(x, y, h);
        r.drive.place(placed, new MotionVector(vy * INCH, -vx * INCH, Json.number(robot, "omega", 0)), contact);
        intakeContacts = (int) Json.number(reply, "intakeContacts", 0);
        peakContacts = Math.max(peakContacts, intakeContacts);
        Pose3d[] captured = pieces(reply.get("captured"));
        int taken = (int) Json.number(reply, "taken", 0);
        if (taken < 0 || taken + mouth.size() > MOUTH_CAPACITY) throw new IllegalStateException("Invalid intake count");
        for (int i=0; i<taken; i++) {
            if (i >= captured.length) { // Older helpers report only the count.
                mouth.add(new double[] {.265,0,.0355,0,0,0});
                continue;
            }
            double dx = captured[i].getX()-x, dy = captured[i].getY()-y;
            double[] next = {dx*Math.cos(h) + dy*Math.sin(h), -dx*Math.sin(h) + dy*Math.cos(h), captured[i].getZ(), 0, 0, 0};
            mouth.add(next);
        }
        if (taken == 2 && Boolean.TRUE.equals(reply.get("intakePair"))) funnel.pair(mouth, r.flow);
        pollen = pieces(reply.get("pollen"));
        redNectar = pieces(reply.get("redNectar"));
        blueNectar = pieces(reply.get("blueNectar"));
        // Tags are live: a tipping HIVE carries its cells' tags with it.
        if (reply.get("tags") != null) tags = PhysicsBridge.tags(reply.get("tags"));
        Object hives = reply.get("hives");
        if (hives != null) {
            Map<String, Object> red = Json.object(Json.object(hives).get("red")), blue = Json.object(Json.object(hives).get("blue"));
            redAngle = Json.number(red, "angle", 0);
            blueAngle = Json.number(blue, "angle", 0);
            boolean redNow = Boolean.TRUE.equals(red.get("stuck")), blueNow = Boolean.TRUE.equals(blue.get("stuck"));
            if (redNow && !redStuck) hiveSticks++;
            if (blueNow && !blueStuck) hiveSticks++;
            redMiscalibrated = Boolean.TRUE.equals(red.get("miscalibrated"));
            blueMiscalibrated = Boolean.TRUE.equals(blue.get("miscalibrated"));
            redStuck = redNow;
            blueStuck = blueNow;
            redState = String.valueOf(red.get("state"));
            blueState = String.valueOf(blue.get("state"));
        }
        Object scored = reply.get("scored");
        if (scored != null) {
            readSide(score.red, Json.object(Json.object(scored).get("red")));
            readSide(score.blue, Json.object(Json.object(scored).get("blue")));
            redTips = score.red.tips;
            blueTips = score.blue.tips;
        }
        score.update(x, y, h, pollen, redNectar, blueNectar, flowers);
    }

    private static void readSide(MatchScore.Side side, Map<String,Object> raw) {
        side.tips = (int) Json.number(raw, "tips", 0);
        side.cellPollen = (int) Json.number(raw, "cellPollen", 0);
        side.cellNectar = (int) Json.number(raw, "cellNectar", 0);
    }

    private static Pose3d[] pieces(Object raw) {
        List<Object> list = Json.list(raw);
        Pose3d[] out = new Pose3d[list.size()];
        for (int i = 0; i < out.length; i++) {
            List<Object> p = Json.list(list.get(i));
            Rotation3d rotation = p.size() < 7 ? Rotation3d.kZero : new Rotation3d(new Quaternion(
                    ((Number) p.get(3)).doubleValue(), ((Number) p.get(4)).doubleValue(),
                    ((Number) p.get(5)).doubleValue(), ((Number) p.get(6)).doubleValue()));
            out[i] = new Pose3d(((Number) p.get(0)).doubleValue(), ((Number) p.get(1)).doubleValue(),
                    ((Number) p.get(2)).doubleValue(), rotation);
        }
        return out;
    }

    private static String vectors(List<double[]> list, Double drag) {
        StringBuilder b = new StringBuilder("[");
        for (double[] v : list) {
            if (b.length() > 1) b.append(',');
            b.append("{\"x\":").append(Json.num(v[0])).append(",\"y\":").append(Json.num(v[1]))
                    .append(",\"z\":").append(Json.num(v[2])).append(",\"vx\":").append(Json.num(v[3]))
                    .append(",\"vy\":").append(Json.num(v[4])).append(",\"vz\":").append(Json.num(v[5]));
            if (drag != null) b.append(",\"dragPerMeter\":").append(Json.num(drag))
                    .append(",\"wx\":").append(Json.num(v[6])).append(",\"wy\":").append(Json.num(v[7]));
            b.append('}');
        }
        return b.append(']').toString();
    }

    @Override public void close() { bridge.close(); }
}
