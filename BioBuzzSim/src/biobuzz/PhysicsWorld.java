package biobuzz;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.psilynx.psikit.core.wpi.math.Pose3d;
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
    private final boolean fieldPieces;
    List<PhysicsBridge.Tag> tags = new ArrayList<>();
    int mouth; // swallowed by the helper, not yet counted by PollenFlow
    final List<double[]> launches = new ArrayList<>(), ejects = new ArrayList<>();
    Pose3d[] pollen = NONE, redNectar = NONE, blueNectar = NONE;
    double time, pushNewtons, redAngle, blueAngle;
    String redState = "rest", blueState = "rest";
    boolean contact;
    int steps, redTips, blueTips;
    private boolean started, fresh = true;
    private MotionVector placed, teleport;

    PhysicsWorld(Scenario scenario, Path script) {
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
    void newMatch() { fresh = true; }

    /** Flow source for this substep: the bench, or the mouth when the helper delivered POLLEN. */
    int source(Rig r) {
        if (r.scenario.supply == Scenario.Supply.BENCH) return PollenField.SOURCES.length;
        return mouth > 0 ? PollenField.SOURCES.length : -1;
    }

    void step(Rig r, double dt) {
        Drive drive = r.drive;
        MotionVector pose = drive.getPosition();
        if (fresh || !started) {
            seed(pose, r.flow.count);
        } else if (moved(pose, placed)) {
            // Robot code moved FTCodeSim's true pose (Pinpoint setPosition at init). The protocol's
            // "place" moves the box and keeps every piece.
            teleport = pose;
        }
        if (r.intake.rollerFraction() < -.05) {
            // Reversing pushes back out anything still waiting in the mouth.
            for (; mouth > 0; mouth--) ejects.add(PollenScene.launch(r, true));
        }
        double[] at = toFtc(pose);
        MotionVector v = drive.commanded();
        StringBuilder b = new StringBuilder(512).append("{\"op\":\"step\",\"dt\":").append(Json.num(dt))
                .append(",\"drive\":{\"vx\":").append(Json.num(-v.y / INCH))
                .append(",\"vy\":").append(Json.num(v.x / INCH))
                .append(",\"omega\":").append(Json.num(v.theta)).append('}');
        int room = Math.max(0, PollenFlow.CAPACITY - r.flow.count - mouth);
        // FLOWER POLLEN needs the ramp fully down, as in PollenField.contact .
        b.append(",\"intake\":{\"power\":").append(Json.num(r.intake.rollerFraction()))
                .append(",\"room\":").append(room).append(",\"ramp\":").append(r.rampDown)
                .append(",\"mouth\":").append(MOUTH).append('}');
        String rest = ",\"launches\":" + vectors(launches) + ",\"ejects\":" + vectors(ejects) + "}";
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
        read(r, reply);
    }

    // init the first time, reset afterwards. The protocol's reset also restores the starting pieces.
    private void seed(MotionVector pose, int onBoard) {
        double[] at = toFtc(pose);
        tags = bridge.place(started, at[0], at[1], at[2], fieldPieces, Math.min(PollenFlow.CAPACITY, onBoard));
        started = true;
        fresh = false;
        mouth = 0;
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
        pushNewtons = Math.max(0, Json.number(robot, "pushNewtons", 0));
        placed = toPedro(x, y, h);
        r.drive.place(placed, new MotionVector(vy * INCH, -vx * INCH, Json.number(robot, "omega", 0)), contact);
        mouth += Math.max(0, (int) Json.number(reply, "taken", 0));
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
            redState = String.valueOf(red.get("state"));
            blueState = String.valueOf(blue.get("state"));
        }
        Object scored = reply.get("scored");
        if (scored != null) {
            redTips = (int) Json.number(Json.object(Json.object(scored).get("red")), "tips", 0);
            blueTips = (int) Json.number(Json.object(Json.object(scored).get("blue")), "tips", 0);
        }
    }

    private static Pose3d[] pieces(Object raw) {
        List<Object> list = Json.list(raw);
        Pose3d[] out = new Pose3d[list.size()];
        for (int i = 0; i < out.length; i++) {
            List<Object> p = Json.list(list.get(i));
            out[i] = new Pose3d(((Number) p.get(0)).doubleValue(), ((Number) p.get(1)).doubleValue(),
                    ((Number) p.get(2)).doubleValue(), Rotation3d.kZero);
        }
        return out;
    }

    private static String vectors(List<double[]> list) {
        StringBuilder b = new StringBuilder("[");
        for (double[] v : list) {
            if (b.length() > 1) b.append(',');
            b.append("{\"x\":").append(Json.num(v[0])).append(",\"y\":").append(Json.num(v[1]))
                    .append(",\"z\":").append(Json.num(v[2])).append(",\"vx\":").append(Json.num(v[3]))
                    .append(",\"vy\":").append(Json.num(v[4])).append(",\"vz\":").append(Json.num(v[5])).append('}');
        }
        return b.append(']').toString();
    }

    @Override public void close() { bridge.close(); }
}
