package biobuzz;

import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;

/**
 * The Node physics helper as a child process speaking biobuzz-bridge-1: one JSON request line on
 * stdin, exactly one reply line on stdout. Frames are the FTC field frame in metres.
 * Process handling is LineProcess.
 */
final class PhysicsBridge implements AutoCloseable {
    static final String PROTOCOL = "biobuzz-bridge-1";
    // Gradle runs the simulator with BioBuzzSim as the working directory (sim.init.gradle).
    static final Path SCRIPT = Paths.get("physics", "bridge.mjs");
    // Generous for the helper's first Rapier load; a hung helper must not hang the simulator forever.
    private static final long REPLY_SECONDS = 20;

    /** A live tag pose: centre, outward unit normal of the printed face, unit "top edge". */
    static final class Tag {
        final int id;
        final double[] c, n, u;
        final double size;

        Tag(int id, double[] c, double[] n, double[] u, double size) {
            this.id = id;
            this.c = c;
            this.n = n;
            this.u = u;
            this.size = size;
        }

        Tag(Map<String, Object> m) {
            this((int) Json.number(m, "id", -1), vector(m, "c"), vector(m, "n"), vector(m, "u"),
                    Json.number(m, "size", .08255));
        }

        private static double[] vector(Map<String, Object> m, String key) {
            List<Object> l = Json.list(m.get(key));
            if (l.size() != 3) throw new IllegalStateException("Tag " + m.get("id") + " needs a 3-vector '" + key + "': " + m);
            return new double[] {((Number) l.get(0)).doubleValue(), ((Number) l.get(1)).doubleValue(),
                    ((Number) l.get(2)).doubleValue()};
        }
    }

    private static final String FIX = "set physics=SCRIPTED in tuning.properties";
    private final LineProcess process;

    private PhysicsBridge(LineProcess process) { this.process = process; }

    static PhysicsBridge start(Path script) {
        return new PhysicsBridge(LineProcess.start("physics", script, FIX));
    }

    static boolean nodeAvailable() { return LineProcess.nodeAvailable(); }

    /** Send one request line and return its reply. A reply with ok:false becomes an exception. */
    Map<String, Object> request(String line) { return process.request(line, REPLY_SECONDS * 1000); }

    /**
     * init or reset. Returns the tag layout the helper uses so vision agrees with it. preload POLLEN
     * stay out of the rack on the robot's side: the helper picks it from the sign of y, as
     * PollenScene does, so x, y must be the robot's real starting pose.
     */
    List<Tag> place(boolean reset, double x, double y, double heading, boolean pieces, int preload) {
        return place(reset, x, y, heading, pieces, preload, "", 14.5);
    }

    /** The init request's optional physics settings. */
    static String tuning(Scenario s, int seed) {
        return ",\"tuning\":{\"floorBounce\":" + Json.num(s.floorBounce) + ",\"rollDecel\":" + Json.num(s.rollDecel)
                + ",\"floorScatter\":" + Json.num(s.floorScatter)
                + ",\"wallSpring\":" + Json.num(s.wallSpring)
                + ",\"frameSpring\":" + Json.num(s.frameSpring)
                + ",\"flowerSpring\":" + Json.num(s.flowerSpring)
                + ",\"chassisRestitution\":" + Json.num(s.chassisRestitution)
                + ",\"hiveStuckPercent\":" + Json.num(s.hiveStuckPercent)
                + ",\"hiveExtraTorqueNm\":" + Json.num(s.hiveExtraTorqueNm)
                + ",\"hiveImpactScale\":" + Json.num(s.hiveImpactScale)
                + ",\"intakeRow\":" + s.intakeRow + ",\"seed\":" + seed + "}";
    }

    List<Tag> place(boolean reset, double x, double y, double heading, boolean pieces, int preload, String tuning, double massKg) {
        String robot = "{\"length\":0.4064,\"width\":0.4064,\"height\":0.33,\"mass\":" + Json.num(massKg) + ",\"x\":" + Json.num(x)
                + ",\"y\":" + Json.num(y) + ",\"heading\":" + Json.num(heading) + "}";
        Map<String, Object> reply = request("{\"op\":\"" + (reset ? "reset" : "init") + "\",\"robot\":" + robot
                + ",\"pieces\":\"" + (pieces ? "field" : "none") + "\",\"preload\":" + preload + tuning + "}");
        Object protocol = reply.get("protocol");
        if (protocol != null && !PROTOCOL.equals(protocol)) {
            throw new IllegalStateException("Physics helper speaks " + protocol + ", this simulator expects " + PROTOCOL);
        }
        return tags(reply.get("tags"));
    }

    static List<Tag> tags(Object raw) {
        List<Tag> tags = new ArrayList<>();
        for (Object o : Json.list(raw)) tags.add(new Tag(Json.object(o)));
        return tags;
    }

    @Override public void close() { process.close(); }

    boolean alive() { return process.alive(); }
}
