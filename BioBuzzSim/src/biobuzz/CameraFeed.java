package biobuzz;

import org.psilynx.psikit.core.wpi.math.Pose3d;

import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * cameraFrames=true: the camera helper draws pictures on its own thread and process.
 * The sim thread only publishes the latest state and reads the latest finished frame; it never
 * waits for a picture. A frame slot that passes while the previous picture is still being drawn is
 * dropped, not queued. A result appears when it is decoded, describing the state at capture time.
 */
final class CameraFeed implements AutoCloseable {
    static final Path SCRIPT = Paths.get("camera", "camera.mjs");
    static final String PROTOCOL = "biobuzz-camera-1";
    static final String LIMELIGHT = "limelight", WEBCAM = "webcam";
    // A picture slower than this means the helper is stuck; the feed goes dark instead of waiting.
    private static final long REPLY_MILLIS = 3000;
    private static final String FIX = "set cameraFrames=false in tuning.properties";

    /** Immutable world state for one picture. Built on the sim thread, serialised on the camera thread. */
    static final class Snapshot {
        final double t, x, y, heading, turretYaw, redAngle, blueAngle;
        final double[][] walls;
        final double frameYaw;
        final String lamp;
        final Pose3d[] flowers;
        final Pose3d[] pollen, redNectar, blueNectar;
        final List<PhysicsBridge.Tag> tags; // null: let the camera helper derive them
        final long nanos = System.nanoTime();

        Snapshot(double t, double x, double y, double heading, double turretYaw, Pose3d[] pollen, Pose3d[] redNectar,
                 Pose3d[] blueNectar, double redAngle, double blueAngle, List<PhysicsBridge.Tag> tags) {
            this(t, x, y, heading, turretYaw, pollen, redNectar, blueNectar, redAngle, blueAngle, tags, new double[0][], 0, new Pose3d[0], "OFF");
        }

        Snapshot(double t, double x, double y, double heading, double turretYaw, Pose3d[] pollen, Pose3d[] redNectar,
                 Pose3d[] blueNectar, double redAngle, double blueAngle, List<PhysicsBridge.Tag> tags, double[][] walls,
                 double frameYaw, Pose3d[] flowers, String lamp) {
            this.lamp = lamp;
            this.frameYaw = frameYaw;
            this.flowers = flowers;
            this.walls = walls;
            this.t = t;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.turretYaw = turretYaw;
            this.pollen = pollen;
            this.redNectar = redNectar;
            this.blueNectar = blueNectar;
            this.redAngle = redAngle;
            this.blueAngle = blueAngle;
            this.tags = tags;
        }
    }

    /** One decoded picture. Blobs are {cx, cy, w, h, angleDeg, area} in OpenCV pixels. */
    static final class Frame {
        final long number;
        final Snapshot from;
        final List<VisionSource.Sighting> tags;
        final Map<String, List<double[]>> blobs;
        final double drawMs, latencyMs;

        Frame(long number, Snapshot from, List<VisionSource.Sighting> tags, Map<String, List<double[]>> blobs, double drawMs) {
            this.number = number;
            this.from = from;
            this.tags = tags;
            this.blobs = blobs;
            this.drawMs = drawMs;
            latencyMs = (System.nanoTime() - from.nanos) / 1e6;
        }
    }

    /** One camera: its own helper process and thread, so the two pictures are drawn in parallel. */
    private final class Lens {
        final String name;
        final LineProcess process;
        final Thread thread;
        volatile Frame frame;
        volatile long frames, dropped;

        Lens(String name, Path script, String camera, int port) {
            this.name = name;
            process = LineProcess.start("camera-" + name, script, FIX);
            try {
                Map<String, Object> reply = process.request("{\"op\":\"init\",\"mjpegPort\":" + port
                        + ",\"cameras\":[" + camera + "]}", 20000);
                Object protocol = reply.get("protocol");
                if (protocol != null && !PROTOCOL.equals(protocol)) {
                    throw new IllegalStateException("Camera helper speaks " + protocol + ", this simulator expects " + PROTOCOL);
                }
            } catch (RuntimeException e) {
                process.close();
                throw e;
            }
            thread = new Thread(this::run, "camera-" + name);
            thread.setDaemon(true);
        }

        private void run() {
            long next = System.nanoTime();
            try {
                while (running) {
                    long now = System.nanoTime();
                    Snapshot s = latest;
                    if (s == null || now < next) {
                        Thread.sleep(s == null ? 5 : Math.max(1, (next - now) / 1_000_000));
                        continue;
                    }
                    frame = draw(this, s);
                    frames++;
                    long missed = Math.max(0, (System.nanoTime() - next) / periodNanos);
                    dropped += missed;
                    next += (missed + 1) * periodNanos;
                }
            } catch (InterruptedException | LineProcess.Closed stop) {
                // Closed by close() or the JVM's shutdown hook: not a camera failure.
            } catch (RuntimeException e) {
                if (!running) return;
                // A dead or stuck camera must not take the simulation down. Both cameras go dark instead.
                failure = name + ": " + e.getMessage();
                System.err.println("[camera] Pictures stopped; the simulation continues without them: " + failure);
                CameraFeed.this.close();
            }
        }
    }

    private final double[] limelightMount;
    private final long periodNanos;
    private final Lens limelight, webcam;
    private volatile boolean running = true;
    private volatile Snapshot latest;
    private volatile String failure;

    CameraFeed(Scenario s, Path script) {
        limelightMount = s.limelight.clone();
        periodNanos = (long) (1e9 / s.cameraFps);
        int port = port();
        limelight = new Lens(LIMELIGHT, script, camera(LIMELIGHT, 640, 480, 54.5, 42, s.limelight, "tags"), port);
        try {
            webcam = new Lens(WEBCAM, script, camera(WEBCAM, 1280, 720, 48.8, Double.NaN, s.webcam, "blobs"),
                    port == 0 ? 0 : port + 1);
        } catch (RuntimeException e) {
            limelight.process.close();
            throw e;
        }
        limelight.thread.start();
        webcam.thread.start();
    }

    // The live MJPEG views are for people watching a run: -Dbiobuzz.cameraPort=5801 shows the Limelight
    // there and the webcam on the next port. Tests and replays leave them closed.
    private static int port() { return Integer.getInteger("biobuzz.cameraPort", 0); }

    // Mount: metres from the turret pivot (Limelight) or the chassis centre (webcam), radians; +yaw left, +pitch up.
    private static String camera(String name, int w, int h, double hfov, double vfov, double[] m, String detect) {
        return String.format(Locale.ROOT, "{\"name\":\"%s\",\"width\":%d,\"height\":%d,\"hfovDeg\":%s%s,"
                        + "\"mount\":{\"x\":%s,\"y\":%s,\"z\":%s,\"yaw\":%s,\"pitch\":%s,\"roll\":0},\"detect\":\"%s\"}",
                name, w, h, Json.num(hfov), Double.isNaN(vfov) ? "" : ",\"vfovDeg\":" + Json.num(vfov),
                Json.num(m[0]), Json.num(m[1]), Json.num(m[2]), Json.num(Math.toRadians(m[3])),
                Json.num(Math.toRadians(m[4])), detect);
    }

    /** Sim thread: the newest state. Cheap: no copying, no I/O. */
    void publish(Snapshot s) { latest = s; }

    /** Latest decoded picture, or null before the first one and after the cameras die. */
    Frame limelight() { return failure == null ? limelight.frame : null; }
    Frame webcam() { return failure == null ? webcam.frame : null; }
    String failure() { return failure; }
    long frames(String camera) { return lens(camera).frames; }
    long dropped(String camera) { return lens(camera).dropped; }

    private Lens lens(String camera) { return camera.equals(LIMELIGHT) ? limelight : webcam; }

    private Frame draw(Lens lens, Snapshot s) {
        String name = lens.name;
        // The Limelight rides on the turret, so its helper gets the turret's pose as its "robot".
        double turn = name.equals(LIMELIGHT) ? s.turretYaw : 0, pivot = name.equals(LIMELIGHT) ? MechanismPoses.PIVOT_X : 0;
        StringBuilder b = new StringBuilder(2048).append("{\"op\":\"frame\",\"t\":").append(Json.num(s.t))
                .append(",\"camera\":\"").append(name).append("\",\"robot\":{\"x\":").append(Json.num(s.x + pivot * Math.cos(s.heading)))
                .append(",\"y\":").append(Json.num(s.y + pivot * Math.sin(s.heading)))
                .append(",\"heading\":").append(Json.num(s.heading + turn))
                .append("},\"chassis\":").append(vector(new double[]{s.x, s.y, s.heading}))
                .append(",\"lamp\":\"").append(s.lamp).append("\"")
                .append(",\"pollen\":").append(points(s.pollen)).append(",\"redNectar\":").append(points(s.redNectar))
                .append(",\"blueNectar\":").append(points(s.blueNectar)).append(",\"hives\":{\"red\":{\"angle\":")
                .append(Json.num(s.redAngle)).append("},\"blue\":{\"angle\":").append(Json.num(s.blueAngle))
                .append("}},\"frameYaw\":").append(Json.num(s.frameYaw)).append(",\"flowers\":[");
        for (int i=0; i<s.flowers.length; i++) {
            if (i>0) b.append(',');
            Pose3d p=s.flowers[i];
            org.psilynx.psikit.core.wpi.math.Quaternion q=p.getRotation().getQuaternion();
            b.append('[').append(Json.num(p.getX())).append(',').append(Json.num(p.getY())).append(',')
                    .append(Json.num(p.getZ())).append(',').append(Json.num(q.getW())).append(',')
                    .append(Json.num(q.getX())).append(',').append(Json.num(q.getY())).append(',')
                    .append(Json.num(q.getZ())).append(']');
        }
        b.append("],\"walls\":[");
        for (int i=0; i<s.walls.length; i++) {
            if (i>0) b.append(',');
            b.append(vector(s.walls[i]));
        }
        b.append(']');
        // No tag list: the camera helper places them from the HIVE angles itself.
        if (s.tags != null) b.append(",\"tags\":[");
        for (int i = 0; s.tags != null && i < s.tags.size(); i++) {
            PhysicsBridge.Tag t = s.tags.get(i);
            if (i > 0) b.append(',');
            b.append("{\"id\":").append(t.id).append(",\"c\":").append(vector(t.c)).append(",\"n\":")
                    .append(vector(t.n)).append(",\"u\":").append(vector(t.u)).append(",\"size\":")
                    .append(Json.num(t.size)).append('}');
        }
        Map<String, Object> reply = lens.process.request(b.append(s.tags != null ? "]}" : "}").toString(), REPLY_MILLIS);
        Object d = reply.get("detections");
        Map<String, Object> m = d instanceof Map ? Json.object(d) : Collections.<String, Object>emptyMap();
        Object tags = d instanceof List ? d : m.get("tags");
        Object blobs = m.containsKey("blobs") ? m.get("blobs") : m;
        return new Frame(lens.frames, s, name.equals(LIMELIGHT) ? sightings(tags, s.turretYaw) : Collections.<VisionSource.Sighting>emptyList(),
                name.equals(WEBCAM) ? blobs(blobs) : Collections.<String, List<double[]>>emptyMap(),
                Json.number(reply, "ms", Double.NaN));
    }

    private List<VisionSource.Sighting> sightings(Object raw, double turretYaw) {
        double[] mount = TagCamera.onChassis(limelightMount, turretYaw);
        List<VisionSource.Sighting> out = new ArrayList<>();
        for (Object o : Json.list(raw)) {
            Map<String, Object> t = Json.object(o);
            Map<String, Object> pose = t.get("pose") == null ? Collections.<String, Object>emptyMap() : Json.object(t.get("pose"));
            out.add(new VisionSource.Sighting((int) Json.number(t, "id", -1), Json.number(t, "txDeg", 0),
                    Json.number(t, "tyDeg", 0), Json.number(t, "ta", 0), robotInTag(pose, mount)));
        }
        return out;
    }

    /**
     * pose is the camera in tag space (x right, y down, z out of the face), with R = Rz*Ry*Rx taking
     * camera axes (right, down, forward) to (right, down, into the tag). The robot is the camera
     * plus the camera-to-robot offset, rotated the same way.
     */
    static double[] robotInTag(Map<String, Object> pose, double[] mount) {
        double rx = Json.number(pose, "rx", 0), ry = Json.number(pose, "ry", 0), rz = Json.number(pose, "rz", 0);
        // Chassis centre on the floor seen from the camera: robot frame (forward, left, up) ...
        double f = -mount[0], l = -mount[1], u = -mount[2];
        double yaw = Math.toRadians(mount[3]), pitch = Math.toRadians(mount[4]);
        double f1 = f * Math.cos(yaw) + l * Math.sin(yaw), l1 = -f * Math.sin(yaw) + l * Math.cos(yaw);
        double fwd = f1 * Math.cos(pitch) + u * Math.sin(pitch), up = -f1 * Math.sin(pitch) + u * Math.cos(pitch);
        // ... then camera axes (right, down, forward), then R.
        double[] v = rotX(new double[] {-l1, -up, fwd}, rx);
        v = rotY(v, ry);
        v = rotZ(v, rz);
        return new double[] {Json.number(pose, "x", 0) + v[0], Json.number(pose, "y", 0) + v[1],
                Json.number(pose, "z", 0) - v[2]};
    }

    private static double[] rotX(double[] v, double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[] {v[0], c * v[1] - s * v[2], s * v[1] + c * v[2]};
    }

    private static double[] rotY(double[] v, double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[] {c * v[0] + s * v[2], v[1], -s * v[0] + c * v[2]};
    }

    private static double[] rotZ(double[] v, double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new double[] {c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]};
    }

    private static Map<String, List<double[]>> blobs(Object raw) {
        Map<String, List<double[]>> out = new HashMap<>();
        if (!(raw instanceof Map)) return out;
        for (String color : new String[] {"red", "blue", "yellow"}) {
            List<double[]> list = new ArrayList<>();
            for (Object o : Json.list(Json.object(raw).get(color))) {
                Map<String, Object> b = Json.object(o);
                list.add(new double[] {Json.number(b, "cx", 0), Json.number(b, "cy", 0), Json.number(b, "w", 0),
                        Json.number(b, "h", 0), Json.number(b, "angleDeg", 0), Json.number(b, "area", 0)});
            }
            out.put(color, Collections.unmodifiableList(list));
        }
        return Collections.unmodifiableMap(out);
    }

    private static String points(Pose3d[] pieces) {
        StringBuilder b = new StringBuilder("[");
        for (Pose3d p : pieces) {
            if (b.length() > 1) b.append(',');
            b.append('[').append(Json.num(p.getX())).append(',').append(Json.num(p.getY())).append(',')
                    .append(Json.num(p.getZ())).append(']');
        }
        return b.append(']').toString();
    }

    private static String vector(double[] v) {
        return "[" + Json.num(v[0]) + "," + Json.num(v[1]) + "," + Json.num(v[2]) + "]";
    }

    /** Tests only: wait for a picture drawn from a state published after this call. */
    Frame awaitFresh(String camera, long timeoutMillis) throws InterruptedException {
        Snapshot after = latest;
        long deadline = System.nanoTime() + timeoutMillis * 1_000_000;
        while (System.nanoTime() < deadline) {
            Frame f = lens(camera).frame;
            if (f != null && f.from == after) return f;
            if (failure != null) return null;
            Thread.sleep(2);
        }
        return null;
    }

    boolean alive() { return failure == null && limelight.process.alive() && webcam.process.alive(); }

    @Override public void close() {
        running = false;
        for (Lens l : new Lens[] {limelight, webcam}) {
            if (Thread.currentThread() != l.thread) l.thread.interrupt();
            l.process.close();
        }
    }
}
