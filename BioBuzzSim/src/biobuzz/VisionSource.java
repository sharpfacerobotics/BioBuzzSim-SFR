package biobuzz;

import java.util.Collections;
import java.util.List;

/** Where BRIDGE-mode Limelight results come from: geometry (TagCamera) or decoded pictures (CameraTags). */
interface VisionSource {
    /** Robot pose and turret yaw now, in the FTC field frame (metres, radians, left positive); the world holds the live tags and pieces. */
    View sight(double x, double y, double heading, double turretYaw, PhysicsWorld world);

    /** One detected tag, in the units HiveVision reads from a Limelight FiducialResult. */
    final class Sighting {
        final int id;
        final double tx, ty, area;
        /** Robot (chassis centre, floor) in Limelight target space, metres. */
        final double[] robotInTag;

        Sighting(int id, double tx, double ty, double area, double[] robotInTag) {
            this.id = id;
            this.tx = tx;
            this.ty = ty;
            this.area = area;
            this.robotInTag = robotInTag;
        }
    }

    /** What one frame showed, the robot pose it was taken from, and how old it is. */
    final class View {
        static final View NONE = new View(Collections.<Sighting>emptyList(), 0, 0, 0, Double.NaN, false);
        final List<Sighting> tags;
        final double x, y, heading, latencyMs;
        /** False when there is no picture at all (camera dead or not started): the Limelight returns null. */
        final boolean hasFrame;

        View(List<Sighting> tags, double x, double y, double heading, double latencyMs, boolean hasFrame) {
            this.tags = tags;
            this.x = x;
            this.y = y;
            this.heading = heading;
            this.latencyMs = latencyMs;
            this.hasFrame = hasFrame;
        }
    }
}
