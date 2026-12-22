package biobuzz;

import java.util.ArrayList;
import java.util.List;

/**
 * Geometry VisionSource: which AprilTags the turret-mounted Limelight 3A sees, and the numbers
 * HiveVision reads from each. Pinhole model, no lens distortion. A tag whose printed face points
 * away from the camera is hidden, which is how a tipped cell hides its cluster. Nothing else
 * occludes (robots, pieces, the HIVE frame).
 *
 * The camera sits on top of the shooter and turns with it (team). Its mount comes from
 * tuning.properties, measured from the turret pivot. Not measured on the robot:
 *  - 0.045 m behind the pivot and 0.40 m up, scaled from a CAD side view and the team's 16.83 in height;
 *  - facing the way the shooter fires, 30 degrees up. The team says about 30 degrees from vertical,
 *    read here as the tilt of the camera's back plate; the CAD plate is drawn nearer 45;
 *  - Limelight 3A field of view 54.5 by 42 degrees (vendor specification);
 *  - detection to 3.5 m for an 82.55 mm tag at the pipeline's half resolution, and only while the
 *    camera sits within 75 degrees of the tag's face normal.
 */
final class TagCamera implements VisionSource {
    /** Default mount from the turret pivot: forward, left, up (m), yaw, pitch (degrees). tuning.properties limelight* keys. */
    static final double[] MOUNT = {-.045, 0, .40, 0, 30};
    static final double HALF_H = Math.toRadians(54.5 / 2), HALF_V = Math.toRadians(42.0 / 2);
    static final double RANGE = 3.5, MAX_INCIDENCE = Math.toRadians(75);
    private final double[] turretMount;

    TagCamera(double[] turretMount) { this.turretMount = turretMount.clone(); }

    /** The turret-relative mount as seen from the chassis centre, with the turret turned left by turretYaw radians. */
    static double[] onChassis(double[] m, double turretYaw) {
        double c = Math.cos(turretYaw), s = Math.sin(turretYaw);
        return new double[] {MechanismPoses.PIVOT_X + m[0] * c - m[1] * s, m[0] * s + m[1] * c, m[2],
                m[3] + Math.toDegrees(turretYaw), m[4]};
    }

    @Override public View sight(double x, double y, double heading, double turretYaw, PhysicsWorld world) {
        return new View(look(x, y, heading, turretYaw, world.tags), x, y, heading, 0, true);
    }

    /** Robot pose in the FTC field frame: metres, heading CCW from +X. Turret yaw in radians, left positive. */
    List<Sighting> look(double x, double y, double heading, double turretYaw, List<PhysicsBridge.Tag> tags) {
        double[] mount = onChassis(turretMount, turretYaw);
        double c = Math.cos(heading), s = Math.sin(heading);
        double yaw = Math.toRadians(mount[3]), pitch = Math.toRadians(mount[4]);
        double[] cam = {x + mount[0] * c - mount[1] * s, y + mount[0] * s + mount[1] * c, mount[2]};
        double cy = Math.cos(heading + yaw), sy = Math.sin(heading + yaw);
        List<Sighting> seen = new ArrayList<>();
        for (PhysicsBridge.Tag t : tags) {
            double dx = t.c[0] - cam[0], dy = t.c[1] - cam[1], dz = t.c[2] - cam[2];
            double range = Math.sqrt(dx * dx + dy * dy + dz * dz);
            if (range < 1e-6 || range > RANGE) continue;
            // The printed face must point back at the camera.
            double facing = -(t.n[0] * dx + t.n[1] * dy + t.n[2] * dz) / range;
            if (facing < Math.cos(MAX_INCIDENCE)) continue;
            // Field -> camera yaw frame (forward, left, up) -> camera pitched up.
            double f = dx * cy + dy * sy, l = -dx * sy + dy * cy;
            double forward = f * Math.cos(pitch) + dz * Math.sin(pitch);
            double up = -f * Math.sin(pitch) + dz * Math.cos(pitch);
            if (forward <= 0) continue;
            double tx = Math.atan2(-l, forward), ty = Math.atan2(up, forward);
            if (Math.abs(tx) > HALF_H || Math.abs(ty) > HALF_V) continue;
            // Limelight ta: percent of the image. A small tag subtends size^2 * cos(incidence) / range^2
            // on a unit image plane that spans 2 tan(HALF_H) by 2 tan(HALF_V).
            double area = 100 * t.size * t.size * facing / (range * range)
                    / (4 * Math.tan(HALF_H) * Math.tan(HALF_V));
            seen.add(new Sighting(t.id, Math.toDegrees(tx), Math.toDegrees(ty), area, inTag(t, x, y)));
        }
        return seen;
    }

    // Limelight target space: Z out of the printed face, Y down (minus the tag's top-edge vector),
    // X = n x down, to the right as seen when facing the tag. Origin at the tag centre.
    private static double[] inTag(PhysicsBridge.Tag t, double x, double y) {
        double[] z = t.n, down = {-t.u[0], -t.u[1], -t.u[2]};
        double[] right = {z[1] * down[2] - z[2] * down[1], z[2] * down[0] - z[0] * down[2], z[0] * down[1] - z[1] * down[0]};
        double[] d = {x - t.c[0], y - t.c[1], -t.c[2]};
        return new double[] {dot(d, right), dot(d, down), dot(d, z)};
    }

    private static double dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }
}
