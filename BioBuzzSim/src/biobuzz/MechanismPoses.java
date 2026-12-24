package biobuzz;

import org.firstinspires.ftc.teamcode.robot.Lights.LightColor;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

/** Robot-relative metres in the order of assets/build_robot.py and the AdvantageScope config.
 * A component's zeroedPosition translates its GLB by minus the corresponding axle center.
 */
final class MechanismPoses {
    static final double PIVOT_X = -.050880;
    static final double RELEASE_Z = .298903;

    static final int FIRST_WHEEL = 9, FIRST_LAMP = 13, FIRST_HIVE = 23, FIRST_WALL = 25;
    static final int FRAME = 37, FIRST_FLOWER = 38;
    private static final LightColor[] COLORS = { LightColor.RED, LightColor.ORANGE, LightColor.YELLOW,
            LightColor.SAGE, LightColor.GREEN, LightColor.AZURE, LightColor.BLUE, LightColor.INDIGO,
            LightColor.VIOLET, LightColor.WHITE };
    // The two lenses share a pivot between the 32 mm hole patterns on the intake cover.
    private static final Pose3d LIT = new Pose3d(.069881, 0, .227775, Rotation3d.kZero);
    private static final Pose3d DARK = new Pose3d(.069881, 0, .227775 - 4, Rotation3d.kZero);

    static LightColor color(double position) {
        for (LightColor c : COLORS) if (Math.abs(position - c.position) < .002) return c;
        return LightColor.OFF;
    }

    static double yaw(Rig r) {
        return Math.toRadians(r.turret.ticks / TurretAxis.TICKS_PER_DEG);
    }

    static Pose3d[] sample(Rig r) {
        double yaw = yaw(r);
        double trigger = r.trigger.shaftRadians();
        // The flywheel axle must orbit with the turret as well as spin on its own Y axis.
        double dx = -.102546 - PIVOT_X, dy = -.000904;
        double[] w = r.drive.wheelAngles;
        Pose3d[] moving = {
                new Pose3d(PIVOT_X, 0, 0, new Rotation3d(0, 0, yaw)),
                axle(.1111, .16968, Math.toRadians(-102) * (1 - r.ramp)),
                new Pose3d(PIVOT_X + dx * Math.cos(yaw) - dy * Math.sin(yaw),
                        dx * Math.sin(yaw) + dy * Math.cos(yaw), RELEASE_Z,
                        new Rotation3d(0, -r.flywheel.shaftRadians(), yaw)),
                axle(.1938, .09155, r.intake.shaftRadians()),
                axle(.1072, .11515, trigger),
                axle(.0619, .13865, trigger),
                axle(.0263, .17525, trigger),
                axle(-.0028, .21715, trigger),
                axle(-.0939, .21715, -trigger),
                wheel(.127745, .155157, .051997, w[0]),
                wheel(.127845, -.155283, .051997, w[1]),
                wheel(-.127819, .155157, .051933, w[2]),
                wheel(-.127792, -.155283, .051933, w[3])
        };
        Pose3d[] parts = java.util.Arrays.copyOf(moving, FIRST_FLOWER + 4);
        LightColor selected = color(r.lightPosition);
        for (int i = 0; i < COLORS.length; i++) parts[FIRST_LAMP+i] = COLORS[i] == selected ? LIT : DARK;
        double[] robot = PhysicsWorld.toFtc(r.drive.getPosition());
        double frameYaw = r.physics == null ? 0 : r.physics.frameYaw;
        Pose3d chassis = new Pose3d(robot[0], robot[1], 0, new Rotation3d(0,0,robot[2]));
        parts[FRAME] = new Pose3d(0,0,0,new Rotation3d(0,0,frameYaw)).relativeTo(chassis);
        Pose3d[] flowers = r.physics == null ? MatchScore.restingFlowers() : r.physics.flowers;
        for (int i=0; i<flowers.length; i++) parts[FIRST_FLOWER+i] = flowers[i].relativeTo(chassis);
        parts[FIRST_HIVE] = hive(robot, frameYaw, .32375, r.physics == null ? 0 : r.physics.blueAngle);
        parts[FIRST_HIVE+1] = hive(robot, frameYaw, -.32375, r.physics == null ? 0 : r.physics.redAngle);
        for (int i=0; i<12; i++) {
            parts[FIRST_WALL+i] = wall(robot, i, r.physics == null ? null : r.physics.walls[i]);
        }
        return parts;
    }

    // Each hinge is fixed in the frame's local axes. Compose the support
    // rotation before cancelling the robot heading for the Components source.
    static Pose3d hive(double[] robot, double frameYaw, double y, double angle) {
        double c = Math.cos(robot[2]), s = Math.sin(robot[2]);
        double dx = -Math.sin(frameYaw)*y - robot[0], dy = Math.cos(frameYaw)*y - robot[1];
        return new Pose3d(c*dx + s*dy, -s*dx + c*dy, 1.1165,
                new Rotation3d(0, -angle, frameYaw-robot[2]));
    }

    // Match assets/build_field.py and the FTC V1 perimeter CAD centers.
    static Pose3d wall(double[] robot, int i, double[] motion) {
        int side = i/3;
        double normal = side < 2 ? -1.803 : 1.803;
        double along = (i%3-1)*1.189;
        double dx = (side%2 == 0 ? normal : along) - robot[0];
        double dy = (side%2 == 0 ? along : normal) - robot[1];
        double yaw = -robot[2];
        if (motion != null) {
            dx += motion[0];
            dy += motion[1];
            yaw += motion[2];
        }
        double c = Math.cos(robot[2]), s = Math.sin(robot[2]);
        return new Pose3d(c*dx + s*dy, -s*dx + c*dy, 0, new Rotation3d(0,0,yaw));
    }

    private static Pose3d wheel(double x, double y, double z, double radians) {
        return new Pose3d(x, y, z, new Rotation3d(0, radians, 0));
    }

    private static Pose3d axle(double x, double z, double pitch) {
        return new Pose3d(x, 0, z, new Rotation3d(0, pitch, 0));
    }
}
