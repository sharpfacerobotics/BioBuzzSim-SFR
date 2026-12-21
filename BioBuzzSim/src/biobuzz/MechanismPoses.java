package biobuzz;

import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

/** Robot-relative metres in the order of assets/build_robot.py and the AdvantageScope config.
 * A component's zeroedPosition translates its GLB by minus the corresponding axle center.
 */
final class MechanismPoses {
    static final double PIVOT_X = -.050880;
    static final double RELEASE_Z = .298903;

    static double yaw(Rig r) {
        return Math.toRadians(r.turret.ticks / TurretAxis.TICKS_PER_DEG);
    }

    static Pose3d[] sample(Rig r) {
        double yaw = yaw(r);
        double trigger = r.trigger.shaftRadians();
        // The flywheel axle must orbit with the turret as well as spin on its own Y axis.
        double dx = -.102546 - PIVOT_X, dy = -.000904;
        return new Pose3d[] {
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
                axle(-.0939, .21715, -trigger)
        };
    }

    private static Pose3d axle(double x, double z, double pitch) {
        return new Pose3d(x, 0, z, new Rotation3d(0, pitch, 0));
    }
}
