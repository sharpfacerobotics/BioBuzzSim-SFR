package biobuzz;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

import java.util.ArrayList;
import java.util.List;

/** Display state only. Physical pickups, exits and reverse ejections come from PollenFlow.
 * The flight model has no knowledge of the target, scoring, readiness or Storage count.
 */
final class PollenScene {
    private static final double RADIUS = .03556;
    private static final double GRAVITY = 9.81;
    private static final double INCH = 1 / 39.37; // match FTCodeSim's toFtcCoords
    // Robot-relative X and Z, from trigger exit back along the feed path to the mouth.
    private static final double[][] PATH = {
            {MechanismPoses.PIVOT_X, .213}, {-.043, .139}, {.007, .084},
            {.079, .061}, {.151, .045}, {.265, RADIUS}
    };
    private final List<Flight> released = new ArrayList<>();
    private int preloads = -1;
    private int rackSide;

    void start(int preload) {
        if (preloads < 0) preloads = preload;
    }

    void advance(double dt) {
        for (Flight flight : released) flight.advance(dt);
    }

    private static Pose3d at(double x, double y, double z) {
        return new Pose3d(x, y, z, Rotation3d.kZero);
    }

    private static Pose3d onRobot(MotionVector pose, double x, double z) {
        return at(pose.x + x * Math.cos(pose.theta), pose.y + x * Math.sin(pose.theta), z);
    }

    private static Pose3d muzzle(MotionVector robot, double yaw) {
        Pose3d center = onRobot(robot, MechanismPoses.PIVOT_X, MechanismPoses.RELEASE_Z);
        return at(center.getX() + .020 * Math.cos(yaw), center.getY() + .020 * Math.sin(yaw), center.getZ());
    }

    private static Pose3d interpolate(Pose3d a, Pose3d b, double t) {
        return at(a.getX() + (b.getX()-a.getX())*t, a.getY() + (b.getY()-a.getY())*t,
                a.getZ() + (b.getZ()-a.getZ())*t);
    }

    private static Pose3d path(MotionVector robot, double index) {
        int slot = Math.min((int) index, PATH.length - 2);
        double[] a = PATH[slot], b = PATH[slot + 1];
        return onRobot(robot, a[0] + (b[0]-a[0])*(index-slot), a[1] + (b[1]-a[1])*(index-slot));
    }

    void release(Rig r, boolean reverse) {
        double[] v = launch(r, reverse);
        released.add(new Flight(at(v[0], v[1], v[2]), v[3], v[4], v[5], r.scenario.dragPerMeter));
        // The bench has unlimited supply. Bound its display history for long driver sessions.
        if (r.scenario.supply == Scenario.Supply.BENCH && released.size() > 40) released.remove(0);
    }

    /** Field-frame {x, y, z, vx, vy, vz, wx, wy} of a piece leaving the muzzle, or the mouth when reversing. */
    static double[] launch(Rig r, boolean reverse) {
        MotionVector pose = r.drive.getPosition().toFtcCoords(), velocity = r.drive.getVelocity();
        double yaw = pose.theta + (reverse ? 0 : MechanismPoses.yaw(r));
        Pose3d initial = reverse ? path(pose, 5) : muzzle(pose, yaw);
        double angle = Math.toRadians(r.flow.shots.elevation);
        double speed = r.flywheel.launchSpeed() * r.flow.shots.speedScale;
        double horizontal = reverse ? .65 : speed * Math.cos(angle);
        double vertical = reverse ? .38 : speed * Math.sin(angle);
        // Inherit chassis translation, rotation around the chassis and rotation around the turret.
        double vx = -velocity.y * INCH - velocity.theta * (initial.getY() - pose.y);
        double vy = velocity.x * INCH + velocity.theta * (initial.getX() - pose.x);
        double tangent = reverse ? 0 : .020 * Math.toRadians(r.turret.ticksPerSecond / TurretAxis.TICKS_PER_DEG);
        // The wheel contacts the back of the ball and the fixed guide contacts the front.
        double spin = reverse ? 0 : r.scenario.spinRatio * speed / .0355;
        return new double[] {initial.getX(), initial.getY(), initial.getZ(),
                vx + horizontal*Math.cos(yaw) - tangent*Math.sin(yaw),
                vy + horizontal*Math.sin(yaw) + tangent*Math.cos(yaw), vertical, -spin*Math.sin(yaw), spin*Math.cos(yaw)};
    }

    private static final class Flight {
        final double drag;
        double vx, vy, vz;
        boolean landed;
        Pose3d pose;

        Flight(Pose3d initial, double vx, double vy, double vz, double drag) {
            pose = initial;
            this.vx = vx;
            this.vy = vy;
            this.vz = vz;
            this.drag = drag;
        }

        void advance(double dt) {
            if (landed) return;
            double x = pose.getX(), y = pose.getY(), z = pose.getZ();
            while (dt > 0) {
                double h = Math.min(dt, .005);
                double k = drag * Math.sqrt(vx*vx + vy*vy + vz*vz);
                double ax = -k*vx, ay = -k*vy, az = -GRAVITY - k*vz;
                double dz = h * (vz + .5*h*az);
                landed = dz < 0 && z + dz <= RADIUS;
                double fraction = landed ? (RADIUS-z) / dz : 1;
                x += fraction * h * (vx + .5*h*ax);
                y += fraction * h * (vy + .5*h*ay);
                z += fraction * dz;
                if (landed) break;
                vx += h*ax;
                vy += h*ay;
                vz += h*az;
                dt -= h;
            }
            pose = at(x, y, landed ? RADIUS : z);
        }
    }

    // Starting positions measured from AdvantageScope's 2026-27 FTC field. Native FTC
    // coordinates are (GLB Z, GLB X, GLB Y) after the center-rotated field transform.
    private static Pose3d staged(int zone, int index, double drop) {
        if (zone >= 4) {
            int side = zone == 4 ? 1 : -1;
            return at(side*1.7596, -side*(1.5393 + index*.07344), RADIUS);
        }
        double height = RADIUS + .0734 * (index - drop);
        switch (zone) {
            case 0: return at(-1.7282, -.5942, height);
            case 1: return at(-.5942, 1.7282, height);
            case 2: return at(1.7282, .5942, height);
            default: return at(.5942, -1.7282, height);
        }
    }

    Pose3d[] pollen(Rig rig) {
        PollenFlow flow = rig.flow;
        MotionVector robot = rig.drive.getPosition().toFtcCoords();
        List<Pose3d> all = new ArrayList<>(40);
        double pickup = flow.pickupProgress();
        if (rig.scenario.supply == Scenario.Supply.FIELD) {
            // Publishing any game piece hides the field's default pieces. Include the sidelines.
            if (rackSide == 0) rackSide = robot.y >= 0 ? 1 : -1;
            for (int side = -1; side <= 1; side += 2) {
                for (int j = side == rackSide ? preloads : 0; j < 8; j++)
                    all.add(at(side*(.6708 + j*.07112), side*1.8555, .0209));
            }
            for (int zone = 0; zone < flow.field.remaining.length; zone++) {
                int remaining = flow.field.remaining[zone];
                double p = flow.pickupSource() == zone ? pickup : 0;
                for (int j = 0; j < remaining; j++) {
                    int index = zone < 4 ? j : j + 4 - remaining;
                    Pose3d piece = staged(zone, index, j == 0 ? 0 : p);
                    if (j == 0 && p > 0) piece = collect(robot, piece, p, flow);
                    all.add(piece);
                }
            }
        } else if (rig.scenario.supply == Scenario.Supply.BENCH && pickup > 0) {
            all.add(collect(robot, onRobot(robot, .30, RADIUS), pickup, flow));
        }
        addCarried(rig, robot, all);
        for (Flight flight : released) all.add(flight.pose);
        return all.toArray(new Pose3d[0]);
    }

    static Pose3d waiting(MotionVector robot, double[] p) {
        return at(robot.x + p[0]*Math.cos(robot.theta) - p[1]*Math.sin(robot.theta),
                robot.y + p[0]*Math.sin(robot.theta) + p[1]*Math.cos(robot.theta), p[2]);
    }

    /** Pieces in the funnel and the mouth. physics=BRIDGE adds them to the helper's free pieces. */
    static Pose3d[] carried(Rig rig) {
        List<Pose3d> all = new ArrayList<>(PollenFlow.CAPACITY);
        MotionVector robot = rig.drive.getPosition().toFtcCoords();
        addCarried(rig, robot, all);
        for (int i = 0; i < rig.physics.mouth.size(); i++) {
            double[] p = rig.physics.mouth.get(i);
            all.add(waiting(robot, i == 0 ? entering(p, rig.flow) : p));
        }
        return all.toArray(new Pose3d[0]);
    }

    private static void addCarried(Rig rig, MotionVector robot, List<Pose3d> all) {
        PollenFlow flow = rig.flow;
        for (int j = 0; j < flow.count; j++) {
            double feed = flow.feedProgress();
            Pose3d piece;
            if (j == flow.count-1 && flow.reverseProgress() > 0) {
                piece = path(robot, j + (5-j)*flow.reverseProgress());
            } else if (j == 0) {
                piece = interpolate(path(robot, 0), muzzle(robot, robot.theta + MechanismPoses.yaw(rig)), feed);
            } else {
                piece = path(robot, j-feed);
            }
            all.add(piece);
        }
    }

    // Use the same advancing centre for contact with a following ball and for the display.
    static double[] entering(double[] p, PollenFlow flow) {
        if (flow.pickupProgress() <= 0 || flow.count >= PollenFlow.CAPACITY) return p;
        Pose3d local = collect(new MotionVector(0,0,0), at(p[0],p[1],p[2]), flow.pickupProgress(), flow);
        return new double[]{local.getX(), local.getY(), local.getZ(), 0, 0, 0};
    }

    private static Pose3d collect(MotionVector robot, Pose3d start, double p, PollenFlow flow) {
        double distance = p*p*(3-2*p);
        if (distance < .28) return interpolate(start, path(robot, 4), distance/.28);
        // Track the moving tail of the queue across a simultaneous shot.
        double slot = Math.max(0, flow.count - flow.feedProgress());
        return path(robot, 4 - (4-slot)*(distance-.28)/.72);
    }

    // Keep the native field's Nectar visible. Hive tipping is still a scenario input.
    static Pose3d[] nectar(boolean blue) {
        int side = blue ? 1 : -1;
        Pose3d[] pieces = new Pose3d[8];
        for (int i = 0; i < 3; i++) {
            pieces[i] = at(blue ? -.23499 : .23873, (blue ? .44166 : -.44124) + (i-1)*.09195, 1.27918);
            pieces[3+i] = at((i-1)*.09195, side*1.8688, .04644);
        }
        pieces[6] = at(-.04597, side*1.94843, .04644);
        pieces[7] = at(.04597, side*1.94843, .04644);
        return pieces;
    }
}
