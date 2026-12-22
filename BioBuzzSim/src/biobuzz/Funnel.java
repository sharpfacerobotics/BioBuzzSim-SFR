package biobuzz;

import java.util.List;

/** Planar ball contacts at roller height. X is forward, Y is left, units are metres. */
final class Funnel {
    static final double RADIUS = .0355, BALL = 2 * RADIUS, FRONT = .2032;
    private static final double NECK_X = .120, HALF_OPENING = .127;
    private final double halfNeck, angle, friction, parkedX;
    private boolean wedging, injected;

    Funnel(Scenario s) {
        halfNeck = .0005 * s.funnelNeckMm;
        angle = Math.toRadians(s.funnelAngleDegrees);
        friction = s.funnelFriction;
        parkedX = FRONT - RADIUS + s.mouthExposureMm * .001;
    }

    void reset() { wedging = injected = false; }

    // Offset a guide inward along its normal by the ball radius. The straight
    // neck and the intake plates bound the taper at either end.
    private double guide(double x) {
        return Math.max(halfNeck - RADIUS, Math.min(HALF_OPENING - RADIUS,
                halfNeck + (x - NECK_X) * Math.tan(angle) - RADIUS / Math.cos(angle)));
    }

    private double archX() {
        return Math.min(FRONT, NECK_X + (RADIUS + RADIUS / Math.cos(angle) - halfNeck) / Math.tan(angle));
    }

    // Both guides and the ball-to-ball contact must sustain the arch. For a
    // staggered arrival the extra angle consumes part of the friction cone.
    boolean wedges(double[] a, double[] b) {
        if (halfNeck >= BALL || Math.abs(a[1]-b[1]) < RADIUS) return false;
        double stagger = Math.abs(a[0]-b[0]);
        return stagger < BALL && angle + Math.asin(stagger / BALL) < 2 * Math.atan(friction);
    }

    /** Only called for pieces simultaneously gripped in one physics substep. */
    void pair(List<double[]> mouth, PollenFlow flow) {
        boolean force = !injected && flow.scenario.jamOnPickup == flow.collected + 1;
        wedging = force || wedges(mouth.get(0), mouth.get(1));
        if (force) injected = true;
    }

    boolean enteringPair() { return wedging; }

    // Position and velocity of an individual ball. Roller traction limits both
    // the acceleration and the free speed. Brake before reaching the target.
    private static void pull(double[] p, double x, double y, double h, double power) {
        double dx = x-p[0], dy = y-p[1], dz = RADIUS-p[2];
        double distance = Math.sqrt(dx*dx + dy*dy + dz*dz);
        double speed = Math.min(.78 * power, Math.sqrt(2 * 14 * distance));
        double k = Math.min(24, speed / Math.max(1e-9, distance));
        double ax = k*dx - p[3], ay = k*dy - p[4], az = k*dz - p[5];
        double f = Math.min(1, 18*h / Math.max(1e-9, Math.sqrt(ax*ax + ay*ay + az*az)));
        p[3] += ax*f;
        p[4] += ay*f;
        p[5] += az*f;
        for (int i=0; i<3; i++) p[i] += h*p[i+3];
    }

    private void constrain(double[] p) {
        double side = Math.signum(p[1]), limit = guide(p[0]);
        if (Math.abs(p[1]) <= limit) return;
        p[1] = side * limit;
        if (side*p[4] > 0) p[4] = 0;
    }

    // Equal-mass inelastic contact. Preserve tangential motion and remove only
    // closing speed. A captured ball cannot push one already inside the queue.
    private static void separate(double[] a, double[] b, boolean fixedFirst) {
        double x = a[0]-b[0], y = a[1]-b[1], distance = Math.hypot(x, y);
        if (distance >= BALL) return;
        double nx = distance < 1e-9 ? 0 : x/distance, ny = distance < 1e-9 ? 1 : y/distance;
        double overlap = BALL-distance;
        double closing = Math.min(0, (a[3]-b[3])*nx + (a[4]-b[4])*ny);
        double share = fixedFirst ? 0 : .5;
        a[0] += share*nx*overlap;
        a[1] += share*ny*overlap;
        a[3] -= share*nx*closing;
        a[4] -= share*ny*closing;
        b[0] -= (1-share)*nx*overlap;
        b[1] -= (1-share)*ny*overlap;
        b[3] += (1-share)*nx*closing;
        b[4] += (1-share)*ny*closing;
    }

    void step(List<double[]> mouth, PollenFlow flow, double power, double dt) {
        boolean pair = mouth.size() == 2;
        if (!pair) wedging = false;
        if (mouth.isEmpty() || flow.jammed || power < 0) return;
        double[] a = mouth.get(0), b = pair ? mouth.get(1) : null;
        double side = pair && a[1] < b[1] ? -1 : 1;
        double x = pair ? Math.max(parkedX, archX()) : parkedX;
        if (wedging) x = archX();
        double y = pair ? side * Math.min(wedging ? RADIUS : .039, guide(x)) : 0;
        while (dt > 0) {
            double h = Math.min(.005, dt);
            dt -= h;
            pull(a, x, y, h, power);
            constrain(a);
            if (!pair) continue;
            pull(b, x, -y, h, power);
            constrain(b);
            double[] lead = PollenScene.entering(a, flow);
            separate(lead, b, lead != a);
            if (wedging && Math.max(a[0], b[0]) <= x + .002 &&
                    Math.hypot(a[0]-b[0], a[1]-b[1]) <= BALL + .003) {
                flow.jam();
                return;
            }
        }
    }
}
