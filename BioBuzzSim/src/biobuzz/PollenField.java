package biobuzz;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;

/** Approximate retrieval zones in the team's 141.5-inch Pedro frame. Each source is finite. */
final class PollenField {
    // The front side plates in the GLB are 254.66 mm apart. Allow edge contact with a 2.8" ball.
    static final double HALF_CAPTURE = 254.66 / 25.4 / 2 + 1.4;
    static final double[][] SOURCES = {
            {46.75, 139.5, 90}, {139.5, 94.75, 0}, {94.75, 2, -90}, {2, 46.75, 180},
            {7.5, 1.4, -90}, {134, 140.1, 90}
    };
    final int[] remaining = {4, 4, 4, 4, 4, 4};
    // Carried with the finite field across the Auto to TeleOp transition.
    final PollenScene scene = new PollenScene();
    private final Scenario.Supply supply;

    PollenField(Scenario.Supply supply) {
        this.supply = supply;
    }

    // -1 means no contact. Bench has a continuously replenished supply at the mouth.
    int contact(MotionVector pose, boolean deployed) {
        if (supply == Scenario.Supply.EMPTY) return -1;
        if (supply == Scenario.Supply.BENCH) return SOURCES.length;
        double c = Math.cos(pose.theta), s = Math.sin(pose.theta);
        for (int i = 0; i < SOURCES.length; i++) {
            if (remaining[i] == 0 || (i < 4 && !deployed)) continue;
            double[] source = SOURCES[i];
            if (Math.cos(pose.theta - Math.toRadians(source[2])) < 0.7) continue;
            double dx = source[0] - pose.x, dy = source[1] - pose.y;
            double forward = dx * c + dy * s;
            double lateral = dy * c - dx * s;
            if (forward >= 5 && forward <= 13 && Math.abs(lateral) <= HALF_CAPTURE) return i;
        }
        return -1;
    }

    void take(int source) {
        if (source < SOURCES.length) remaining[source]--;
    }
}
