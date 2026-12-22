package biobuzz;

/**
 * Do two POLLEN wedge side by side across the funnel? Dimensions are measured from the robot model in
 * assets/Robot_SFRBioBuzzSim.zip at ball height: walls 80 mm apart at the neck, flaring from x = 0.12 m
 * to the mouth at about 52 degrees from straight ahead on each side.
 */
final class Funnel {
    static final double WALL_ANGLE = Math.toRadians(52), BALL = .071;
    // Metres the leading piece has moved in per unit of pickup progress, from PollenScene's path.
    static final double TRAVEL = .18;

    private Funnel() { }

    /**
     * Two touching pieces hold each other up when the line through both wall contacts stays inside every
     * friction cone. With friction angle phi and the pair staggered by delta from exactly abreast, that is
     * wall angle + delta < 2 phi. A piece that arrived straight behind the other just follows it in.
     *
     * @param ahead,behind robot-relative {x, y, z} metres. @param progress 0..1 of the leading piece's pickup
     */
    static boolean wedges(double[] ahead, double progress, double[] behind, double friction) {
        if (friction <= 0 || Math.abs(ahead[1] - behind[1]) < BALL / 2) return false;
        double stagger = Math.abs(behind[0] - ahead[0] + progress * TRAVEL);
        if (stagger >= BALL) return false;
        return WALL_ANGLE + Math.asin(stagger / BALL) < 2 * Math.atan(friction);
    }
}
