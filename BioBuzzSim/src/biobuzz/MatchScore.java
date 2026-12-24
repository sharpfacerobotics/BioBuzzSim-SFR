package biobuzz;

import org.firstinspires.ftc.teamcode.robot.RobotConfig.AllianceColor;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

/**
 * End-of-period projection for one simulated robot. FIRST BIOBUZZ manual §§9.2 and 10.5.
 * Field positions are FTC metres. No penalties, referee decisions, other robots or RP.
 */
final class MatchScore {
    private static final double WALL = 1.8288, HALF_ROBOT = .2032;
    private static final double[][] FLOWERS = {{-1.7282,-.5942},{-.5942,1.7282},{1.7282,.5942},{.5942,-1.7282}};
    final Side red = new Side(), blue = new Side();
    private boolean auto, moved;
    private AllianceColor alliance;
    private double startX, startY;
    private final Bin[] flowers = {new Bin(), new Bin(), new Bin(), new Bin()};

    static final class Side {
        int tips, cellPollen, cellNectar, garden, flowers, bottom, autoRobot, telePark;
        int total(boolean auto) {
            int end = 2 * (cellPollen + cellNectar + flowers) + 5 * bottom + garden + telePark;
            return 20 * tips + autoRobot + (auto ? 0 : end);
        }
    }

    private static final class Bin {
        int count;
        double lowest, highest;
        Side bottom, owner;
        void reset() {
            count = 0;
            bottom = owner = null;
            lowest = Double.POSITIVE_INFINITY;
            highest = Double.NEGATIVE_INFINITY;
        }
    }

    void begin(boolean autonomous, AllianceColor color, boolean carryAuto) {
        auto = autonomous;
        alliance = color;
        if (!carryAuto) red.autoRobot = blue.autoRobot = 0;
        red.telePark = blue.telePark = 0;
        moved = false;
        startX = Double.NaN;
    }

    // Separating axes of the loading rectangle and the rotated square drivetrain.
    // Tape edges measured on AdvantageScope's 2026-27 FTC field, mirrored for red.
    static boolean parked(double x, double y, double heading) {
        double dx = x - .895425, dy = y - (WALL + 1.50117) / 2;
        double hx = .28819, hy = (WALL - 1.50117) / 2;
        double c = Math.cos(heading), s = Math.sin(heading);
        double a = Math.abs(c), b = Math.abs(s), span = HALF_ROBOT * (a + b);
        return Math.abs(dx) <= hx + span && Math.abs(dy) <= hy + span
                && Math.abs(c*dx + s*dy) <= HALF_ROBOT + hx*a + hy*b
                && Math.abs(-s*dx + c*dy) <= HALF_ROBOT + hx*b + hy*a;
    }

    // A ball partly over the two-inch tape qualifies, including at a corner.
    private static boolean garden(double x, double y, double r) {
        double dx = Math.max(0, Math.abs(x + 1.755166) - .0254);
        double dy = Math.max(0, Math.abs(y - 1.492378) - .28819);
        return dx*dx + dy*dy <= r*r;
    }

    static Pose3d[] restingFlowers() {
        Pose3d[] poses = new Pose3d[FLOWERS.length];
        for (int i=0; i<poses.length; i++) poses[i] = new Pose3d(FLOWERS[i][0],FLOWERS[i][1],0,Rotation3d.kZero);
        return poses;
    }

    private void count(Pose3d[] pieces, double radius, Side nectar, Pose3d[] mounts) {
        for (Pose3d p : pieces) {
            double x = p.getX(), y = p.getY(), z = p.getZ();
            if (garden(x,y,radius)) blue.garden++;
            if (garden(-x,-y,radius)) red.garden++;
            // Approximate cylindrical scoring volume between the middle and upper rings.
            for (int i = 0; i < mounts.length; i++) {
                if (Math.abs(x-mounts[i].getX()) > .25 || Math.abs(y-mounts[i].getY()) > .25) continue;
                Pose3d local = p.relativeTo(mounts[i]);
                z = local.getZ();
                double dz = Math.max(0, Math.max(.100 - z, z - .536));
                double dr = Math.max(0, Math.hypot(local.getX(),local.getY()) - .05075);
                if (dr*dr + dz*dz > radius*radius) continue;
                Bin bin = flowers[i];
                bin.count++;
                if (nectar != null) {
                    if (z < bin.lowest) { bin.lowest = z; bin.bottom = nectar; }
                    if (z > bin.highest) { bin.highest = z; bin.owner = nectar; }
                }
            }
        }
    }

    void update(double x, double y, double heading, Pose3d[] pollen, Pose3d[] redNectar, Pose3d[] blueNectar) {
        update(x, y, heading, pollen, redNectar, blueNectar, restingFlowers());
    }

    void update(double x, double y, double heading, Pose3d[] pollen, Pose3d[] redNectar, Pose3d[] blueNectar, Pose3d[] mounts) {
        if (Double.isNaN(startX)) { startX = x; startY = y; }
        moved |= Math.hypot(x - startX, y - startY) > .005;
        if (alliance != null) {
            boolean isBlue = alliance == AllianceColor.BLUE;
            Side us = isBlue ? blue : red;
            int park = parked(isBlue ? x : -x, isBlue ? y : -y, heading) ? 5 : 0;
            double span = HALF_ROBOT * (Math.abs(Math.cos(heading)) + Math.abs(Math.sin(heading)));
            boolean clear = Math.max(Math.abs(x), Math.abs(y)) + span < WALL - .001;
            if (auto) us.autoRobot = moved ? park + (clear ? 3 : 0) : 0;
            else us.telePark = park;
        }
        red.flowers = blue.flowers = red.bottom = blue.bottom = red.garden = blue.garden = 0;
        for (Bin b : flowers) b.reset();
        count(pollen, .0355, null, mounts);
        count(redNectar, .0455, red, mounts);
        count(blueNectar, .0455, blue, mounts);
        for (Bin b : flowers) {
            if (b.owner != null) b.owner.flowers += b.count;
            if (b.bottom != null) b.bottom.bottom++;
        }
    }

    void log() {
        Logger.recordOutput("BioBuzz/Score/period", auto ? "AUTO" : "TELEOP");
        log("BioBuzz/Score/Red/", red);
        log("BioBuzz/Score/Blue/", blue);
    }

    private void log(String key, Side side) {
        Logger.recordOutput(key + "projectedPoints", (double) side.total(auto));
        Logger.recordOutput(key + "autoRobotPoints", (double) side.autoRobot);
        Logger.recordOutput(key + "teleParkPoints", (double) side.telePark);
        Logger.recordOutput(key + "tipPoints", 20.0 * side.tips);
        Logger.recordOutput(key + "cellPollen", (double) side.cellPollen);
        Logger.recordOutput(key + "cellNectar", (double) side.cellNectar);
        Logger.recordOutput(key + "gardenPieces", (double) side.garden);
        Logger.recordOutput(key + "ownedFlowerPieces", (double) side.flowers);
        Logger.recordOutput(key + "bottomBonuses", (double) side.bottom);
    }
}
