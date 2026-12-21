package biobuzz;

import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.ShooterConfig;
import org.firstinspires.ftc.teamcode.robot.Turret;
import org.junit.Test;

import java.util.Locale;

/** A short isolated step response using the team's real controller and its SDK clock. */
public class TurretBench {
    @Test public void sweep() throws Exception {
        Scenario scenario = Scenario.load();
        Rig r = new Rig(scenario);
        RobotHardware hw = new RobotHardware();
        hw.init(r.map);
        Turret controller = new Turret(hw.turretServo, hw.turretServo2, hw.turretEncoder, hw.turretHallEffect);
        double[] originalVector = ShooterConfig.pollenElementVelocity;
        double heading = ShooterConfig.currentRobotHeading;
        double turn = ShooterConfig.currentRobotAngularVel;
        try {
            // Only this bench supplies the moving target. The normal runs get it from the OpMode.
            ShooterConfig.currentRobotHeading = ShooterConfig.currentRobotAngularVel = 0;
            ShooterConfig.pollenElementVelocity = new double[]{0, 1400, .9};
            controller.updateTurret();
            if (!r.turret.hall() || !controller.getTurretState().name().equals("AIMING")) {
                throw new IllegalArgumentException("The 90 degree bench needs turretStart=0 and missingHall=false");
            }
            double ready = Double.NaN, reached = Double.NaN, peak = 0;
            double low = Double.POSITIVE_INFINITY, high = Double.NEGATIVE_INFINITY;
            double trackingError = 0;
            int samples = 0;
            long start = System.nanoTime(), last = start;
            while (true) {
                long now = System.nanoTime();
                double t = (now - start) * 1e-9;
                r.update((now - last) * 1e-9);
                last = now;
                if (t >= 3) break;
                double target = 90 + 60 * Math.max(0, t - 2);
                double radians = Math.toRadians(target);
                ShooterConfig.pollenElementVelocity[0] = 1400 * Math.cos(radians);
                ShooterConfig.pollenElementVelocity[1] = 1400 * Math.sin(radians);
                controller.updateTurret();
                double yaw = r.turret.ticks / TurretAxis.TICKS_PER_DEG;
                if (t < 2) {
                    if (Double.isNaN(ready) && controller.goodTurretConfig()) ready = t;
                    if (Double.isNaN(reached) && Math.abs(yaw - 90) <= 1) reached = t;
                    peak = Math.max(peak, yaw);
                    if (t >= 1.5) {
                        low = Math.min(low, yaw);
                        high = Math.max(high, yaw);
                    }
                } else if (t >= 2.25) {
                    trackingError += target - yaw;
                    samples++;
                }
                Thread.sleep(10);
            }
            System.out.printf(Locale.ROOT, "90 deg step    controller ready %s    shaft within 1 deg %s    overshoot %.1f deg%n",
                    time(ready), time(reached), Math.max(0, peak - 90));
            System.out.printf(Locale.ROOT, "Final 0.5 s of hold    %.1f to %.1f deg    swing %.1f deg%n",
                    low, high, high - low);
            System.out.printf(Locale.ROOT, "Target moving at 60 deg/s    mean lag %+.1f deg    encoder shift %+.1f deg%n",
                    trackingError / samples, r.turret.slipDegrees);
        } finally {
            ShooterConfig.pollenElementVelocity = originalVector;
            ShooterConfig.currentRobotHeading = heading;
            ShooterConfig.currentRobotAngularVel = turn;
            r.map.reset();
        }
    }

    private static String time(double seconds) {
        return Double.isNaN(seconds) ? "never in 2 s" : String.format(Locale.ROOT, "%.2f s", seconds);
    }
}
