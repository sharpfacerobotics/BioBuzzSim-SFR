package biobuzz;

import java.util.Random;
import java.util.concurrent.ThreadLocalRandom;

/** One draw per piece. A trigger pause, logger sample or physics substep cannot reroll the shot. */
final class ShotModel {
    final int seed;
    private final Random random;
    private final Scenario scenario;
    double feedScale;
    double speedScale = 1, elevation, lastDelay;

    ShotModel(Scenario scenario) {
        this.scenario = scenario;
        seed = scenario.shotSeed == 0 ? ThreadLocalRandom.current().nextInt(1, Integer.MAX_VALUE) : scenario.shotSeed;
        random = new Random(seed);
        elevation = scenario.exitAngle;
        feedScale = 1 + offset(scenario.feedSpreadPercent) / 100;
    }

    private double offset(double spread) {
        return spread * Math.max(-2.5, Math.min(2.5, random.nextGaussian()));
    }

    void exit(double delay) {
        lastDelay = delay;
        speedScale = 1 + offset(scenario.speedSpreadPercent) / 100;
        elevation = Math.max(0, Math.min(90, scenario.exitAngle + offset(scenario.pitchSpreadDegrees)));
        feedScale = 1 + offset(scenario.feedSpreadPercent) / 100;
    }
}
