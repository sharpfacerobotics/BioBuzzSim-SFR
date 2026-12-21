package biobuzz;

/** Full-speed transport times. Use one observed burst per run for repeatability. */
final class FeedTiming {
    // First visible rising pollen in 3_tip.MOV, in seconds from the beginning of the clip.
    // Only differences between timestamps are observable. See CALIBRATION.md.
    private static final double[][] RELEASES = {
            {5.6683, 5.8017, 6.2683, 6.3683},
            {35.1783, 35.2783, 35.6800, 35.8800},
            {61.3883, 61.5550, 61.9550, 62.2550},
            {100.3017, 100.6017, 100.7350, 101.3017},
            {115.7067, 116.2083, 116.5083, 116.8083}
    };
    final int burst;
    final double seconds;
    private final double[] delays = new double[PollenFlow.CAPACITY];

    FeedTiming(int burst, double uniformSeconds) {
        if (burst < 0 || burst > RELEASES.length) throw new IllegalArgumentException("burst must be 0..5");
        this.burst = burst;
        if (burst == 0) {
            java.util.Arrays.fill(delays, uniformSeconds / delays.length);
            seconds = uniformSeconds;
        } else {
            double[] times = RELEASES[burst - 1];
            // Unseen command-to-first-exit delay estimated from the team's 0.7 s continuous feed.
            delays[0] = 0.7 / delays.length;
            for (int i = 1; i < delays.length; i++) delays[i] = times[i] - times[i - 1];
            seconds = delays[0] + times[times.length - 1] - times[0];
        }
    }

    double delay(int index) {
        return delays[index];
    }
}
