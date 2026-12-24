package biobuzz;

/**
 * Four positions inside the funnel. Keep physical truth independent of Storage.setAmt/resetAmt.
 * Transport produces active-low pulses. Storage owns edge detection and its own real-time debounce.
 */
final class PollenFlow {
    static final int CAPACITY = 4;
    static final double PULSE = 0.055;
    final Scenario scenario;
    final PollenField field;
    final ShotModel shots;
    int count, collected, exited, ejected, coldFeeds;
    double queuePulse, exitPulse;
    private double pickup, feed, reverse;
    private int nextExit;
    boolean jammed;
    int jams;
    private double clearing;
    private int lastSource = -1;

    PollenFlow(Scenario scenario, PollenField field, int preload) {
        this.scenario = scenario;
        this.field = field;
        shots = new ShotModel(scenario);
        count = preload;
        field.scene.start(preload);
    }

    int pickupSource() { return lastSource; }
    double pickupProgress() { return Math.max(0, Math.min(1, pickup * CAPACITY / scenario.pickupSeconds)); }
    private double feedDelay() { return scenario.feed.delay(nextExit) * shots.feedScale; }
    double feedProgress() { return Math.max(0, Math.min(1, feed / feedDelay())); }
    double reverseProgress() { return Math.max(0, Math.min(1, reverse * CAPACITY / scenario.pickupSeconds)); }

    boolean queueBlocked() {
        return scenario.beams == Scenario.Beams.QUEUE_STUCK ||
                (scenario.beams != Scenario.Beams.MISSING && queuePulse > 0);
    }

    boolean exitBlocked() {
        return scenario.beams == Scenario.Beams.EXIT_STUCK ||
                (scenario.beams != Scenario.Beams.MISSING && exitPulse > 0);
    }

    /** Stall the rollers until the robot reverses for jamClearSeconds. */
    void jam() {
        if (jammed) return;
        jammed = true;
        clearing = 0;
        jams++;
    }

    // One small timestep, max 20 ms. Return true when a piece crosses the exit.
    boolean step(double dt, int source, double intake, double triggerTicksPerSec, double flywheelTicksPerSec) {
        queuePulse = Math.max(0, queuePulse - dt);
        exitPulse = Math.max(0, exitPulse - dt);
        if (lastSource != source) pickup = 0;
        lastSource = source;

        if (jammed) {
            clearing = intake < -.05 ? clearing + dt : 0;
            if (clearing + 1e-9 >= scenario.jamClearSeconds) {
                jammed = false;
                pickup = 0;
                return false;
            }
            // A blocked intake cannot add a beam edge. Pieces beyond the jam can still fire.
            if (triggerTicksPerSec <= 0) return false;
        }
        if (intake < -0.05 && !jammed) {
            // Back a partly transferred ball out along its path before the
            // rollers can eject it or start reversing the next queued ball.
            if (scenario.physics == Scenario.Physics.BRIDGE && pickup > 0) {
                pickup = Math.max(0, pickup + intake * dt);
                return false;
            }
            pickup = feed = 0;
            nextExit = 0;
            if (count > 0) {
                reverse += -intake * dt;
                if (reverse + 1e-9 >= scenario.pickupSeconds / CAPACITY) {
                    reverse -= scenario.pickupSeconds / CAPACITY;
                    count--;
                    ejected++;
                    if (count == 0) reverse = 0;
                    queuePulse = PULSE;
                }
            }
            return false;
        }
        reverse = 0;
        if (triggerTicksPerSec < 0) {
            feed = 0;
            nextExit = 0;
        }
        // The two roller sets run independently. A slot freed by this exit
        // is available to the intake on the next substep.
        boolean room = count < CAPACITY;
        boolean fired = false;
        if (triggerTicksPerSec > 0 && count > 0) {
            feed += dt * Math.min(1, triggerTicksPerSec / 2380.0);
            double delay = feedDelay();
            if (feed + 1e-9 >= delay) {
                shots.exit(delay);
                feed -= delay;
                // The measured cadence covers four pieces. Repeat it for
                // a continuous stream without requiring a trigger release.
                nextExit = (nextExit + 1) % CAPACITY;
                count--;
                exited++;
                if (count == 0) {
                    feed = 0;
                    nextExit = 0;
                }
                if (flywheelTicksPerSec < 1) coldFeeds++;
                exitPulse = PULSE;
                fired = true;
            }
        }
        if (!jammed && intake > 0.05 && triggerTicksPerSec >= 0 && source >= 0 && room) {
            pickup += dt * intake;
            if (pickup + 1e-9 >= scenario.pickupSeconds / CAPACITY) {
                pickup -= scenario.pickupSeconds / CAPACITY;
                field.take(source);
                // Replenishing the back must not reset a shot in progress.
                if (triggerTicksPerSec == 0 && feed == 0) nextExit = 0;
                count++;
                collected++;
                if (count == CAPACITY || (source < field.remaining.length && field.remaining[source] == 0)) pickup = 0;
                queuePulse = PULSE;
            }
        } else if (scenario.physics != Scenario.Physics.BRIDGE || source < 0) {
            // A captured ball stays between the rollers during a pause.
            pickup = 0;
        }
        return fired;
    }
}
