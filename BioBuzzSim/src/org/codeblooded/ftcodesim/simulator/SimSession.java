package org.codeblooded.ftcodesim.simulator;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

/** Only this adapter needs package access to FTCodeSim 0.3.1's live OpMode. */
public final class SimSession {
    private SimSession() {}

    public static OpMode current(FTCodeSim sim) {
        OpModeLifecycle lifecycle = sim.opModeLifecycle;
        return lifecycle == null ? null : lifecycle.opMode;
    }

    public static void stop(FTCodeSim sim) {
        OpModeLifecycle lifecycle = sim.opModeLifecycle;
        if (lifecycle != null) lifecycle.isStopped = true;
    }
}
