package org.codeblooded.ftcodesim.simulator;

import biobuzz.station.StationMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import java.util.ArrayList;
import java.util.List;

/** The only adapter needing package access to FTCodeSim 0.3.1's annotation registry. */
public final class SimSession {
    private SimSession() {}

    public static List<StationMode> modes() {
        OpModeRegister registry = new OpModeRegister();
        List<StationMode> modes = new ArrayList<>();
        for (Class<? extends OpMode> type : registry.opmodes) {
            modes.add(new StationMode(type, registry.toPacket(type)));
        }
        modes.sort(StationMode.ORDER);
        return modes;
    }
}
