package biobuzz.station;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.codeblooded.ftcodesim.driverstation.packets.InitOpModePacket;
import java.util.Comparator;

/** Keep the class identity even for repeated display names in different groups. */
public final class StationMode {
    public static final Comparator<StationMode> ORDER = Comparator
            .comparing((StationMode m) -> m.group, String.CASE_INSENSITIVE_ORDER)
            .thenComparing(m -> m.name, String.CASE_INSENSITIVE_ORDER)
            .thenComparing(m -> m.type.getName());

    final String name, group, next;
    final boolean auto;
    final Class<? extends OpMode> type;

    public StationMode(Class<? extends OpMode> type, InitOpModePacket packet) {
        this.type = type;
        name = packet.name;
        group = packet.group;
        auto = packet.type == InitOpModePacket.Type.AUTO;
        Autonomous a = type.getAnnotation(Autonomous.class);
        next = a == null ? "" : a.preselectTeleOp();
    }
}
