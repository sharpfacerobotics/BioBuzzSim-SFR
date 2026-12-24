package biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.robocol.TelemetryMessage;
import org.firstinspires.ftc.robotcore.internal.opmode.OpModeServices;

import java.lang.reflect.Field;

/** Bind each OpMode once, preserving the field and actual inventory across Auto -> TeleOp. */
final class Session {
    private final Rig rig;
    private OpMode last;
    private PollenFlow fromAuto;

    Session(Rig rig) {
        this.rig = rig;
    }

    void attach(OpMode mode, Runnable stop) {
        if (mode == null || mode == last) return;
        last = mode;
        boolean auto = mode.getClass().isAnnotationPresent(Autonomous.class);
        rig.signals.observe(mode);
        if (!auto && fromAuto != null) {
            rig.flow = new PollenFlow(rig.scenario, fromAuto.field, fromAuto.count);
            if (fromAuto.jammed) {
                rig.flow.jam();
                rig.intake.blocked = true;
            }
        } else {
            int preload = rig.scenario.preload;
            rig.flow = new PollenFlow(rig.scenario, new PollenField(rig.scenario.supply),
                    preload >= 0 ? preload : auto ? 4 : 0);
            if (rig.physics != null) rig.physics.newMatch();
        }
        if (rig.physics != null) rig.physics.score.begin(auto, rig.signals.alliance, !auto && fromAuto != null);
        fromAuto = auto ? rig.flow : null;

        // FTC's requestOpModeStop delegates to a service normally supplied by the Control Hub.
        try {
            Field service = OpMode.class.getSuperclass().getDeclaredField("internalOpModeServices");
            service.setAccessible(true);
            if (service.get(mode) == null) {
                service.set(mode, new OpModeServices() {
                    @Override public void requestOpModeStop(OpMode ignored) { stop.run(); }
                    @Override public void refreshUserTelemetry(TelemetryMessage msg, double interval) {}
                });
            }
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("Check FTC SDK OpModeServices binding", e);
        }
    }
}
