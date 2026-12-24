package biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.codeblooded.ftcodesim.hardware.devices.SimTelemetry;
import org.codeblooded.ftcodesim.simulator.OpModeLifecycle;
import org.codeblooded.ftcodesim.simulator.SimFtcLogger;
import org.psilynx.psikit.core.Logger;
import org.junit.Test;

import java.io.File;
import java.util.Locale;

/** Real-time Auto with the FTCodeSim loop and optional live AdvantageScope stream. */
public class Replay {
    @Test public void auto() throws Exception {
        String name = System.getProperty("biobuzz.auto", "ParallelAutoInsideBlue");
        double seconds = Double.parseDouble(System.getProperty("biobuzz.seconds", "30"));
        if (!(seconds > 0 && seconds <= 120)) throw new IllegalArgumentException("Use 0 < seconds <= 120");
        Class<? extends OpMode> type = Class.forName("org.firstinspires.ftc.teamcode.auto." + name)
                .asSubclass(OpMode.class);
        if (!type.isAnnotationPresent(Autonomous.class)) throw new IllegalArgumentException("Expected @Autonomous");
        OpMode op = type.getDeclaredConstructor().newInstance();
        boolean stream = Boolean.getBoolean("biobuzz.stream");
        Scenario settings = Scenario.load();
        if (stream && settings.viewer) LitViewer.launch();
        Rig rig = new Rig(settings);
        SimTelemetry telemetry = new SimTelemetry();
        op.telemetry = telemetry;
        op.hardwareMap = rig.map;
        op.gamepad1 = new Gamepad();
        op.gamepad2 = new Gamepad();
        OpModeLifecycle cycle = new OpModeLifecycle(op, telemetry, rig.map, 10);
        String filename = name + "_" + rig.scenario.vision + "_" + rig.scenario.volts
                + "V_gain" + rig.scenario.turretRate
                + (rig.scenario.encoderSlipDegrees == 0 ? "" : "_slip" + rig.scenario.encoderSlipDegrees)
                + "_" + System.currentTimeMillis() + ".rlog";
        new SimFtcLogger().start(op, stream ? 5800 : 0, filename, true, "sim-logs");
        if (stream) System.out.println("Live Auto: AdvantageScope > File > Connect to Simulator > RLOG (5800)");
        long epoch = System.nanoTime();
        Logger.setTimeSource(() -> (System.nanoTime() - epoch) * 1e-9);
        try {
            cycle.wrap(op::init);
            new Session(rig).attach(op, () -> cycle.isStopped = true);
            cycle.wrap(op::init_loop);
            cycle.isStarted = true;
            long start = System.nanoTime();
            cycle.wrap(op::start);
            int events = 0;
            while (!cycle.isStopped && (System.nanoTime() - start) * 1e-9 < seconds) {
                cycle.wrap(op::loop);
                PollenFlow flow = rig.flow;
                int total = flow.collected + flow.exited + flow.ejected;
                if (events != total) {
                    events = total;
                    String aim = rig.signals.turret == null ? "-" : String.format(Locale.ROOT,
                            "%s %.1f/%.1f deg ready=%s", rig.signals.turret.getTurretState(),
                            rig.signals.turret.getCurrPos() / TurretAxis.TICKS_PER_DEG,
                            rig.signals.turret.getActiveTargetTicks() / TurretAxis.TICKS_PER_DEG,
                            rig.signals.turret.goodTurretConfig());
                    System.out.printf(Locale.ROOT, "%.2fs   collected %d   exited %d   on board %d   turret %s   flywheel ready=%s%n",
                            (System.nanoTime() - start) * 1e-9, flow.collected, flow.exited, flow.count,
                            aim, rig.signals.launcher == null ? "-" : rig.signals.launcher.goodShooterConfig());
                }
            }
            System.out.printf(Locale.ROOT, "%s at %.2fs. Collected %d, exited %d, cold feeds %d, on board %d.%n",
                    cycle.isStopped ? "OpMode stop" : "Time limit", (System.nanoTime() - start) * 1e-9,
                    rig.flow.collected, rig.flow.exited, rig.flow.coldFeeds, rig.flow.count);
            if (rig.signals.turret != null && rig.signals.launcher != null) {
                System.out.printf("Exits while turret unready %d, flywheel unready %d, ready but off target %d.%n",
                        rig.signals.exitsBeforeAim, rig.signals.exitsBeforeSpeed, rig.signals.exitsReadyButOff);
            }
            if (rig.physics != null) {
                System.out.printf("HIVE tips red %d, blue %d. Projected Auto points red %d, blue %d. Shot seed %d, "
                        + "Loaded HIVE end-stop detections %d, funnel jams %d.%n", rig.physics.redTips, rig.physics.blueTips, rig.physics.score.red.total(true), rig.physics.score.blue.total(true),
                        rig.flow.shots.seed, rig.physics.hiveSticks, rig.flow.jams);
            }
            cycle.isStopped = true;
            cycle.wrap(op::stop);
        } finally {
            Logger.end();
            rig.map.reset();
        }
        File log = new File("sim-logs", filename);
        if (log.length() == 0) throw new IllegalStateException("Missing or empty log " + log);
        System.out.println("AdvantageScope replay " + log.getAbsolutePath());
    }
}
