package biobuzz.station;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.codeblooded.ftcodesim.simulator.OpModeLifecycle;
import org.codeblooded.ftcodesim.simulator.SimConfig;

import javax.swing.*;
import java.awt.*;
import java.awt.event.*;
import java.util.List;
import java.util.concurrent.CountDownLatch;
import java.util.function.DoubleSupplier;

/**
 * In-process desktop station. OpModeLifecycle still owns the FTC calls, RLOG and hardware updates.
 * Swing owns selection and timers. The worker posts completion only after FTCodeSim resets hardware.
 */
public final class DriverStation {
    enum Phase { IDLE, INITIALIZING, READY, RUNNING, STOPPING }
    final List<StationMode> modes;
    final StationInputs inputs;
    private final SimConfig config;
    private final DoubleSupplier battery;
    private final long samplePeriod;
    private long lastSample;
    private double lowest;
    private volatile String pendingTelemetry = "";
    private final CountDownLatch closed = new CountDownLatch(1);
    private volatile OpMode active;
    private volatile OpModeLifecycle lifecycle;
    volatile String telemetry = "";
    private boolean closing;
    private volatile boolean cancelled;
    Phase phase = Phase.IDLE;
    StationMode selected, next;
    boolean autoQueue = true, timed = true;
    double volts, minimum;
    long startedAt, practiceEnd;
    String notice;
    long noticeEnd;
    private JFrame frame;
    private Timer refresh;
    private StationView view;

    public DriverStation(SimConfig config, List<StationMode> modes, DoubleSupplier battery) {
        this(config, modes, battery, 0);
    }

    public DriverStation(SimConfig config, List<StationMode> modes, DoubleSupplier battery, double refreshMs) {
        this.config = config;
        this.modes = modes;
        this.battery = battery;
        samplePeriod = Math.round(refreshMs * 1_000_000);
        inputs = new StationInputs(config.gamepad1Keybinds);
        resetDisplay();
    }

    private void resetDisplay() {
        lowest = minimum = volts = battery.getAsDouble();
        pendingTelemetry = telemetry = "";
        lastSample = Long.MIN_VALUE;
    }

    void receive(String frame) { pendingTelemetry = frame; }

    public OpMode current() { return active; }

    /** Called from FTC requestOpModeStop on the running robot thread. */
    public void requestStop() {
        OpModeLifecycle cycle = lifecycle;
        if (cycle != null) cycle.isStopped = true;
    }

    boolean idle() { return phase == Phase.IDLE; }
    boolean auto() { return selected != null && selected.auto; }

    void toast(String message) {
        notice = message;
        noticeEnd = System.nanoTime() + 3_000_000_000L;
    }

    void select(StationMode mode) {
        if (!idle()) return;
        selected = mode;
        timed = auto();
        next = null;
        notice = null;
        if (auto() && autoQueue && !mode.next.isEmpty()) {
            for (StationMode choice : modes) {
                if (!choice.auto && choice.name.equals(mode.next)) {
                    next = choice;
                    return;
                }
            }
            toast("TeleOp not found: " + mode.next);
        }
    }

    void mainAction() {
        if (idle() && selected != null) {
            cancelled = false;
            resetDisplay();
            phase = Phase.INITIALIZING;
            StationMode choice = selected;
            new Thread(() -> run(choice), "BioBuzz OpMode").start();
        } else if (phase == Phase.READY) {
            startedAt = System.nanoTime();
            pendingTelemetry = telemetry = "";
            lastSample = Long.MIN_VALUE;
            phase = Phase.RUNNING;
            lifecycle.isStarted = true;
        } else if (phase == Phase.RUNNING) {
            stop(true);
        }
    }

    private void run(StationMode choice) {
        try {
            active = choice.type.getDeclaredConstructor().newInstance();
            StationTelemetry display = new StationTelemetry(this::receive);
            OpModeLifecycle robot = new OpModeLifecycle(active, display, config.simHardwareMap, config.loopTimeMs) {
                private boolean initialized;
                @Override public void wrap(Runnable step) {
                    inputs.apply(this);
                    super.wrap(step);
                    if (!initialized) {
                        initialized = true;
                        SwingUtilities.invokeLater(() -> {
                            if (phase == Phase.INITIALIZING) phase = Phase.READY;
                        });
                    }
                }
            };
            lifecycle = robot;
            // A close or stop can arrive while the constructor is still running.
            if (cancelled) robot.isStopped = true;
            robot.runOpMode();
            SwingUtilities.invokeLater(() -> finished(null));
        } catch (Exception | LinkageError | AssertionError e) {
            e.printStackTrace();
            SwingUtilities.invokeLater(() -> finished(e));
        }
    }

    void stop(boolean manual) {
        if (idle()) return;
        if (manual) {
            cancelled = true;
            next = null;
        }
        phase = Phase.STOPPING;
        requestStop();
    }

    void finished(Throwable failure) {
        active = null;
        lifecycle = null;
        inputs.release();
        boolean advance = failure == null && !cancelled && next != null &&
                (phase == Phase.RUNNING || phase == Phase.STOPPING);
        phase = Phase.IDLE;
        if (advance) select(next);
        if (failure != null) toast("OpMode stopped: " + failure);
        if (closing) closed.countDown();
    }

    int seconds(long now) {
        int elapsed = phase == Phase.RUNNING ? (int)((now - startedAt) / 1_000_000_000L) : 0;
        return timed ? Math.max(0, (auto() ? 30 : 120) - elapsed) : elapsed;
    }

    void tick(long now) {
        // Sample the latest complete frame. A slow display must never queue old data
        // or delay STOP, the practice timer, or the first frame of a new OpMode.
        double current = battery.getAsDouble();
        lowest = Math.min(lowest, current);
        String latest = pendingTelemetry;
        if (lastSample == Long.MIN_VALUE || now - lastSample >= samplePeriod ||
                (telemetry.isEmpty() && !latest.isEmpty())) {
            volts = current;
            minimum = lowest;
            telemetry = latest;
            lastSample = now;
        }
        if (phase == Phase.RUNNING && timed && seconds(now) == 0) stop(false);
        if (now >= noticeEnd) notice = null;
        if (practiceEnd != 0 && now >= practiceEnd) {
            practiceEnd = 0;
            toast("Practice timer finished");
        }
        if (inputs.warning != null) {
            toast(inputs.warning);
            inputs.warning = null;
        }
    }

    void restart() {
        if (!idle()) {
            toast("Stop the OpMode before restarting the robot.");
            return;
        }
        config.simHardwareMap.reset();
        select(null);
        resetDisplay();
        toast("Robot restarted");
    }

    void shutdown() {
        if (closing) return;
        closing = true;
        inputs.closed = true;
        if (refresh != null) refresh.stop();
        if (frame != null) frame.dispose();
        if (idle()) closed.countDown();
        else stop(true);
    }

    public void showAndWait() throws Exception {
        SwingUtilities.invokeAndWait(() -> {
            frame = new JFrame("FTC Driver Station");
            frame.setDefaultCloseOperation(WindowConstants.DO_NOTHING_ON_CLOSE);
            view = new StationView(this);
            frame.setContentPane(view);
            frame.setMinimumSize(new Dimension(640, 385));
            frame.pack();
            frame.setLocationByPlatform(true);
            frame.addWindowListener(new WindowAdapter() {
                @Override public void windowClosing(WindowEvent e) { shutdown(); }
            });
            frame.addWindowFocusListener(new WindowAdapter() {
                @Override public void windowLostFocus(WindowEvent e) { inputs.release(); }
            });
            refresh = new Timer(33, e -> { tick(System.nanoTime()); view.repaint(); });
            refresh.start();
            frame.setVisible(true);
            view.requestFocusInWindow();
            Thread pads = new Thread(inputs, "BioBuzz controllers");
            pads.setDaemon(true);
            pads.start();
            System.out.println("Green Driver Station ready. " + modes.size() + " OpModes");
        });
        try { closed.await(); }
        finally { SwingUtilities.invokeAndWait(this::shutdown); }
    }
}
