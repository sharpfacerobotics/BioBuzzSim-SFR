package biobuzz;

import java.io.IOException;
import java.io.Reader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.Paths;
import java.util.Locale;
import java.util.Properties;

/** Immutable per-launch inputs. Test fixtures can use isolated defaults without reading local tuning. */
final class Scenario {
    enum Supply { FIELD, BENCH, EMPTY }
    enum Vision { PARK, GARDEN, MISSING }
    enum Beams { PLANNED, MISSING, QUEUE_STUCK, EXIT_STUCK }
    // SCRIPTED keeps the Level 2 zone script and display arcs. BRIDGE hands drive contact, pieces,
    // HIVEs and tag geometry to the Node helper in BioBuzzSim/physics (see PhysicsBridge).
    enum Physics { SCRIPTED, BRIDGE }

    final Supply supply;
    final Vision vision;
    final Beams beams;
    final Physics physics;
    final boolean cameraFrames, viewer;
    final double cameraFps;
    // Camera mounts from the turret pivot (limelight) or the chassis centre (webcam): metres forward, left, up; degrees yaw (left +) and pitch (up +).
    final double[] limelight, webcam;
    final int preload, jamOnPickup, shotSeed, intakeRow;
    final double speedSpreadPercent, pitchSpreadDegrees, feedSpreadPercent;
    final double jamClearSeconds, intakeGripMs;
    final double stationRefreshMs, flywheelStepTicksPerSec;
    final double pickupSeconds, volts, batteryOhms, spinUp, shotDropRpm, discGrams, compression, flywheelHoldPower;
    final double funnelFriction, floorBounce, floorScatter, rollDecel, hiveStuckPercent, hiveExtraTorqueNm, hiveImpactScale;
    final double funnelNeckMm, funnelAngleDegrees, mouthExposureMm, robotMassKg, chassisRestitution, wallSpring, frameSpring, flowerSpring;
    final double exitAngle, dragPerMeter, rollerResponseMs, spinRatio;
    final double turretStart, turretRate, turretMax, turretDelayMs, turretResponseMs, turretDeadband, turretStatic;
    final double encoderSlipDegrees, slipAfterDegrees;
    final double driveForward, driveStrafe, driveAccel, driveTurn, driveTurnAccel, driveTurnBrake;
    final double rampDownSeconds, rampUpSeconds;
    final FeedTiming feed;
    final boolean missingHall;

    static Scenario load() throws IOException {
        Scenario s = load(Paths.get("tuning.properties"), System.getProperties());
        System.out.printf(Locale.ROOT, "BioBuzz Level 3 (tuning.properties)  turret %.0f gain / %.0f deg/s cap, "
                        + "delay %.0f ms, response %.0f ms, slip %+.1f deg, drive %.0f/%.0f in/s, "
                        + "ramp down/up %.2f/%.2f s, battery %.2f V / %.3f ohm, physics %s, camera frames %s%n",
                s.turretRate, s.turretMax, s.turretDelayMs, s.turretResponseMs, s.encoderSlipDegrees,
                s.driveForward, s.driveStrafe, s.rampDownSeconds, s.rampUpSeconds, s.volts, s.batteryOhms, s.physics, s.cameraFrames);
        return s;
    }

    static Scenario load(Path path, Properties overrides) throws IOException {
        Properties file = new Properties();
        try (Reader reader = Files.newBufferedReader(path, StandardCharsets.UTF_8)) {
            file.load(reader);
        }
        if (overrides.containsKey("biobuzz.feedSeconds")) file.remove("burst");
        if (overrides.containsKey("biobuzz.burst")) file.remove("feedSeconds");
        Scenario scenario = new Scenario(new Inputs(file, overrides));
        if (!file.isEmpty()) throw new IllegalArgumentException("Unknown settings in " + path + " " + file.keySet());
        return scenario;
    }

    Scenario(Properties p) { this(new Inputs(new Properties(), p)); }

    private Scenario(Inputs p) {
        supply = Supply.valueOf(p.value("supply", "FIELD"));
        vision = Vision.valueOf(p.value("vision", "PARK"));
        beams = Beams.valueOf(p.value("beams", "PLANNED"));
        physics = Physics.valueOf(p.value("physics", "SCRIPTED"));
        viewer = p.flag("viewer", true);
        cameraFrames = p.flag("cameraFrames", false);
        if (cameraFrames && physics != Physics.BRIDGE) {
            throw new IllegalArgumentException("cameraFrames=true needs physics=BRIDGE: the pictures are drawn from the helper's field");
        }
        cameraFps = p.number("cameraFps", 20, 1, 90);
        limelight = mount(p, "limelight", -.045, 0, .40, 0, 30);
        webcam = mount(p, "webcam", .10, 0, .25, 0, -15);
        preload = Integer.parseInt(p.value("preload", "-1"));
        if (preload < -1 || preload > 4) throw new IllegalArgumentException("preload must be 0..4 or -1 (automatic)");
        intakeRow = Integer.parseInt(p.value("intakeRow", "0"));
        if (intakeRow < 0 || intakeRow > 4) throw new IllegalArgumentException("intakeRow must be 0..4");
        jamOnPickup = Integer.parseInt(p.value("jamOnPickup", "0"));
        if (jamOnPickup < 0) throw new IllegalArgumentException("jamOnPickup must be >= 0");
        jamClearSeconds = p.number("jamClearSeconds", .15, .02, 5);
        funnelFriction = p.number("funnelFriction", 0, 0, 2);
        floorBounce = p.number("floorBounce", .55, 0, .9);
        floorScatter = p.number("floorScatter", 1, 0, 2);
        rollDecel = p.number("rollDecel", .22, 0, 5);
        hiveStuckPercent = p.number("hiveStuckPercent", 0, 0, 100);
        hiveExtraTorqueNm = p.number("hiveExtraTorqueNm", .13, 0, 1);
        hiveImpactScale = p.number("hiveImpactScale", 1, 0, 2);
        funnelNeckMm = p.number("funnelNeckMm", 80, 72, 220);
        funnelAngleDegrees = p.number("funnelAngleDegrees", 52, 10, 75);
        mouthExposureMm = p.number("mouthExposureMm", 8, 0, 35);
        chassisRestitution = p.number("chassisRestitution", .44, 0, .75);
        wallSpring = p.number("wallSpring", 6000, 0, 20000);
        frameSpring = p.number("frameSpring", 8500, 0, 30000);
        flowerSpring = p.number("flowerSpring", 950, 0, 2500);
        robotMassKg = p.number("robotMassKg", 14.5, 5, 50);
        intakeGripMs = p.number("intakeGripMs", 45, 0, 500);
        pickupSeconds = p.number("pickupSeconds", 1.5, 0.8, 60);
        boolean uniform = p.has("feedSeconds");
        int burst = Integer.parseInt(p.value("burst", uniform ? "0" : "3"));
        if (burst != 0 && uniform) throw new IllegalArgumentException("Choose burst or feedSeconds");
        feed = new FeedTiming(burst, p.number("feedSeconds", 0.7, 0.4, 60));
        boolean fixed = p.has("volts");
        volts = p.number("volts", p.number("openVolts", 12.8, 8, 14), 8, 14);
        double resistance = p.number("batteryOhms", .065, 0, .25);
        batteryOhms = fixed ? 0 : resistance;
        turretStart = p.number("turretStart", 0, -360, 360);
        turretRate = p.number("turretRate", 860, 1, 2000);
        turretMax = p.number("turretMax", 310, 1, 2000);
        turretDelayMs = p.number("turretDelayMs", 35, 0, 500);
        turretResponseMs = p.number("turretResponseMs", 90, 0, 1000);
        turretDeadband = p.number("turretDeadband", .018, 0, .5);
        turretStatic = Math.max(turretDeadband, p.number("turretStatic", .028, 0, .5));
        encoderSlipDegrees = p.number("encoderSlipDegrees", 0, -180, 180);
        slipAfterDegrees = p.number("slipAfterDegrees", 180, 0, 10000);
        driveForward = p.number("driveForward", 80, 1, 200);
        driveStrafe = p.number("driveStrafe", 61, 1, 200);
        driveAccel = p.number("driveAccel", 260, 1, 1000);
        driveTurn = p.number("driveTurn", 330, 1, 1200);
        driveTurnAccel = p.number("driveTurnAccel", 750, 1, 5000);
        driveTurnBrake = p.number("driveTurnBrake", 16, 0, 80);
        rampDownSeconds = p.number("rampDownSeconds", 1.05, .05, 10);
        rampUpSeconds = p.number("rampUpSeconds", .95, .05, 10);
        rollerResponseMs = p.number("rollerResponseMs", 35, 0, 500);
        spinUp = p.number("spinUp", 2, .01, 30);
        shotDropRpm = p.number("shotDropRpm", 40, 0, 6000);
        stationRefreshMs = p.number("stationRefreshMs", 400, 0, 5000);
        flywheelStepTicksPerSec = p.number("flywheelStepTicksPerSec", 20, 0, 1000);
        flywheelHoldPower = p.number("flywheelHoldPower", .70, .3, .75);
        discGrams = p.number("discGrams", 1500, 0, 5000);
        compression = p.number("compression", 1, .5, 1.5);
        exitAngle = p.number("exitAngle", 76, 0, 90);
        dragPerMeter = p.number("dragPerMeter", .035, 0, 1);
        spinRatio = p.number("spinRatio", 0, -1, 1);
        shotSeed = Integer.parseInt(p.value("shotSeed", "0"));
        if (shotSeed < 0) throw new IllegalArgumentException("shotSeed must be >= 0");
        speedSpreadPercent = p.number("speedSpreadPercent", 0, 0, 20);
        pitchSpreadDegrees = p.number("pitchSpreadDegrees", 0, 0, 10);
        feedSpreadPercent = p.number("feedSpreadPercent", 0, 0, 20);
        String hall = p.value("missingHall", "false");
        if (!hall.equals("TRUE") && !hall.equals("FALSE")) throw new IllegalArgumentException("missingHall must be true or false");
        missingHall = Boolean.parseBoolean(hall);
    }

    private static double[] mount(Inputs p, String name, double forward, double left, double up, double yaw, double pitch) {
        return new double[] {p.number(name + "Forward", forward, -.5, .5), p.number(name + "Left", left, -.5, .5),
                p.number(name + "Up", up, 0, 1), p.number(name + "Yaw", yaw, -180, 180), p.number(name + "Pitch", pitch, -90, 90)};
    }

    /** Consume recognized file keys even when a command-line value overrides them. */
    private static final class Inputs {
        final Properties file, overrides;

        Inputs(Properties file, Properties overrides) {
            this.file = file;
            this.overrides = overrides;
        }

        boolean has(String key) { return overrides.containsKey("biobuzz." + key) || file.containsKey(key); }

        String value(String key, String fallback) {
            String local = (String) file.remove(key);
            return overrides.getProperty("biobuzz." + key, local == null ? fallback : local).trim().toUpperCase(Locale.ROOT);
        }

        boolean flag(String key, boolean fallback) {
            String value = value(key, Boolean.toString(fallback));
            if (!value.equals("TRUE") && !value.equals("FALSE"))
                throw new IllegalArgumentException(key + " must be true or false");
            return Boolean.parseBoolean(value);
        }

        double number(String key, double fallback, double min, double max) {
            String raw = value(key, Double.toString(fallback));
            try {
                double v = Double.parseDouble(raw);
                if (v >= min && v <= max) return v;
            } catch (NumberFormatException ignored) {
                // Include the offending setting in the diagnostic.
            }
            throw new IllegalArgumentException(key + " must be in [" + min + ", " + max + "], got " + raw);
        }
    }
}
