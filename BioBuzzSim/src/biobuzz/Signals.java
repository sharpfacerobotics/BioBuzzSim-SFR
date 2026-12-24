package biobuzz;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.robot.*;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.wpi.math.Pose3d;

import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.List;

/** Read-only probes. The simulator never uses controller state to decide if a shot can happen. */
final class Signals {
    private static final Pose3d[] BLUE_NECTAR = PollenScene.nectar(true);
    private static final Pose3d[] RED_NECTAR = PollenScene.nectar(false);
    RobotConfig.AllianceColor alliance;
    Storage storage;
    Turret turret;
    PollenLauncher launcher;
    int exitsBeforeAim, exitsBeforeSpeed, exitsReadyButOff;
    double lastExitError, lastExitSpeed;

    void clear() {
        alliance = null;
        storage = null;
        turret = null;
        launcher = null;
        exitsBeforeAim = exitsBeforeSpeed = exitsReadyButOff = 0;
        lastExitError = lastExitSpeed = Double.NaN;
    }

    // Sample the last controller decision before applying any simulated velocity drop.
    void onExit(Rig rig) {
        lastExitSpeed = rig.flywheel.launchSpeed() * rig.flow.shots.speedScale;
        if (turret != null) {
            lastExitError = physicalError(rig);
            if (!turret.goodTurretConfig()) exitsBeforeAim++;
            else if (outsideTolerance(lastExitError)) exitsReadyButOff++;
        }
        if (launcher != null && !launcher.goodShooterConfig()) exitsBeforeSpeed++;
    }

    private double physicalError(Rig rig) {
        return Math.IEEEremainder((turret.getActiveTargetTicks() - rig.turret.ticks) / TurretAxis.TICKS_PER_DEG, 360);
    }

    private static boolean outsideTolerance(double degrees) {
        return Math.abs(degrees) * TurretAxis.TICKS_PER_DEG >= RobotConfig.TURRET_SHOOTING_TICK_TOLERANCE;
    }

    void observe(OpMode mode) {
        clear();
        // AutoBase and CompTeleOpBase keep these references private. Match by type
        // so renaming the fields doesn't break simulation. Other OpModes may omit any of them.
        for (Class<?> c = mode.getClass(); c != OpMode.class; c = c.getSuperclass()) {
            for (Field field : c.getDeclaredFields()) {
                Class<?> type = field.getType();
                if (Modifier.isStatic(field.getModifiers()) ||
                        (type != RobotConfig.AllianceColor.class && type != Storage.class && type != Turret.class && type != PollenLauncher.class)) continue;
                try {
                    field.setAccessible(true);
                    if (type == RobotConfig.AllianceColor.class) alliance = (RobotConfig.AllianceColor) field.get(mode);
                    if (type == Storage.class) storage = (Storage) field.get(mode);
                    if (type == Turret.class) turret = (Turret) field.get(mode);
                    if (type == PollenLauncher.class) launcher = (PollenLauncher) field.get(mode);
                } catch (IllegalAccessException e) {
                    throw new IllegalStateException("Could not read " + field, e);
                }
            }
        }
    }

    // Keep the two hinge readouts and the inverse chassis transform in the same sample.
    void logComponents(Rig r) {
        Logger.recordOutput("BioBuzz/3D/Components", Pose3d.struct, MechanismPoses.sample(r));
        if (r.physics != null) {
            out("Physics/hiveFrameImpulseNs", r.physics.frameImpulse);
            out("Physics/hiveFrameYawDegrees", Math.toDegrees(r.physics.frameYaw));
            Logger.recordOutput("BioBuzz/Physics/flowerPoses", r.physics.flowers);
            out("Physics/wallFlexMm", r.physics.maxWallFlexMm);
            out("Physics/redHiveDegrees", Math.toDegrees(r.physics.redAngle));
            out("Physics/blueHiveDegrees", Math.toDegrees(r.physics.blueAngle));
        }
    }

    void log(Rig r) {
        PollenFlow flow = r.flow;
        if (r.physics == null) {
            Logger.recordOutput("BioBuzz/3D/Pollen", Pose3d.struct, flow.field.scene.pollen(r));
            Logger.recordOutput("BioBuzz/3D/BlueNectar", Pose3d.struct, BLUE_NECTAR);
            Logger.recordOutput("BioBuzz/3D/RedNectar", Pose3d.struct, RED_NECTAR);
        } else {
            logPhysics(r);
        }
        Logger.recordOutput("BioBuzz/Scenario/javaSource", System.getProperty("biobuzz.revision", "working-tree"));
        Logger.recordOutput("BioBuzz/Scenario/beams", r.scenario.beams.name());
        Logger.recordOutput("BioBuzz/Scenario/supply", r.scenario.supply.name());
        Logger.recordOutput("BioBuzz/Scenario/physics", r.scenario.physics.name());
        out("Scenario/intakeGripMs", r.scenario.intakeGripMs);
        out("Scenario/pickupSeconds", r.scenario.pickupSeconds);
        out("Scenario/practiceBurst", r.scenario.feed.burst);
        out("Scenario/feedSeconds", r.scenario.feed.seconds);
        out("Scenario/turretDegreesPerSec", r.scenario.turretRate);
        out("Scenario/turretMax", r.scenario.turretMax);
        out("Scenario/turretDelayMs", r.scenario.turretDelayMs);
        out("Scenario/turretResponseMs", r.scenario.turretResponseMs);
        out("Scenario/turretDeadband", r.scenario.turretDeadband);
        out("Scenario/turretStatic", r.scenario.turretStatic);
        out("Scenario/flywheelHoldPower", r.scenario.flywheelHoldPower);
        out("Scenario/stationRefreshMs", r.scenario.stationRefreshMs);
        out("Scenario/flywheelStepTicksPerSec", r.scenario.flywheelStepTicksPerSec);
        out("Scenario/funnelFriction", r.scenario.funnelFriction);
        out("Scenario/floorBounce", r.scenario.floorBounce);
        out("Scenario/rollDecel", r.scenario.rollDecel);
        out("Scenario/hiveExtraTorqueNm", r.scenario.hiveExtraTorqueNm);
        out("Scenario/hiveImpactScale", r.scenario.hiveImpactScale);
        out("Scenario/funnelNeckMm", r.scenario.funnelNeckMm);
        out("Scenario/funnelAngleDegrees", r.scenario.funnelAngleDegrees);
        out("Scenario/mouthExposureMm", r.scenario.mouthExposureMm);
        out("Scenario/wallSpring", r.scenario.wallSpring);
        out("Scenario/frameSpring", r.scenario.frameSpring);
        out("Scenario/flowerSpring", r.scenario.flowerSpring);
        out("Scenario/chassisRestitution", r.scenario.chassisRestitution);
        out("Scenario/robotMassKg", r.scenario.robotMassKg);
        out("Scenario/hiveStuckPercent", r.scenario.hiveStuckPercent);
        out("Scenario/encoderSlipDegrees", r.scenario.encoderSlipDegrees);
        out("Scenario/slipAfterDegrees", r.scenario.slipAfterDegrees);
        out("Scenario/driveForward", r.scenario.driveForward);
        out("Scenario/driveStrafe", r.scenario.driveStrafe);
        out("Scenario/driveAccel", r.scenario.driveAccel);
        out("Scenario/driveTurn", r.scenario.driveTurn);
        out("Scenario/driveTurnAccel", r.scenario.driveTurnAccel);
        out("Scenario/rampDownSeconds", r.scenario.rampDownSeconds);
        out("Scenario/rampUpSeconds", r.scenario.rampUpSeconds);
        out("Scenario/openVolts", r.scenario.volts);
        out("Scenario/batteryOhms", r.scenario.batteryOhms);
        out("Scenario/rollerResponseMs", r.scenario.rollerResponseMs);
        out("Scenario/discGrams", r.scenario.discGrams);
        out("Scenario/spinRatio", r.scenario.spinRatio);
        out("Scenario/shotSeed", flow.shots.seed);
        out("Scenario/speedSpreadPercent", r.scenario.speedSpreadPercent);
        out("Scenario/pitchSpreadDegrees", r.scenario.pitchSpreadDegrees);
        out("Scenario/feedSpreadPercent", r.scenario.feedSpreadPercent);
        out("Scenario/compression", r.scenario.compression);
        out("Scenario/exitAngle", r.scenario.exitAngle);
        out("Scenario/dragPerMeter", r.scenario.dragPerMeter);
        out("Scenario/turretStartDegrees", r.scenario.turretStart);
        out("Scenario/spinUpSeconds", r.scenario.spinUp);
        out("Scenario/dropRpm", r.scenario.shotDropRpm);
        Logger.recordOutput("BioBuzz/Scenario/missingHall", r.scenario.missingHall);
        out("Turret/degrees", r.turret.ticks / TurretAxis.TICKS_PER_DEG);
        out("Turret/speedDegPerSec", r.turret.ticksPerSecond / TurretAxis.TICKS_PER_DEG);
        out("Turret/appliedPower", r.turret.appliedPower);
        out("Turret/encoderSlipDegrees", r.turret.slipDegrees);
        out("Turret/encoderTicks", r.intake.getCurrentPosition());
        out("Turret/power1", r.servoPower[0]);
        out("Turret/power2", r.servoPower[1]);
        Logger.recordOutput("BioBuzz/Turret/hall", r.turret.hall());
        if (turret != null) {
            out("Turret/controllerDegrees", turret.getCurrPos() / TurretAxis.TICKS_PER_DEG);
            out("Turret/physicalErrorDegrees", physicalError(r));
            Logger.recordOutput("BioBuzz/Turret/readyButOff", turret.goodTurretConfig() && outsideTolerance(physicalError(r)));
            out("Trigger/lastExitErrorDegrees", lastExitError);
            out("Trigger/exitsReadyButOff", exitsReadyButOff);
            out("Turret/targetDegrees", turret.getActiveTargetTicks() / TurretAxis.TICKS_PER_DEG);
            Logger.recordOutput("BioBuzz/Turret/state", turret.getTurretState().name());
            Logger.recordOutput("BioBuzz/Turret/ready", turret.goodTurretConfig());
        }
        // Same FTC world transform as FTCodeSim. Pivot measured relative to wheel centers.
        MotionVector pose = r.drive.getPosition();
        new MotionVector(pose.x - 2.0 * Math.cos(pose.theta), pose.y - 2.0 * Math.sin(pose.theta),
                pose.theta + Math.toRadians(r.turret.ticks / TurretAxis.TICKS_PER_DEG))
                .log("BioBuzz/Turret/pose");
        MotionVector speed = r.drive.getVelocity().toRobotFrame(pose.theta);
        out("Drive/forwardInPerSec", speed.x);
        out("Drive/strafeInPerSec", speed.y);
        out("Drive/turnDegPerSec", Math.toDegrees(speed.theta));
        out("Trigger/lastExitAngleDegrees", flow.shots.elevation);
        out("Trigger/lastExitSpeedScale", flow.shots.speedScale);
        out("Trigger/lastFeedDelaySeconds", flow.shots.lastDelay);
        out("Trigger/lastExitMetersPerSec", lastExitSpeed);
        out("Flywheel/ticksPerSec", r.flywheel.speed);
        out("Flywheel/measuredTicksPerSec", r.flywheel.getVelocity());
        out("Flywheel/power", r.flywheel.getPower());
        double[] v = ShooterConfig.pollenElementVelocity;
        out("Flywheel/lutTicksPerSec", Math.hypot(v[0], v[1]));
        if (launcher != null) Logger.recordOutput("BioBuzz/Flywheel/ready", launcher.goodShooterConfig());
        out("Intake/power", r.intake.getPower());
        out("Intake/rollerFraction", r.intake.rollerFraction());
        Logger.recordOutput("BioBuzz/Intake/rampDown", r.rampDown);
        out("Intake/rampFraction", r.ramp);
        out("Intake/leftServo", r.left.getPosition());
        out("Intake/rightServo", r.right.getPosition());
        out("Trigger/ticksPerSec", r.trigger.getVelocity());
        out("Storage/physical", flow.count);
        int waiting = r.physics == null ? 0 : r.physics.mouth.size();
        out("Storage/withMouth", flow.count + waiting);
        Logger.recordOutput("BioBuzz/Intake/jammed", flow.jammed);
        out("Intake/contacts", r.physics == null ? 0 : r.physics.intakeContacts);
        out("Intake/peakContacts", r.physics == null ? 0 : r.physics.peakContacts);
        out("Scenario/intakeRow", r.scenario.intakeRow);
        out("Intake/jams", flow.jams);
        out("Scenario/jamOnPickup", r.scenario.jamOnPickup);
        if (storage != null) out("Storage/reported", storage.getAmt());
        Logger.recordOutput("BioBuzz/Storage/queueBlocked", flow.queueBlocked());
        Logger.recordOutput("BioBuzz/Storage/exitBlocked", flow.exitBlocked());
        out("Storage/collected", flow.collected);
        out("Storage/exited", flow.exited);
        if (turret != null) out("Trigger/exitsBeforeAim", exitsBeforeAim);
        if (launcher != null) out("Trigger/exitsBeforeSpeed", exitsBeforeSpeed);
        out("Storage/coldFeeds", flow.coldFeeds);
        out("Storage/ejected", flow.ejected);
        out("Battery/estimatedAmps", r.battery.amps);
        out("Battery/volts", r.battery.getVoltage());
        out("Lights/position", r.lightPosition);
        Logger.recordOutput("BioBuzz/Lights/color", MechanismPoses.color(r.lightPosition).name());
        Logger.recordOutput("BioBuzz/Drive/wheelRadians", r.drive.wheelAngles.clone());
        out("Scenario/driveTurnBrake", r.scenario.driveTurnBrake);
        Logger.recordOutput("BioBuzz/Vision/scenario", r.scenario.vision.name());
        Logger.recordOutput("BioBuzz/Field/remaining", flow.field.remaining.clone());
        out("Field/contact", flow.field.contact(r.drive.getPosition(), r.rampDown));
    }

    // The helper's free pieces plus the ones inside the funnel, which only the simulator knows about.
    private static void logPhysics(Rig r) {
        PhysicsWorld w = r.physics;
        Pose3d[] carried = PollenScene.carried(r);
        Pose3d[] pollen = java.util.Arrays.copyOf(w.pollen, w.pollen.length + carried.length);
        System.arraycopy(carried, 0, pollen, w.pollen.length, carried.length);
        Logger.recordOutput("BioBuzz/3D/Pollen", Pose3d.struct, pollen);
        Logger.recordOutput("BioBuzz/3D/BlueNectar", Pose3d.struct, w.blueNectar);
        Logger.recordOutput("BioBuzz/3D/RedNectar", Pose3d.struct, w.redNectar);
        w.score.log();
        out("Physics/time", w.time);
        Logger.recordOutput("BioBuzz/Physics/redHiveState", w.redState);
        Logger.recordOutput("BioBuzz/Physics/blueHiveState", w.blueState);
        Logger.recordOutput("BioBuzz/Physics/redHiveStuck", w.redStuck);
        Logger.recordOutput("BioBuzz/Physics/blueHiveStuck", w.blueStuck);
        Logger.recordOutput("BioBuzz/Physics/wheelsSlipping", w.slipping);
        Logger.recordOutput("BioBuzz/Physics/redHiveMiscalibrated", w.redMiscalibrated);
        Logger.recordOutput("BioBuzz/Physics/blueHiveMiscalibrated", w.blueMiscalibrated);
        out("Physics/redTips", w.redTips);
        out("Physics/blueTips", w.blueTips);
        Logger.recordOutput("BioBuzz/Physics/contact", w.contact);
        out("Physics/pushNewtons", w.pushNewtons);
        out("Physics/pushAmps", r.drive.pushAmps(w.pushNewtons));
        out("Physics/mouth", w.mouth.size());
        List<Integer> ids = r.vision.visibleIds();
        long[] seen = new long[ids.size()];
        for (int i = 0; i < seen.length; i++) seen[i] = ids.get(i);
        Logger.recordOutput("BioBuzz/Vision/visibleTags", seen);
        CameraFeed c = r.cameras;
        if (c == null) return;
        CameraFeed.Frame ll = c.limelight(), cam = c.webcam();
        out("Camera/limelightFrames", c.frames(CameraFeed.LIMELIGHT));
        out("Camera/limelightDropped", c.dropped(CameraFeed.LIMELIGHT));
        out("Camera/webcamFrames", c.frames(CameraFeed.WEBCAM));
        out("Camera/webcamDropped", c.dropped(CameraFeed.WEBCAM));
        out("Camera/limelightDrawMs", ll == null ? Double.NaN : ll.drawMs);
        out("Camera/limelightLatencyMs", ll == null ? Double.NaN : ll.latencyMs);
        out("Camera/webcamDrawMs", cam == null ? Double.NaN : cam.drawMs);
        out("Camera/webcamLatencyMs", cam == null ? Double.NaN : cam.latencyMs);
        Logger.recordOutput("BioBuzz/Camera/alive", c.alive());
    }

    private static void out(String key, double value) {
        Logger.recordOutput("BioBuzz/" + key, value);
    }
}
