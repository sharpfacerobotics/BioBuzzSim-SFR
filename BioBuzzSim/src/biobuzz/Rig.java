package biobuzz;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.*;
import org.codeblooded.ftcodesim.simulator.SimConfig;
import org.psilynx.psikit.core.Logger;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import java.nio.file.Path;
import java.util.function.BooleanSupplier;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;
import static org.mockito.Mockito.*;

/** Adapter between the unmodified robot's hardware map and the independent mechanism models. */
final class Rig implements SimHardwareMechanism {
    final Scenario scenario;
    final SimHardwareMap map;
    final Drive drive;
    final Battery battery;
    final SimVision vision;
    final MechanismMotor.Flywheel flywheel;
    final MechanismMotor intake, trigger;
    final SimServo left = new SimServo(), right = new SimServo();
    final double[] servoPower = new double[2];
    final Signals signals = new Signals();
    final PhysicsWorld physics; // null unless physics=BRIDGE
    final CameraFeed cameras; // null unless cameraFrames=true
    PollenFlow flow;
    TurretAxis turret;
    double lightPosition, ramp, logElapsed;
    private double rampSpeed;
    boolean rampDown;
    Runnable beforeStep = () -> {};

    Rig(Scenario scenario) { this(scenario, PhysicsBridge.SCRIPT, CameraFeed.SCRIPT); }

    Rig(Scenario scenario, Path helper) { this(scenario, helper, CameraFeed.SCRIPT); }

    /** Tests can point BRIDGE and the cameras at other helper scripts. */
    Rig(Scenario scenario, Path helper, Path camera) {
        this.scenario = scenario;
        battery = new Battery(scenario);
        map = new SimHardwareMap() {
            @Override public double getVoltage() { return battery.getVoltage(); }
            @Override public SimVoltageSensor getVoltageSensor() { return battery; }
        };
        map.register("voltageSensor", battery);
        drive = map.register(new Drive(scenario));
        physics = scenario.physics == Scenario.Physics.BRIDGE ? new PhysicsWorld(scenario, helper) : null;
        drive.bridged = physics != null;
        map.register(PINPOINT, new SimPinpoint(drive));
        flywheel = new MechanismMotor.Flywheel(scenario, battery);
        trigger = new MechanismMotor(1150, MechanismMotor.GEARED_TPR, battery, scenario.rollerResponseMs / 1000);
        intake = new MechanismMotor(1150, MechanismMotor.GEARED_TPR, battery, scenario.rollerResponseMs / 1000) {
            // Turret.java negates this port. Running the intake must never turn the turret.
            @Override public int getCurrentPosition() { return -(int) Math.round(turret.encoderTicks()); }
            @Override public double getVelocity() { return -turret.ticksPerSecond; }
        };
        try {
            cameras = scenario.cameraFrames ? new CameraFeed(scenario, camera) : null;
        } catch (RuntimeException e) {
            physics.close();
            throw e;
        }
        if (cameras != null) DesktopVision.use(cameras);
        vision = new SimVision(scenario.vision, physics == null ? null
                : cameras != null ? new CameraTags(cameras) : new TagCamera(scenario.limelight));
        reset();
        map.register(this);
    }

    SimConfig liveConfig() {
        SimConfig c = new SimConfig();
        c.simHardwareMap = map;
        c.loopTimeMs = 10;
        c.field = SeasonField.BIOBUZZ;
        // Auto-configuration would rewrite AdvantageScope's saved layout and user assets.
        c.autoConfigureAscope = false;
        return c;
    }

    @Override public void registerDevices(SimHardwareMap map) {
        map.register(INTAKE_MOTOR, intake);
        map.register(TRIGGER_MOTOR, trigger);
        map.register(LAUNCH_MOTOR_POLLEN, flywheel);
        map.register(TURRET_SERVO_1, axon(0));
        map.register(TURRET_SERVO_2, axon(1));
        map.register(TURRET_HALL, new SimTouchSensor() {
            @Override public boolean isPressed() { return turret.hall(); }
        });
        map.register(FLOWER_RAMP_SERVO_LEFT, left);
        map.register(FLOWER_RAMP_SERVO_RIGHT, right);
        // The removed gate is still looked up by RobotHardware. It cannot obstruct a piece.
        map.register("pollen_gate_servo", new SimServo());
        map.register(INTAKE_QUEUE_BEAM, beam(() -> flow.queueBlocked()));
        map.register(POLLEN_EXIT_BEAM, beam(() -> flow.exitBlocked()));
        // The diagnostic OpMode reads the mouth directly. Approximate a beam
        // across the funnel entrance before the queue pulse.
        map.register(INTAKE_MOUTH_BEAM, beam(() -> scenario.beams != Scenario.Beams.MISSING &&
                ((physics != null && !physics.mouth.isEmpty()) ||
                 (flow.pickupProgress() > 0 && flow.pickupProgress() < .5))));
        map.register(LIMELIGHT, vision.camera);
        // ElementVision's webcam. The desktop VisionPortal stand-in never opens it.
        map.register(LOGITECH, mock(WebcamName.class, withSettings().stubOnly()));
        ServoImplEx light = mock(ServoImplEx.class, withSettings().stubOnly());
        doAnswer(a -> { lightPosition = a.getArgument(0); return null; }).when(light).setPosition(anyDouble());
        when(light.getPosition()).thenAnswer(a -> lightPosition);
        map.register(LIGHT, light);
    }

    private CRServo axon(int index) {
        CRServo servo = mock(CRServo.class, withSettings().stubOnly());
        doAnswer(a -> {
            double v = a.getArgument(0);
            servoPower[index] = Double.isFinite(v) ? Math.max(-1, Math.min(1, v)) : 0;
            return null;
        }).when(servo).setPower(anyDouble());
        when(servo.getPower()).thenAnswer(a -> servoPower[index]);
        return servo;
    }

    private static DigitalChannel beam(BooleanSupplier blocked) {
        DigitalChannel channel = mock(DigitalChannel.class, withSettings().stubOnly());
        when(channel.getMode()).thenReturn(DigitalChannel.Mode.INPUT);
        when(channel.getState()).thenAnswer(a -> !blocked.getAsBoolean());
        return channel;
    }

    @Override public void reset() {
        turret = new TurretAxis(scenario);
        flow = new PollenFlow(scenario, new PollenField(scenario.supply), Math.max(0, scenario.preload));
        left.setPosition(FLOWER_RAMP_LEFT_RETRACTED_POS);
        right.setPosition(FLOWER_RAMP_RIGHT_RETRACTED_POS);
        servoPower[0] = servoPower[1] = lightPosition = rampSpeed = ramp = logElapsed = 0;
        rampDown = false;
        vision.camera.stop();
        signals.clear();
    }

    // Symmetric acceleration and braking at full travel. Compute the switch
    // point from position and speed so a reversal first slows the moving ramp.
    private void moveRamp(boolean lowering, double dt) {
        double direction = lowering ? 1 : -1;
        double time = lowering ? scenario.rampDownSeconds : scenario.rampUpSeconds;
        double acceleration = 4 / (time*time);
        double distance = lowering ? 1-ramp : ramp;
        double speed = rampSpeed * direction;
        double peak = Math.sqrt(acceleration*distance + speed*speed/2);
        double up = Math.min(dt, Math.max(0, (peak-speed) / acceleration));
        double travel = up*(speed + acceleration*up/2);
        speed += acceleration*up;
        double down = Math.min(dt-up, Math.max(0, speed / acceleration));
        travel += down*(speed - acceleration*down/2);
        ramp += direction*travel;
        rampSpeed = direction*(speed - acceleration*down);
        if (ramp >= 1-1e-9 || ramp <= 1e-9) {
            ramp = ramp > .5 ? 1 : 0;
            rampSpeed = 0;
        }
        rampDown = lowering && ramp == 1;
    }

    @Override public void update(double dt) {
        beforeStep.run();
        if (!Double.isFinite(dt) || dt <= 0) return;
        // Avoid replaying suspended laptop time as a burst of invisible beam crossings.
        dt = Math.min(dt, 0.05);
        turret.step(dt, servoPower[0], servoPower[1]);
        boolean lowering = Math.abs(left.getPosition() - FLOWER_RAMP_LEFT_LOWERED_POS) < 0.01
                && Math.abs(right.getPosition() - FLOWER_RAMP_RIGHT_LOWERED_POS) < 0.01;
        double oldRamp = ramp;
        moveRamp(lowering, dt);
        double servoAmps = 3 * Math.abs(turret.appliedPower) + (oldRamp == ramp ? 0 : 2);
        double driveAmps = drive.amps() + (physics == null ? 0 : drive.pushAmps(physics.pushNewtons));
        battery.step(dt, driveAmps, intake.amps() + trigger.amps() + flywheel.amps(), servoAmps);
        double remaining = dt;
        while (remaining > 0) {
            double step = Math.min(remaining, 0.02);
            int source = physics == null ? flow.field.contact(drive.getPosition(), rampDown) : physics.source(this);
            int ejected = flow.ejected, collected = flow.collected;
            PollenScene scene = flow.field.scene;
            scene.advance(step);
            if (flow.step(step, source, intake.rollerFraction(), trigger.getVelocity(), flywheel.speed)) {
                signals.onExit(this);
                // BRIDGE: the helper flies the piece from the same muzzle state the display arc uses.
                if (physics == null) scene.release(this, false);
                else physics.launches.add(PollenScene.launch(this, false));
                flywheel.feed(flow.shots.speedScale);
            }
            if (flow.ejected != ejected) {
                if (physics == null) scene.release(this, true);
                else physics.ejects.add(PollenScene.launch(this, true));
            }
            if (physics != null && flow.collected != collected && scenario.supply != Scenario.Supply.BENCH) physics.mouth.remove(0);
            remaining -= step;
        }
        if (physics != null) {
            physics.step(this, dt);
            double[] at = PhysicsWorld.toFtc(drive.getPosition());
            double yaw = MechanismPoses.yaw(this);
            if (cameras != null) {
                cameras.publish(new CameraFeed.Snapshot(physics.time, at[0], at[1], at[2], yaw, physics.pollen,
                        physics.redNectar, physics.blueNectar, physics.redAngle, physics.blueAngle, physics.tags, physics.walls,
                        physics.frameYaw, physics.flowers, MechanismPoses.color(lightPosition).name()));
            }
            vision.see(at[0], at[1], at[2], yaw, physics);
        }
        intake.blocked = flow.jammed;
        // The field hinges need the same sample cadence as the chassis pose.
        if (Logger.isRunning()) signals.logComponents(this);
        logElapsed += dt;
        if (Logger.isRunning() && logElapsed >= 0.009) {
            signals.log(this);
            logElapsed = 0;
        }
    }

    /** Stops the Node helpers. The JVM's shutdown hooks do the same for Live and Replay. */
    void close() {
        if (cameras != null) cameras.close();
        if (physics != null) physics.close();
    }
}
