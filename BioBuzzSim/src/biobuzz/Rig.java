package biobuzz;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.hardware.SimHardwareMap;
import org.codeblooded.ftcodesim.hardware.devices.*;
import org.codeblooded.ftcodesim.simulator.SimConfig;
import org.psilynx.psikit.core.Logger;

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
    PollenFlow flow;
    TurretAxis turret;
    double lightPosition, ramp, logElapsed;
    private double stroke;
    boolean rampDown;
    Runnable beforeStep = () -> {};

    Rig(Scenario scenario) {
        this.scenario = scenario;
        battery = new Battery(scenario);
        map = new SimHardwareMap() {
            @Override public double getVoltage() { return battery.getVoltage(); }
            @Override public SimVoltageSensor getVoltageSensor() { return battery; }
        };
        map.register("voltageSensor", battery);
        drive = map.register(new Drive(scenario));
        map.register(PINPOINT, new SimPinpoint(drive));
        flywheel = new MechanismMotor.Flywheel(scenario, battery);
        trigger = new MechanismMotor(1150, MechanismMotor.GEARED_TPR, battery, scenario.rollerResponseMs / 1000);
        intake = new MechanismMotor(1150, MechanismMotor.GEARED_TPR, battery, scenario.rollerResponseMs / 1000) {
            // Turret.java negates this port. Running the intake must never turn the turret.
            @Override public int getCurrentPosition() { return -(int) Math.round(turret.encoderTicks()); }
            @Override public double getVelocity() { return -turret.ticksPerSecond; }
        };
        vision = new SimVision(scenario.vision);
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
        map.register(INTAKE_MOUTH_BEAM, beam(() -> false));
        map.register(LIMELIGHT, vision.camera);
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
        servoPower[0] = servoPower[1] = lightPosition = stroke = ramp = logElapsed = 0;
        rampDown = false;
        vision.camera.stop();
        signals.clear();
    }

    @Override public void update(double dt) {
        beforeStep.run();
        if (!Double.isFinite(dt) || dt <= 0) return;
        // Avoid replaying suspended laptop time as a burst of invisible beam crossings.
        dt = Math.min(dt, 0.05);
        turret.step(dt, servoPower[0], servoPower[1]);
        boolean lowering = Math.abs(left.getPosition() - FLOWER_RAMP_LEFT_LOWERED_POS) < 0.01
                && Math.abs(right.getPosition() - FLOWER_RAMP_RIGHT_LOWERED_POS) < 0.01;
        double oldStroke = stroke;
        stroke = Math.max(0, Math.min(1, stroke + (lowering ? dt / scenario.rampDownSeconds
                : -dt / scenario.rampUpSeconds)));
        ramp = stroke * stroke * (3 - 2 * stroke);
        rampDown = lowering && stroke >= 1 - 1e-9;
        double servoAmps = 3 * Math.abs(turret.appliedPower) + (oldStroke == stroke ? 0 : 2);
        battery.step(dt, drive.amps(), intake.amps() + trigger.amps() + flywheel.amps(), servoAmps);
        double remaining = dt;
        while (remaining > 0) {
            double step = Math.min(remaining, 0.02);
            int source = flow.field.contact(drive.getPosition(), rampDown);
            int ejected = flow.ejected;
            PollenScene scene = flow.field.scene;
            scene.advance(step);
            if (flow.step(step, source, intake.rollerFraction(), trigger.getVelocity(), flywheel.getVelocity())) {
                signals.onExit(this);
                scene.release(this, false);
                flywheel.feed();
            }
            if (flow.ejected != ejected) scene.release(this, true);
            remaining -= step;
        }
        logElapsed += dt;
        if (Logger.isRunning() && logElapsed >= 0.009) {
            signals.log(this);
            logElapsed = 0;
        }
    }
}
