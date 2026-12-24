package biobuzz;

import org.codeblooded.ftcodesim.hardware.devices.SimMotor;
import org.codeblooded.ftcodesim.hardware.devices.SimVoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** SDK logical units. Velocity control is limited by the shared battery's available voltage. */
class MechanismMotor extends SimMotor {
    static final double FLYWHEEL_TPR = 28;
    static final double GEARED_TPR = 145.1;
    private final double tpr, ratedTicksPerSec, responseSeconds;
    private final SimVoltageSensor supply;
    private double position;
    double speed;
    boolean blocked;
    private double velocityCommand = Double.NaN;

    MechanismMotor(double rpm, double tpr, SimVoltageSensor battery, double responseSeconds) {
        super(rpm, tpr, battery);
        supply = battery;
        this.tpr = tpr;
        this.responseSeconds = responseSeconds;
        ratedTicksPerSec = rpm * tpr / 60;
    }

    double available() { return ratedTicksPerSec * supply.getVoltage() / 12; }

    @Override public void setPower(double power) {
        velocityCommand = Double.NaN;
        super.setPower(power);
    }

    @Override public void setVelocity(double ticksPerSecond) {
        velocityCommand = ticksPerSecond;
        super.setPower(ticksPerSecond / available());
    }

    @Override public void setVelocity(double speed, AngleUnit unit) {
        setVelocity(speed * tpr / (unit == AngleUnit.DEGREES ? 360 : 2 * Math.PI));
    }

    @Override public double getVelocity(AngleUnit unit) {
        return getVelocity() / tpr * (unit == AngleUnit.DEGREES ? 360 : 2 * Math.PI);
    }

    @Override public double getVelocity() { return speed; }
    @Override public int getCurrentPosition() { return (int) Math.round(position); }

    // The intake SDK port reports the turret encoder. Transport uses actual roller speed.
    double shaftRadians() { return 2 * Math.PI * (position % tpr) / tpr; }
    double rollerFraction() { return Math.max(-1, Math.min(1, speed / ratedTicksPerSec)); }
    double amps() { return Battery.motorAmps(getPower(), speed / available()); }

    @Override public void update(double dt) {
        if (!(dt > 0) || !Double.isFinite(dt)) return;
        boolean regulated = Double.isFinite(velocityCommand);
        double max = available();
        if (regulated) super.setPower(velocityCommand / max);
        double target = targetSpeed(getPower() * max, regulated);
        if (blocked && target > 0) target = 0;
        double change = (target - speed) * (responseSeconds == 0 ? 1 : -Math.expm1(-dt / responseSeconds));
        position += target * dt - change * responseSeconds;
        speed += change;
        if (target == 0 && Math.abs(speed) < 1) speed = 0;
    }

    double targetSpeed(double command, boolean regulated) { return command; }

    @Override public void reset() {
        super.reset();
        position = speed = 0;
        blocked = false;
        velocityCommand = Double.NaN;
    }

    static final class Flywheel extends MechanismMotor {
        private static final double REFERENCE_INERTIA = inertia(1500);
        // Bearing and belt drag at the motor, in ticks/s of lost free speed: stuck until STATIC, then KINETIC
        // plus a share that grows with speed, set so that flywheelHoldPower holds 1400 ticks/s.
        private static final double STATIC = 320, KINETIC = 252, HOLD_SPEED = 1400, HOLD_VOLTS = 12.5;
        private final Scenario scenario;
        private final double drag;
        final double inertia;

        // Six steel discs treated as solid cylinders, plus an estimated wheel and rotor.
        private static double inertia(double grams) { return .5 * (grams / 1000) * .030 * .030 + .000070; }

        Flywheel(Scenario s, SimVoltageSensor battery) {
            // tau = spinUp / -ln(1 - 1400 / top speed) at 12 V for the reference stack.
            super(6000, FLYWHEEL_TPR, battery, s.spinUp / -Math.log1p(-HOLD_SPEED * drag(s) / (2800 - KINETIC))
                    * inertia(s.discGrams) / REFERENCE_INERTIA);
            scenario = s;
            drag = drag(s);
            inertia = inertia(s.discGrams);
        }

        // Simulate the encoder at the hardware boundary. The rotor keeps its actual speed.
        @Override public double getVelocity() {
            double step = scenario.flywheelStepTicksPerSec;
            return step == 0 ? speed : Math.copySign(Math.round(Math.abs(speed) / step) * step, speed);
        }

        /** Command ticks/s needed per ticks/s held, above the constant part. */
        private static double drag(Scenario s) {
            return (s.flywheelHoldPower * 2800 * HOLD_VOLTS / 12 - KINETIC) / HOLD_SPEED;
        }

        @Override double targetSpeed(double command, boolean regulated) {
            // The hub's velocity loop adds whatever power the drag takes, up to what the battery can give.
            double effort = regulated ? available() : Math.abs(command);
            double held = !regulated && speed == 0 && effort < STATIC ? 0 : Math.max(0, effort - KINETIC) / drag;
            return Math.copySign(regulated ? Math.min(Math.abs(command), held) : held, command);
        }

        // Fraction of rim speed transferred by the 72 mm Rhino and stationary
        // guide. Fitted to practice entry height with the measured launch geometry.
        static final double TRANSFER = .488;
        double launchSpeed() {
            return Math.max(0, speed) * 2 * Math.PI * .036 / FLYWHEEL_TPR * TRANSFER * scenario.compression;
        }

        void feed() { feed(1); }

        void feed(double speedScale) {
            if (speed <= 0) return;
            // Calibrate wheel energy loss at 3000 rpm. Both transferred energy and kinetic
            // energy scale with speed squared. More inertia reduces the fractional drop.
            double drop = Math.min(1, scenario.shotDropRpm / 3000);
            double fraction = drop * (2 - drop) * Math.pow(scenario.compression * speedScale, 2)
                    * REFERENCE_INERTIA / inertia;
            speed *= Math.sqrt(Math.max(0, 1 - fraction));
        }
    }
}
