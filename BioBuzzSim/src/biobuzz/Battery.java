package biobuzz;

import org.codeblooded.ftcodesim.hardware.devices.SimVoltageSensor;

/** Shared supply. Currents are first-order estimates for voltage sag, not hub measurements. */
final class Battery extends SimVoltageSensor {
    private final Scenario scenario;
    private volatile double voltage;
    double amps;

    Battery(Scenario scenario) {
        this.scenario = scenario;
        reset();
    }

    @Override public void reset() {
        voltage = scenario.volts;
        amps = 0;
    }

    @Override public double getVoltage() { return voltage; }

    // Motor effort falls as back EMF rises. Approximate supply current after PWM.
    static double motorAmps(double power, double speedFraction) {
        double demand = Math.max(0, Math.abs(power) - Math.signum(power) * speedFraction);
        return Math.abs(power) * (1.5 + 9 * Math.min(1, demand));
    }

    void step(double dt, double driveAmps, double motorAmps, double servoAmps) {
        amps = 1 + driveAmps + motorAmps + servoAmps;
        double target = Math.max(8, scenario.volts - scenario.batteryOhms * amps);
        double tau = target < voltage ? .045 : .22;
        voltage += (target - voltage) * -Math.expm1(-dt / tau);
    }
}
