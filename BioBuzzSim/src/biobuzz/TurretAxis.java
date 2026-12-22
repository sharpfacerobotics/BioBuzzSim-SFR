package biobuzz;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

import java.util.ArrayDeque;

/** Physical yaw and an independent encoder, both positive CCW from robot forward. */
final class TurretAxis {
    static final double TICKS_PER_DEG = RobotConfig.TURRET_TICKS_PER_REV / 360.0;
    private static final double STILL = TICKS_PER_DEG; // 1 deg/s
    private final Scenario scenario;
    private final ArrayDeque<Command> pending = new ArrayDeque<>();
    private double time, lastCommand, travelDegrees;
    double ticks, ticksPerSecond, appliedPower, slipDegrees;

    private static final class Command {
        final double at, power;
        Command(double at, double power) { this.at = at; this.power = power; }
    }

    TurretAxis(Scenario scenario) {
        this.scenario = scenario;
        ticks = limit(scenario.turretStart * TICKS_PER_DEG);
    }

    private static double limit(double value) {
        return Math.min(RobotConfig.MAX_TURRET_TICKS, Math.max(RobotConfig.MIN_TURRET_TICKS, value));
    }

    void step(double dt, double left, double right) {
        if (dt <= 0) return;
        double input = (left + right) * .5;
        if (lastCommand != input) {
            pending.addLast(new Command(time + scenario.turretDelayMs / 1000, input));
            lastCommand = input;
        }
        // Split the interval at command edges so a 35 ms delay also works on a 10 ms loop.
        double end = time + dt;
        while (!pending.isEmpty() && pending.peekFirst().at <= end) {
            Command command = pending.removeFirst();
            advance(command.at - time);
            time = command.at;
            appliedPower = command.power;
        }
        advance(end - time);
        time = end;
    }

    private void advance(double dt) {
        if (dt <= 0) return;
        if (travelDegrees >= scenario.slipAfterDegrees) slipDegrees = scenario.encoderSlipDegrees;
        // At rest the bearing and belt hold until the power beats static friction.
        if (Math.abs(ticksPerSecond) < STILL && Math.abs(appliedPower) < scenario.turretStatic) {
            ticksPerSecond = 0;
            return;
        }
        double effort = Math.max(0, Math.abs(appliedPower) - scenario.turretDeadband)
                / (1 - scenario.turretDeadband);
        double target = Math.copySign(Math.min(scenario.turretMax, effort * scenario.turretRate),
                appliedPower) * TICKS_PER_DEG;
        // Integrate the first-order velocity response exactly, including coast at zero input.
        double tau = scenario.turretResponseMs / 1000;
        double change = (target - ticksPerSecond) * (tau == 0 ? 1 : -Math.expm1(-dt / tau));
        double next = ticks + target * dt - change * tau;
        ticksPerSecond += change;
        double physical = limit(next);
        if (physical != next && Math.signum(ticksPerSecond) == Math.signum(next - physical)) ticksPerSecond = 0;
        travelDegrees += Math.abs(physical - ticks) / TICKS_PER_DEG;
        ticks = physical;
        if (travelDegrees >= scenario.slipAfterDegrees) slipDegrees = scenario.encoderSlipDegrees;
    }

    double encoderTicks() { return ticks + slipDegrees * TICKS_PER_DEG; }

    boolean hall() {
        return !scenario.missingHall && Math.abs(ticks) <= .75 * TICKS_PER_DEG;
    }
}
