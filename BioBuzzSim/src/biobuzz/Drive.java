package biobuzz;

import com.pedropathing.algorithm.ForesightConfig;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimDrivetrainMotor;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;

/** Jacob's mecanum dynamics with a separate simulator calibration. */
final class Drive extends SimulatedMecanum {
    // goBILDA 5203 435 RPM: 18.7 kg*cm (1.834 N*m) stall torque at 9.2 A stall current, 12 V.
    static final double TORQUE_PER_AMP = 1.834 / 9.2;
    static final double WHEEL_METERS = 1.889765 / 39.37;
    // With physics=BRIDGE the helper owns the true pose. FTCodeSim's dynamics still turn motor powers
    // into the free-running field velocity the wheels are trying to make: the command we send.
    boolean bridged;
    private MotionVector free = new MotionVector(0, 0, 0);
    private boolean touching;
    private final double turnBrake;
    private final SimMecanumConfig calibration;
    final double[] wheelAngles = new double[4];

    Drive(Scenario scenario) { this(settings(scenario), scenario.driveTurnBrake); }

    private Drive(SimMecanumConfig calibration, double turnBrake) {
        super(calibration);
        this.calibration = calibration;
        this.turnBrake = turnBrake;
    }

    @Override public void update(double dt) {
        if (!bridged) {
            integrate(dt);
            return;
        }
        MotionVector actual = velocity, pose = position;
        velocity = free;
        // The dynamics depend only on velocity and heading. Integrate from the field centre so
        // FTCodeSim's own (smaller, 141.5 in) boundary never clips the command: the helper owns walls.
        position = new MotionVector(141.5 / 2, 141.5 / 2, pose.theta);
        integrate(dt);
        free = velocity;
        // Undo FTCodeSim's own integration. Rig.update applies the helper's pose in this same tick,
        // before the Pinpoint reads it. Wheel encoders keep the free speed: wheels slip on the tiles.
        position = pose;
        velocity = actual;
    }

    private void integrate(double dt) {
        double before = velocity.theta;
        super.update(dt);
        if (!(dt > 0) || !Double.isFinite(dt)) return;
        // Mecanum yaw component. Dampen only excess spin when motor effort eases or reverses.
        // Never read a Pedro goal, snap to a heading or change the translation calibration.
        double effort = (-motors[0].getPower() + motors[1].getPower()
                - motors[2].getPower() + motors[3].getPower()) / 4;
        double spin = velocity.theta;
        double wanted = effort * calibration.maxAngularVelocity * hardwareMap.getVoltage() / calibration.nominalVoltage;
        double allowed = Math.max(0, Math.signum(spin) * wanted);
        double delta = 0;
        if (turnBrake > 0 && spin * before > 0 && Math.abs(spin) > allowed) {
            delta = Math.copySign((Math.abs(spin) - allowed) * -Math.expm1(-turnBrake * dt), -spin);
        }
        velocity.theta += delta;
        position.theta += delta * dt;
        for (int i = 0; i < 4; i++) {
            // Same wheelbase/track lever arm as SimulatedMecanum. Keep the encoder and
            // CAD phases on the wheel side of the contact model so a stalled robot can slip.
            double arm = (calibration.trackWidth + calibration.wheelbase) / 2;
            double omega = motorAngularVelocities[i] + (i % 2 == 0 ? -1 : 1) * delta * arm / calibration.wheelRadius;
            motorAngularVelocities[i] = omega;
            motors[i].setVelocity(omega);
            wheelAngles[i] = Math.IEEEremainder(wheelAngles[i] + omega * dt, 2 * Math.PI);
        }
    }

    /** Commanded field velocity, Pedro inches/s and rad/s. */
    MotionVector commanded() { return free; }

    /** The helper's result. Away from walls the intent follows reality, so pushes by pieces don't drift. */
    void place(MotionVector pose, MotionVector fieldVelocity, boolean contact) {
        position = pose;
        velocity = fieldVelocity;
        touching = contact;
        if (!contact) free = fieldVelocity;
        // Replace the pose FTCodeSim logged before the correction. Same key, same cycle: last write wins.
        position.log("Mecanum/position", SourceType.ROBOT_MECANUM_BASE);
    }

    boolean touching() { return touching; }

    @Override public void reset() {
        super.reset();
        free = new MotionVector(0, 0, 0);
        touching = false;
        java.util.Arrays.fill(wheelAngles, 0);
    }

    private static SimMecanumConfig settings(Scenario s) {
        SimMecanumConfig c = new SimMecanumConfig();
        c.frontLeftMotorName = FRONT_LEFT_MOTOR_NAME;
        c.frontRightMotorName = FRONT_RIGHT_MOTOR_NAME;
        c.backLeftMotorName = BACK_LEFT_MOTOR_NAME;
        c.backRightMotorName = BACK_RIGHT_MOTOR_NAME;
        ForesightConfig robot = Constants.foresightConfig;
        c.foresightConfig = new ForesightConfig(f -> {
            f.maxAchievableForwardVelocity.set(s.driveForward);
            f.maxAchievableStrafeVelocity.set(s.driveStrafe);
            f.naturalForwardDeceleration.set(robot.naturalForwardDeceleration.get());
            f.naturalStrafeDeceleration.set(robot.naturalStrafeDeceleration.get());
            f.quadraticBrakeCoefficients.set(robot.quadraticBrakeCoefficients.get());
            f.linearBrakeCoefficients.set(robot.linearBrakeCoefficients.get());
            f.headingBrakeCoefficients.set(robot.headingBrakeCoefficients.get());
        });
        c.wheelbase = c.trackWidth = 16;
        c.wheelRadius = 1.889765;
        c.staticVelocityRegion = 1;
        c.staticFriction = .5;
        c.nominalVoltage = 12;
        double massScale = 14.5 / s.robotMassKg;
        c.maxAcceleration = s.driveAccel * massScale;
        c.turnNaturalDeceleration = 2.5;
        c.maxTurnAccel = Math.toRadians(s.driveTurnAccel) * massScale;
        c.maxAngularVelocity = Math.toRadians(s.driveTurn);
        c.field = SeasonField.BIOBUZZ;
        c.robotGeometry = new RobotGeometry(16, 16, 0, -2);
        c.robotModel = SourceType.ROBOT_MECANUM_BASE;
        return c;
    }

    double amps() {
        double total = 0;
        double freeSpeed = 435 * Math.PI / 30 * hardwareMap.getVoltage() / 12;
        for (SimDrivetrainMotor motor : motors) {
            total += Battery.motorAmps(motor.getPower(), motor.getVelocity() / freeSpeed);
        }
        return total;
    }

    /**
     * Extra supply current while the helper says the drive is pushing a structure with F newtons.
     * amps() sees free-spinning wheels, so it misses the load. Holding F takes wheel torque F*r, shared
     * by four motors, and motor current is torque / Kt: extra = F * r / Kt (about 0.24 A per newton).
     * It is capped so the total never exceeds what the existing model gives four stalled motors at
     * their present power: sum of Battery.motorAmps(power, 0) - amps().
     */
    double pushAmps(double newtons) {
        if (!(newtons > 0)) return 0;
        double stalled = 0;
        for (SimDrivetrainMotor motor : motors) stalled += Battery.motorAmps(motor.getPower(), 0);
        return Math.max(0, Math.min(newtons * WHEEL_METERS / TORQUE_PER_AMP, stalled - amps()));
    }
}
