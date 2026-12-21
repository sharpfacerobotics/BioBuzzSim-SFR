package biobuzz;

import com.pedropathing.algorithm.ForesightConfig;
import org.codeblooded.ftcodesim.ascope.SeasonField;
import org.codeblooded.ftcodesim.ascope.SourceType;
import org.codeblooded.ftcodesim.ascope.boundaries.RobotGeometry;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimDrivetrainMotor;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimMecanumConfig;
import org.codeblooded.ftcodesim.hardware.drivetrain.SimulatedMecanum;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;

/** Jacob's mecanum dynamics with a separate simulator calibration. */
final class Drive extends SimulatedMecanum {
    Drive(Scenario scenario) { super(settings(scenario)); }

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
        c.maxAcceleration = s.driveAccel;
        c.turnNaturalDeceleration = 2.5;
        c.maxTurnAccel = Math.toRadians(s.driveTurnAccel);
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
}
