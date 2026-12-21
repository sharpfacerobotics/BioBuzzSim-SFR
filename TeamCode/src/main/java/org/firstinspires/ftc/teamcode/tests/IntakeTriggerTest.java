package org.firstinspires.ftc.teamcode.tests;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;
@TeleOp(name = "IntakeTriggerTest", group = "Tests")
public class IntakeTriggerTest extends OpMode {
    private RobotHardware robot = new RobotHardware();
    private Intake intake;
    private Trigger trigger;
    public static double error = 0;

    @Override
    public void init() {
        telemetry.addData("Status", "Initialized");
        robot.initIntakeTrigger(hardwareMap);
        intake = new Intake(robot.intakeMotor);
        trigger = new Trigger(robot.triggerMotor);
    }

    @Override
    public void loop() {
        telemetry.addData("Status", "Running");
        double intakePower = 0.0;
        error = -robot.triggerMotor.getVelocity() + 2800;
        if (gamepad1.a) {
            intakePower = 1;
            trigger.stopFiring();
        } else if (gamepad1.b) {
            intakePower = 1;
            trigger.fire(true, true);
        } else if (gamepad1.x) {
            trigger.reverse();
            intakePower = -1.0;
        } else if (gamepad1.y) {
            intakePower = 0.0;
            trigger.fire(true, true);
        }
        else {
            intakePower = 0.0;
            trigger.stopFiring();
        }
        intake.setIntakePower(intakePower);
        telemetry.addData("trigger error", error);
    }

    @Override
    public void stop() {
        intake.setIntakePower(0.0);
        trigger.stopFiring();
    }
}