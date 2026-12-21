package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.RobotConfig;

@Autonomous(name = "Parallel Auto Inside Blue Park Bottom", group = "Auto")
public class ParallelAutoInsideBlueParkBottom extends AutoBase {
    public ParallelAutoInsideBlueParkBottom() {
        ALLIANCE = RobotConfig.AllianceColor.BLUE;
        AUTO_SIDE = RobotConfig.AutoSide.INSIDE;

        start = PoseFactory.degrees().of(87.744, 132.218, 270);
    }

    @Override
    protected Command autoRoutine() {
        return sequential(
                waitMs(100),
                run(() -> intakeWanted = true),
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //get park flower
                getParkFlowerUntilFull(),
                run(() -> intakeWanted = true),

                //shoot
                hiveVisionCheckX3(),
                lazy(this::toShootInsideOrWait),
                shootCycle(),

                //park
                toParkBottom(),
                shootCycleForce(),
                end()
        );
    }
}
