package biobuzz;

import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.junit.Test;
import org.psilynx.psikit.core.wpi.math.Pose3d;

import static biobuzz.MechanismsTest.scenario;
import static biobuzz.MechanismsTest.stepRollers;
import static org.junit.Assert.*;

public class AnimationTest {
    private static final double EPS = 1e-6;

    @Test public void yawRotatesOnlyTurretAndFlywheelWithIndependentSpin() {
        Rig rig = new Rig(scenario());
        Pose3d[] home = MechanismPoses.sample(rig);
        assertEquals(42, home.length);
        assertEquals(0, home[0].getRotation().getZ(), EPS);
        assertEquals(-.102546, home[2].getX(), EPS);
        rig.turret.ticks = 90 * TurretAxis.TICKS_PER_DEG;
        rig.ramp = 1;
        rig.intake.setPower(1);
        rig.intake.update(.012);
        rig.trigger.setVelocity(2380);
        rig.trigger.update(.012);
        rig.flywheel.setPower(1);
        rig.flywheel.update(.1);
        Pose3d[] moved = MechanismPoses.sample(rig);
        assertEquals(Math.PI / 2, moved[0].getRotation().getZ(), EPS);
        assertEquals(home[0].getX(), moved[0].getX(), EPS);
        assertEquals(0, moved[1].getRotation().getAngle(), EPS);
        assertEquals(-.05088 + .000904, moved[2].getX(), EPS);
        assertEquals(-.051666, moved[2].getY(), EPS);
        assertEquals(home[2].getZ(), moved[2].getZ(), EPS);
        for (int i=0; i<MechanismPoses.FIRST_WHEEL; i++) assertNotEquals(home[i].getRotation(), moved[i].getRotation());
        for (int i=3; i<home.length; i++) assertEquals(home[i].getTranslation(), moved[i].getTranslation());
    }

    @Test public void bentPanelPoseIsIndependentOfRobotTranslationAndYaw() {
        for (double yaw : new double[] {0, 1.3, -2.6, Math.PI}) {
            Pose3d wall = MechanismPoses.wall(new double[]{.9,-1.2,yaw}, 6, new double[]{.018,0,-.03});
            assertEquals(1.821, .9 + Math.cos(yaw)*wall.getX() - Math.sin(yaw)*wall.getY(), EPS);
            assertEquals(-1.189, -1.2 + Math.sin(yaw)*wall.getX() + Math.cos(yaw)*wall.getY(), EPS);
            assertEquals(-.03, Math.IEEEremainder(wall.getRotation().getZ()+yaw,2*Math.PI), EPS);
        }
    }

    @Test public void hingesStayOnSupportAndRotateAboutLocalMinusY() {
        for (double yaw : new double[] {0, 1.3, -2.6, Math.PI}) {
            for (double frame : new double[]{0,-.028,.031}) for (int sign : new int[] {-1,1}) {
                double y = sign*.32375, angle = sign*Math.PI/3;
                Pose3d h = MechanismPoses.hive(new double[] {.9,-1.2,yaw}, frame, y, angle);
                assertEquals(-y*Math.sin(frame), .9 + Math.cos(yaw)*h.getX() - Math.sin(yaw)*h.getY(), EPS);
                assertEquals(y*Math.cos(frame), -1.2 + Math.sin(yaw)*h.getX() + Math.cos(yaw)*h.getY(), EPS);
                assertEquals(1.1165, h.getZ(), EPS);
                assertEquals(-angle, h.getRotation().getY(), EPS);
                assertEquals(1, Math.cos(yaw+h.getRotation().getZ()-frame), EPS);
            }
        }
    }

    @Test public void flowerToFunnelToFlightConservesFieldInventory() {
        Rig rig = new Rig(scenario());
        rig.drive.setPosition(new MotionVector(50.288,130.855,Math.PI/2));
        PollenScene scene = rig.flow.field.scene;
        rig.left.setPosition(org.firstinspires.ftc.teamcode.robot.RobotConfig.FLOWER_RAMP_LEFT_LOWERED_POS);
        rig.right.setPosition(org.firstinspires.ftc.teamcode.robot.RobotConfig.FLOWER_RAMP_RIGHT_LOWERED_POS);
        for (int i=0; i<110; i++) stepRollers(rig);
        assertTrue(rig.rampDown);
        rig.intake.setPower(1);
        Pose3d[] before = scene.pollen(rig);
        assertEquals(40, before.length);
        for (int i=0; i<160; i++) {
            stepRollers(rig);
            Pose3d[] now = scene.pollen(rig);
            assertEquals(40, now.length);
            if (i == 9) {
                // 16 sideline pieces precede the north flower at the start of this run.
                assertNotEquals(before[16], now[16]);
                assertTrue(now[17].getZ() < before[17].getZ());
            }
        }
        assertEquals(4, rig.flow.count);
        assertEquals(0, rig.flow.field.remaining[0]);
        rig.trigger.setVelocity(2380);
        rig.flywheel.speed = 1400;
        for (int i=0; i<110; i++) {
            stepRollers(rig);
            assertEquals(40, scene.pollen(rig).length);
        }
        assertEquals(4, rig.flow.exited);
        assertEquals(0, rig.flow.count);
        assertTrue(scene.pollen(rig)[37].getZ() > 1);
        scene.advance(2);
        for (int i=36; i<40; i++) assertEquals(.03556, scene.pollen(rig)[i].getZ(), EPS);
        assertEquals(8, PollenScene.nectar(true).length);
        assertEquals(8, PollenScene.nectar(false).length);
    }

    @Test public void flightFollowsTurretAtReleaseAndThenIgnoresSubsequentMotion() {
        Rig rig = new Rig(scenario("supply","empty","preload","1","turretStart","90"));
        // A Pedro heading of -90 degrees maps to the positive FTC X axis.
        rig.drive.setPosition(new MotionVector(70.75,70.75,-Math.PI/2));
        rig.trigger.setVelocity(2380);
        rig.flywheel.speed = 1400;
        for (int i=0; i<30 && rig.flow.exited == 0; i++) stepRollers(rig);
        PollenScene scene = rig.flow.field.scene;
        Pose3d initial = scene.pollen(rig)[0];
        assertEquals(1, rig.flow.exited);
        assertEquals(MechanismPoses.PIVOT_X, initial.getX(), EPS);
        rig.turret.ticks = 0;
        rig.drive.setPosition(new MotionVector(50,10,0));
        scene.advance(.5);
        Pose3d apex = scene.pollen(rig)[0];
        assertEquals(initial.getX(), apex.getX(), EPS);
        assertTrue(apex.getY() > initial.getY() + .5);
        // The 76 degree, 1400 ticks/s baseline shot should be near its peak at .5 s.
        assertEquals(1.70, apex.getZ(), .03);
    }

    @Test public void reversingEjectsAtMouthEvenWithMissingBeams() {
        Rig rig = new Rig(scenario("supply","empty","preload","1","beams","missing"));
        rig.drive.setPosition(new MotionVector(70.75,70.75,-Math.PI/2));
        rig.intake.setPower(-1);
        for (int i=0; i<45 && rig.flow.ejected == 0; i++) stepRollers(rig);
        assertEquals(1, rig.flow.ejected);
        Pose3d[] pieces = rig.flow.field.scene.pollen(rig);
        assertEquals(1, pieces.length);
        assertEquals(.265, pieces[0].getX(), EPS);
        assertFalse(rig.flow.queueBlocked());
    }
}
