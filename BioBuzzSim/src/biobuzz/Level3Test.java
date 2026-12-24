package biobuzz;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.robot.Intake;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
import org.firstinspires.ftc.teamcode.robot.Trigger;
import org.junit.Test;
import org.psilynx.psikit.core.wpi.math.Pose3d;
import org.psilynx.psikit.core.wpi.math.Rotation3d;

import static biobuzz.MechanismsTest.scenario;
import static biobuzz.MechanismsTest.stepRollers;
import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;
import static org.junit.Assert.*;

public class Level3Test {
    private static void powers(Rig r, double... v) {
        String[] ports = {FRONT_LEFT_MOTOR_NAME, FRONT_RIGHT_MOTOR_NAME, BACK_LEFT_MOTOR_NAME, BACK_RIGHT_MOTOR_NAME};
        for (int i = 0; i < 4; i++) r.map.get(DcMotorEx.class, ports[i]).setPower(v[i]);
    }

    @Test public void wheelPhasesFollowMecanumMixAndReset() {
        Rig r = new Rig(scenario("volts","12"));
        for (double[] mix : new double[][]{{1,1,1,1}, {-1,1,1,-1}, {-1,1,-1,1}}) {
            r.map.reset();
            r.drive.setPosition(new MotionVector(70,70,0));
            powers(r, mix);
            for (int j=0; j<10; j++) r.drive.update(.005);
            Pose3d[] parts = MechanismPoses.sample(r);
            for (int i=0; i<4; i++) {
                double angle = parts[9+i].getRotation().getY();
                assertEquals(mix[i], Math.signum(angle), 0);
                assertEquals(r.drive.wheelAngles[i], angle, 1e-6);
            }
        }
        r.map.reset();
        assertArrayEquals(new double[4], r.drive.wheelAngles, 0);
    }

    @Test public void twoFloodlightsFollowOnePwmCommandAndGoDark() {
        Rig r = new Rig(scenario());
        RobotHardware hw = new RobotHardware();
        hw.init(r.map);
        Lights lights = new Lights(hw.light);
        for (Lights.LightColor color : Lights.LightColor.values()) {
            lights.setColor(color);
            assertEquals(color, MechanismPoses.color(r.lightPosition));
            Pose3d[] p = MechanismPoses.sample(r);
            int lit = 0;
            for (int i=MechanismPoses.FIRST_LAMP; i<MechanismPoses.FIRST_HIVE; i++) if (p[i].getZ() > 0) {
                lit++;
                assertEquals(color.ordinal()-1, i-13);
            }
            assertEquals(color == Lights.LightColor.OFF ? 0 : 1, lit);
        }
        lights.shutDownLight();
        assertEquals(Lights.LightColor.OFF, MechanismPoses.color(r.lightPosition));
    }

    private double coast(String brake) {
        Rig r = new Rig(scenario("volts","12","driveTurnBrake",brake));
        r.drive.setPosition(new MotionVector(70,70,0));
        powers(r,-1,1,-1,1);
        for (int i=0;i<60;i++) r.drive.update(.005);
        double heading = r.drive.getPosition().theta;
        powers(r,0,0,0,0);
        for (int i=0;i<150;i++) r.drive.update(.005);
        return r.drive.getPosition().theta - heading;
    }

    @Test public void yawBrakeShortensCoastWithoutSnapping() {
        double normal = coast("16");
        assertTrue(normal > 0 && normal < .5 * coast("0"));
    }

    private static Rig row(int n, int preload, double friction, int forced) {
        org.junit.Assume.assumeTrue(PhysicsBridgeTest.helper().equals(PhysicsBridge.SCRIPT));
        Rig r = new Rig(scenario("physics","BRIDGE", "intakeRow", String.valueOf(n),
                "preload", String.valueOf(preload), "rollerResponseMs","0",
                "funnelFriction", String.valueOf(friction), "jamOnPickup", String.valueOf(forced)));
        r.drive.setPosition(PhysicsWorld.toPedro(.75, -1, 0));
        r.intake.setPower(1);
        return r;
    }

    @Test public void simultaneousRowsCanWedgeAtTheNeckAndNeedSustainedReverse() {
        for (int n = 2; n <= 4; n++) {
            Rig r = row(n, 0, .6, 0);
            try {
                for (int i=0; i<100; i++) {
                    stepRollers(r);
                    assertEquals(40, r.physics.pollen.length + PollenScene.carried(r).length);
                    if (i < 10) assertFalse("no jam out in front", r.flow.jammed);
                }
                assertEquals(n, r.physics.peakContacts);
                assertEquals(2, r.physics.mouth.size());
                assertTrue(r.flow.jammed);
                assertEquals(0, r.intake.rollerFraction(), 0);
                assertEquals(0, r.flow.count);
                assertFalse(r.flow.queueBlocked());
                r.intake.setPower(-1);
                for (int i=0; i<10; i++) stepRollers(r);
                assertTrue(r.flow.jammed);
                r.intake.setPower(0);
                stepRollers(r);
                r.intake.setPower(-1);
                for (int i=0; i<14; i++) stepRollers(r);
                assertTrue(r.flow.jammed);
                stepRollers(r);
                assertFalse(r.flow.jammed);
                assertEquals(0, r.physics.mouth.size());
                assertEquals(40, r.physics.pollen.length);
            } finally { r.close(); }
        }
    }

    @Test public void fifthPollenIsMostlyInsideAndCannotJamAloneEvenWithFaultEnabled() {
        Rig r = row(1, 4, .6, 1);
        try {
            for (int i=0; i<100; i++) stepRollers(r);
            assertEquals(1, r.physics.peakContacts);
            assertEquals(5, PollenScene.carried(r).length);
            assertFalse(r.flow.jammed);
            double x = PollenScene.carried(r)[4].getX() - r.drive.getPosition().toFtcCoords().x;
            assertEquals(.008, x + Funnel.RADIUS - Funnel.FRONT, .0002);
        } finally { r.close(); }
    }

    @Test public void holdingFirePullsBothWaitingPiecesThroughWithoutCyclingTheIntake() {
        Rig r = row(2, 4, 0, 0);
        try {
            for (int i=0; i<100; i++) stepRollers(r);
            assertEquals(4, r.flow.count);
            assertEquals(2, r.physics.mouth.size());
            assertFalse(r.flow.jammed);
            Intake intake = new Intake(r.intake, r.left, r.right);
            Trigger trigger = new Trigger(r.trigger);
            int queueEdges = 0, exitEdges = 0;
            for (int i=0; i<210; i++) {
                boolean queue = r.flow.queueBlocked(), exit = r.flow.exitBlocked();
                intake.updateIntake(trigger.fire(true, true), false, false);
                r.flywheel.speed = 1400;
                stepRollers(r);
                if (!queue && r.flow.queueBlocked()) queueEdges++;
                if (!exit && r.flow.exitBlocked()) exitEdges++;
                assertTrue(r.flow.count <= PollenFlow.CAPACITY);
                assertEquals(6, PollenScene.carried(r).length + r.flow.exited);
                assertEquals(40, r.physics.pollen.length + PollenScene.carried(r).length);
            }
            assertEquals(6, r.flow.exited);
            assertEquals(6, exitEdges);
            assertEquals(2, queueEdges);
            assertEquals(2, r.flow.collected);
            assertTrue(r.physics.mouth.isEmpty());
        } finally { r.close(); }
    }

    @Test public void simultaneousGripAloneDoesNotGuaranteeAJam() {
        for (int force : new int[]{0, 1}) {
            Rig r = row(4, 0, 0, force);
            try {
                for (int i=0; i<240; i++) stepRollers(r);
                assertEquals(force, r.flow.jams);
                assertEquals(force == 0 ? 4 : 0, r.flow.collected);
                assertEquals(40, r.physics.pollen.length + PollenScene.carried(r).length);
            } finally { r.close(); }
        }
    }

    @Test public void reverseRetracesThePartlyCompletedPickup() {
        Rig r = row(1, 0, .6, 0);
        try {
            for (int i=0; i<24; i++) stepRollers(r);
            Pose3d before = PollenScene.carried(r)[0];
            assertTrue(r.flow.pickupProgress() > .4);
            r.intake.setPower(-1);
            stepRollers(r);
            Pose3d after = PollenScene.carried(r)[0];
            assertTrue(after.getX() > before.getX());
            assertTrue(after.getTranslation().getDistance(before.getTranslation()) < .025);
            for (int i=0; i<40; i++) stepRollers(r);
            assertEquals(0, r.flow.collected);
            assertEquals(40, r.physics.pollen.length);
            assertTrue(r.physics.mouth.isEmpty());
        } finally { r.close(); }
    }

    @Test public void offCenterFlowerPickupStartsAtTheStackAndSlidesToTheFunnel() {
        org.junit.Assume.assumeTrue(PhysicsBridgeTest.helper().equals(PhysicsBridge.SCRIPT));
        Rig r = new Rig(scenario("physics","BRIDGE","preload","4","intakeGripMs","45"));
        try {
            r.drive.setPosition(PhysicsWorld.toPedro(-1.46,-.52,Math.PI));
            r.left.setPosition(FLOWER_RAMP_LEFT_LOWERED_POS);
            r.right.setPosition(FLOWER_RAMP_RIGHT_LOWERED_POS);
            r.intake.setPower(1);
            for (int i=0; i<150 && r.physics.mouth.isEmpty(); i++) stepRollers(r);
            assertEquals(1, r.physics.mouth.size());
            Pose3d first = PollenScene.carried(r)[4];
            assertEquals(-1.7282, first.getX(), .008);
            assertEquals(-.5942, first.getY(), .008);
            stepRollers(r);
            Pose3d next = PollenScene.carried(r)[4];
            assertTrue(next.getY() > first.getY());
            assertTrue(Math.hypot(first.getX()-next.getX(), first.getY()-next.getY()) < .009);
        } finally {
            r.close();
        }
    }

    @Test public void twoMouthPiecesStayVisibleAndReturnToFieldOnReverse() {
        org.junit.Assume.assumeTrue(PhysicsBridgeTest.helper().equals(PhysicsBridge.SCRIPT));
        Rig r = new Rig(scenario("physics","BRIDGE","preload","4","funnelFriction","1.2","jamOnPickup","1"));
        try {
            r.drive.setPosition(PhysicsWorld.toPedro(-1.46,-.5942,Math.PI));
            r.left.setPosition(FLOWER_RAMP_LEFT_LOWERED_POS);
            r.right.setPosition(FLOWER_RAMP_RIGHT_LOWERED_POS);
            r.intake.setPower(1);
            for (int i=0; i<190; i++) {
                stepRollers(r);
                assertEquals(40, r.physics.pollen.length + PollenScene.carried(r).length);
            }
            Pose3d[] pieces = PollenScene.carried(r);
            assertEquals(6, pieces.length);
            assertEquals("sequential single-file arrivals never jam", 0, r.flow.jams);
            assertTrue(Math.abs(pieces[4].getY() - pieces[5].getY()) > .071);
            assertEquals(4, r.flow.count);
            assertEquals(0, r.flow.collected);
            assertFalse(r.flow.queueBlocked());
            r.intake.setPower(-1);
            for (int i=0; i<18; i++) stepRollers(r);
            assertEquals(0, r.physics.mouth.size());
            assertEquals(36, r.physics.pollen.length);
            assertEquals(4, r.flow.count);
        } finally {
            r.close();
        }
    }

    private static Pose3d piece(double x, double y, double z) {
        return new Pose3d(x,y,z,Rotation3d.kZero);
    }

    @Test public void flowerScoringFollowsAPushedAndLeaningBracket() {
        MatchScore m = new MatchScore();
        m.begin(false, AllianceColor.BLUE, false);
        Pose3d[] mounts = MatchScore.restingFlowers();
        mounts[0] = new Pose3d(-1.7882,-.5942,0,new Rotation3d(0,-.09,0));
        Pose3d[] empty = {};
        Pose3d[] blue = {piece(-1.833,-.5942,.50)};
        m.update(0,0,0,empty,empty,blue,mounts);
        assertEquals(1,m.blue.flowers);
        m.update(0,0,0,empty,empty,blue);
        assertEquals(0,m.blue.flowers);
    }

    @Test public void endOfPeriodProjectionsKeepAutoAndDistinguishOwnerAndBonus() {
        MatchScore m = new MatchScore();
        Pose3d[] pollen = {piece(-1.71,1.40,.0355),piece(-1.7282,-.5942,.20),piece(-1.7282,-.5942,.0355)};
        Pose3d[] red = {piece(-1.7282,-.5942,.12)};
        Pose3d[] blue = {piece(-1.7282,-.5942,.29)};
        m.begin(true,AllianceColor.BLUE,false);
        m.update(0,1.6256,0,pollen,red,blue);
        m.blue.tips = 1;
        m.update(.89,1.45,0,pollen,red,blue);
        assertEquals(28,m.blue.total(true));
        assertEquals(0,m.red.total(true));
        m.begin(false,AllianceColor.BLUE,true);
        m.blue.cellPollen = 1;
        m.blue.cellNectar = 2;
        m.update(.89,1.45,.2,pollen,red,blue);
        assertEquals(3,m.blue.flowers);
        assertEquals(1,m.blue.garden);
        assertEquals(46,m.blue.total(false));
        assertEquals(5,m.red.total(false));
        m.begin(true,AllianceColor.RED,false);
        m.update(0,-1.6256,0,pollen,red,blue);
        m.update(-.89,-1.45,0,pollen,red,blue);
        assertEquals(8,m.red.autoRobot);
        assertEquals(0,m.blue.autoRobot);
    }
}
