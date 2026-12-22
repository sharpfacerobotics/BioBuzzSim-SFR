package biobuzz;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.codeblooded.ftcodesim.ascope.boundaries.MotionVector;
import org.firstinspires.ftc.teamcode.robot.Lights;
import org.firstinspires.ftc.teamcode.robot.RobotHardware;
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

    @Test public void deterministicJamNeedsSustainedReverseBeforeReload() {
        Rig r = new Rig(scenario("supply","BENCH","jamOnPickup","2","rollerResponseMs","0"));
        r.intake.setPower(1);
        for (int i=0; i<100; i++) stepRollers(r);
        assertTrue(r.flow.jammed);
        assertEquals(0, r.intake.rollerFraction(), 0);
        assertEquals(1, r.flow.count);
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
        r.intake.setPower(1);
        for (int i=0; i<120; i++) stepRollers(r);
        assertEquals(4, r.flow.count);
        assertEquals(4, r.flow.collected);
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
        Rig r = new Rig(scenario("physics","BRIDGE","preload","4"));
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
