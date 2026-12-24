package biobuzz;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.robot.Lights.LightColor;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.core.rlog.RLOGWriter;
import org.junit.Test;

import java.io.File;
import java.util.Properties;

import static org.firstinspires.ftc.teamcode.robot.RobotConfig.*;
import static org.junit.Assert.*;

/** A repeatable, isolated contact drill. No OpMode or real robot code drives the test. */
public class ContactReplay {
    private static final double X = -1.48;
    private int tick;

    @Test public void intakeAndFrameImpact() throws Exception {
        int row = Integer.getInteger("biobuzz.intakeRow", 4);
        if (row < 1 || row > 4) throw new IllegalArgumentException("Choose 1 to 4 balls for this drill");
        int load = Integer.getInteger("biobuzz.ramPollen", 8);
        if (load != 8 && load != 4 && load != 5) throw new IllegalArgumentException("Choose 4, 5 or 8 pollen");
        // The partial-load drill aims at the centre of the foot. Keep the
        // original off-centre approach for the miscalibrated eight-ball test.
        double y = load == 8 ? -.62825 : -.602;
        if (load != 8) row = 0; // unobstructed run-up, no intake exercise
        Properties settings = new Properties();
        settings.setProperty("biobuzz.physics", "BRIDGE");
        settings.setProperty("biobuzz.supply", "EMPTY");
        settings.setProperty("biobuzz.intakeRow", Integer.toString(row));
        settings.setProperty("biobuzz.shotSeed", "7");
        settings.setProperty("biobuzz.preload", "4");
        settings.setProperty("biobuzz.funnelFriction", "0.6");
        settings.setProperty("biobuzz.hiveStuckPercent", load == 8 ? "100" : "0");
        String filename = (load == 8 ? "Contact_" + row : "Ram_" + load) + "_" + System.currentTimeMillis() + ".rlog";
        Rig r = new Rig(new Scenario(settings));
        try {
            r.drive.setPosition(PhysicsWorld.toPedro(X, y, 0));
            r.update(.01); // seed an empty world before staging the fixture
            // Resting red CELL A, two rows, 3 mm above the floor. See physics/test/helpers.mjs.
            for (int i=0; i<load; i++) {
                r.physics.ejects.add(new double[] {i<6 ? .24325 : .30647, -.54025 + (i%6)*.073,
                        i<6 ? 1.25867 : 1.29517, 0,0,0});
            }
            for (int i=0; i<row; i++) {
                r.physics.ejects.add(new double[] {X+.25, y + (i-(row-1)/2.0)*.07344, Funnel.RADIUS, 0,0,0});
            }
            Logger.reset();
            Logger.addDataReceiver(new RLOGWriter("sim-logs/", filename));
            Logger.start();
            Logger.setTimeSource(() -> tick*.01);
            ServoImplEx lamps = r.map.get(ServoImplEx.class, LIGHT);
            double peakFlex = 0;
            for (tick=1; tick<=1150; tick++) {
                Logger.periodicBeforeUser();
                r.intake.setPower(row == 0 || tick < 80 ? 0 : tick < 220 ? 1 : tick < 250 ? -1 : 0);
                if (tick == 340 || tick == 440) {
                    for (String motor : new String[] {FRONT_LEFT_MOTOR_NAME, FRONT_RIGHT_MOTOR_NAME,
                            BACK_LEFT_MOTOR_NAME, BACK_RIGHT_MOTOR_NAME}) {
                        r.map.get(DcMotorEx.class, motor).setPower(tick == 340 ? 1 : 0);
                    }
                }
                // Strafe to the open stretch of the -Y perimeter, then back
                // off so the panels can return to their resting positions.
                if (tick == 805 || tick == 895 || tick == 965 || tick == 1000) {
                    double strafe = tick == 805 ? 1 : tick == 965 ? -.5 : 0;
                    r.map.get(DcMotorEx.class, FRONT_LEFT_MOTOR_NAME).setPower(strafe);
                    r.map.get(DcMotorEx.class, FRONT_RIGHT_MOTOR_NAME).setPower(-strafe);
                    r.map.get(DcMotorEx.class, BACK_LEFT_MOTOR_NAME).setPower(-strafe);
                    r.map.get(DcMotorEx.class, BACK_RIGHT_MOTOR_NAME).setPower(strafe);
                }
                LightColor color = tick < 60 ? LightColor.OFF : r.flow.jammed ? LightColor.RED :
                        tick < 340 ? LightColor.GREEN : tick < 800 ? LightColor.BLUE :
                        tick < 1000 ? LightColor.ORANGE : LightColor.OFF;
                lamps.setPosition(color.position);
                r.drive.update(.01);
                r.intake.update(.01);
                r.update(.01);
                peakFlex = Math.max(peakFlex, r.physics.maxWallFlexMm);
                Logger.periodicAfterUser(0, 0);
                assertEquals(load + 4 + row, r.physics.pollen.length + PollenScene.carried(r).length);
                if (tick == 200) {
                    assertEquals(row, r.physics.peakContacts);
                    assertEquals(row > 1, r.flow.jammed);
                    assertEquals(Math.min(2, row), r.physics.mouth.size());
                    assertEquals(load == 8, r.physics.redStuck);
                    assertEquals(0, r.physics.redAngle, .01);
                    assertEquals(0, r.physics.redTips);
                }
                if (tick == 325) {
                    assertFalse(r.flow.jammed);
                    assertTrue(r.physics.mouth.isEmpty());
                }
            }
            System.out.println("Peak panel deflection (mm) " + peakFlex);
            assertTrue("expected visible flex", peakFlex > 10);
            assertTrue("expected wall to settle", r.physics.maxWallFlexMm < 1);
            assertEquals(1, r.physics.redTips);
            assertEquals(-Math.PI/3, r.physics.redAngle, .03);
        } finally {
            Logger.end();
            r.close();
        }
        System.out.println("Contact replay " + new File("sim-logs", filename).getAbsolutePath());
    }
}
