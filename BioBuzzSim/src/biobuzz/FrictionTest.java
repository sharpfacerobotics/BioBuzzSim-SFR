package biobuzz;

import org.junit.Test;

import static biobuzz.MechanismsTest.scenario;
import static org.junit.Assert.*;

/** Static and kinetic friction in the turret and flywheel, and jams from the funnel's shape. */
public class FrictionTest {
    private static double settle(String volts, double power) {
        Rig r = new Rig(scenario("volts", volts));
        r.flywheel.setPower(power);
        for (int i = 0; i < 3000; i++) r.flywheel.update(.01);
        return r.flywheel.getVelocity();
    }

    @Test public void shootingSpeedTakesTheReportedPowerAndSurvivesALowBattery() {
        assertEquals(1400, settle("12.5", .70), 3);
        // The team's voltage compensation raises power as the battery sags. It runs out just under 9 V.
        assertTrue(settle("9", 1) > 1400);
        assertTrue(settle("8.4", 1) < 1400);
    }

    @Test public void flywheelNeedsMoreToStartThanToKeepTurning() {
        assertEquals(0, settle("12", .105), 0);
        Rig r = new Rig(scenario("volts", "12"));
        r.flywheel.speed = 100;
        r.flywheel.setPower(.105);
        for (int i = 0; i < 3000; i++) r.flywheel.update(.01);
        assertTrue(r.flywheel.getVelocity() > 10);
    }

    @Test public void velocityModeCannotExceedWhatFrictionLeaves() {
        Rig r = new Rig(scenario("volts", "12"));
        r.flywheel.setVelocity(1400);
        for (int i = 0; i < 3000; i++) r.flywheel.update(.01);
        assertEquals(1400, r.flywheel.getVelocity(), 1);
        r.flywheel.setVelocity(2700);
        for (int i = 0; i < 3000; i++) r.flywheel.update(.01);
        assertTrue(r.flywheel.getVelocity() < 2100);
    }

    @Test public void turretSticksAtRestButKeepsMovingOnTheSamePower() {
        TurretAxis t = new TurretAxis(scenario());
        for (int i = 0; i < 100; i++) t.step(.01, .024, .024);
        assertEquals(0, t.ticks, 0);
        for (int i = 0; i < 30; i++) t.step(.01, .05, .05);
        double at = t.ticks;
        assertTrue(at > 0);
        for (int i = 0; i < 100; i++) t.step(.01, .024, .024);
        double later = t.ticks;
        for (int i = 0; i < 100; i++) t.step(.01, .024, .024);
        assertTrue("kinetic friction is lower", t.ticks > later);
    }

    @Test public void onlyPairsThatArriveSideBySideWedgeInTheFunnel() {
        double[] left = {.25, .05, .0355}, right = {.252, -.05, .0355};
        assertTrue(Funnel.wedges(left, 0, right, .6));
        assertFalse("friction off", Funnel.wedges(left, 0, right, 0));
        assertFalse("slick walls let go", Funnel.wedges(left, 0, right, .3));
        assertFalse("20 mm of stagger", Funnel.wedges(left, 0, new double[] {.27, -.05, .0355}, .6));
        assertFalse("the first is already going in", Funnel.wedges(left, .2, right, .6));
        assertFalse("single file, as from a FLOWER", Funnel.wedges(left, 0, new double[] {.255, .04, .0355}, .6));
    }

    @Test public void aWedgedPairStallsTheRollersUntilReversed() {
        PollenFlow f = new PollenFlow(scenario("supply", "BENCH"), new PollenField(Scenario.Supply.BENCH), 0);
        f.jam();
        for (int i = 0; i < 200; i++) f.step(.01, PollenField.SOURCES.length, 1, 0, 0);
        assertEquals(0, f.collected);
        for (int i = 0; i < 15; i++) f.step(.01, -1, -1, 0, 0);
        assertFalse(f.jammed);
        assertEquals(1, f.jams);
    }
}
