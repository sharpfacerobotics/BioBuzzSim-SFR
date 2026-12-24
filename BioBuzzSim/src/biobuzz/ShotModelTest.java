package biobuzz;

import org.junit.Test;
import static biobuzz.MechanismsTest.scenario;
import static org.junit.Assert.*;

public class ShotModelTest {
    private static Rig rig(String seed) {
        Rig r = new Rig(scenario("shotSeed", seed, "preload", "4", "speedSpreadPercent", "3",
                "pitchSpreadDegrees", "1.2", "feedSpreadPercent", "7", "spinRatio", ".25"));
        r.drive.setPosition(PhysicsWorld.toPedro(.9, 1.1, 0));
        r.flywheel.speed = 1400;
        return r;
    }

    @Test public void spreadIsRepeatableAcrossDifferentStepSizesAndPauses() {
        Rig a = rig("0"), b = rig(Integer.toString(a.flow.shots.seed));
        double previous = 1;
        for (int i = 0; i < 4; i++) {
            for (Rig r : new Rig[]{a,b}) {
                if (r == b) r.flow.step(.02,-1,0,0,1400);
                for (int j=0; j<1000 && r.flow.exited == i; j++)
                    r.flow.step(r == a ? .01 : .003, -1,0,2380,1400);
                assertEquals(i+1, r.flow.exited);
            }
            assertEquals(a.flow.shots.lastDelay,b.flow.shots.lastDelay,0);
            assertNotEquals(previous,a.flow.shots.speedScale,1e-9);
            previous = a.flow.shots.speedScale;
            double[] v = PollenScene.launch(a,false);
            assertArrayEquals(v, PollenScene.launch(b,false), 1e-10);
            double speed = Math.hypot(v[3],v[5]);
            assertEquals(0,v[4],1e-9); // No invented sideways miss.
            assertEquals(speed * .25 / .0355, v[7], 1e-9);
            assertEquals(a.flow.shots.elevation,Math.toDegrees(Math.atan2(v[5],v[3])),1e-8);
            a.signals.onExit(a);
            assertEquals(a.signals.lastExitSpeed,speed,1e-9);
        }
    }

    @Test public void tighterGripTakesMoreFlywheelEnergyAndZeroSpreadIsExact() {
        Rig a = rig("1"), b = rig("1");
        a.flywheel.feed(.95);
        b.flywheel.feed(1.05);
        assertTrue(b.flywheel.speed < a.flywheel.speed);
        ShotModel shots = new ShotModel(scenario());
        for (int i=0;i<4;i++) {
            shots.exit(.17);
            assertEquals(1,shots.feedScale,0);
            assertEquals(1,shots.speedScale,0);
            assertEquals(76,shots.elevation,0);
        }
    }
}
