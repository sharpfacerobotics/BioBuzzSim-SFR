package biobuzz.station;

import biobuzz.Live;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.codeblooded.ftcodesim.simulator.*;
import org.junit.Test;

import javax.imageio.ImageIO;
import java.awt.*;
import java.awt.image.BufferedImage;
import java.io.File;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicReference;
import static biobuzz.station.DriverStation.Phase.*;
import static org.junit.Assert.*;

public class DriverStationTest {
    @Autonomous(name="Match Auto", preselectTeleOp="Match TeleOp")
    public static class Auto extends OpMode {
        public void init() {}
        public void loop() {}
    }
    @TeleOp(name="Match TeleOp")
    public static class Tele extends OpMode {
        public void init() {}
        public void loop() {}
    }

    private DriverStation station() {
        OpModeRegister registry = new OpModeRegister();
        return new DriverStation(new SimConfig(), Arrays.asList(
                new StationMode(Auto.class,registry.toPacket(Auto.class)),
                new StationMode(Tele.class,registry.toPacket(Tele.class))), () -> 12.6);
    }

    @Test public void stationSamplesLatestFrameWithoutSlowingTheMatchClock() {
        double[] battery = {12.6};
        DriverStation ds = new DriverStation(new SimConfig(), station().modes, () -> battery[0], 400);
        ds.select(ds.modes.get(0));
        ds.phase = RUNNING;
        ds.startedAt = 0;
        ds.receive("first");
        ds.tick(29_500_000_000L);
        ds.receive("missed");
        battery[0] = 9.5;
        ds.tick(29_600_000_000L);
        ds.receive("latest");
        battery[0] = 11.45;
        ds.tick(29_899_000_000L);
        assertEquals("first", ds.telemetry);
        assertEquals(12.6, ds.volts, 0);
        ds.tick(29_900_000_000L);
        assertEquals("latest", ds.telemetry);
        assertEquals(11.45, ds.volts, 0);
        assertEquals(9.5, ds.minimum, 0);
        ds.tick(30_000_000_000L);
        assertEquals(STOPPING, ds.phase);
        DriverStation instant = station();
        instant.receive("1");
        instant.tick(0);
        instant.receive("2");
        instant.tick(1);
        assertEquals("2", instant.telemetry);
    }

    @Test public void timerAndSelfExitQueueTeleOpButNeverStartIt() {
        for (boolean timer : new boolean[]{false,true}) {
            DriverStation ds=station();
            ds.select(ds.modes.get(0));
            assertSame(ds.modes.get(1),ds.next);
            ds.startedAt=1;
            ds.phase=RUNNING;
            ds.tick(29_999_999_999L);
            assertEquals(1,ds.seconds(29_999_999_999L));
            assertEquals(RUNNING,ds.phase);
            if(timer) {
                ds.tick(30_000_000_001L);
                assertEquals(STOPPING,ds.phase);
            }
            ds.finished(null);
            assertSame(ds.modes.get(1),ds.selected);
            assertTrue(ds.idle());
            assertNull(ds.next);
        }
    }

    @Test public void pickerManualQueueAndStop() {
        DriverStation ds=station();
        StationView v=new StationView(ds);
        ds.autoQueue=false;
        v.click(45,168);
        v.choose(0);
        assertTrue(ds.auto());
        assertNull(ds.next);
        v.click(40,411);
        assertEquals(StationView.Popup.NEXT,v.popup);
        v.choose(0);
        assertSame(ds.modes.get(1),ds.next);
        ds.phase=READY;
        v.click(40,238);
        ds.finished(null);
        assertTrue(ds.auto());
        assertNull(ds.next);
        v.click(350,168);
        v.choose(0);
        assertFalse(ds.auto());
        assertFalse(ds.timed);
        v.click(305,366);
        assertTrue(ds.timed);
        assertEquals(120,ds.seconds(0));
    }

    @Test public void dataFramesHaveFormattingAndAutoClear() {
        AtomicReference<String> output=new AtomicReference<>();
        StationTelemetry t=new StationTelemetry(output::set);
        t.addData("state",true);
        t.addData("rpm","%.1f",3800.25);
        t.addLine("Running");
        assertTrue(t.update());
        assertEquals("state : true\nrpm : 3800.3\nRunning\n",output.get());
        assertFalse(t.update());
        t.addData("count",4);
        t.update();
        assertEquals("count : 4\n",output.get());
    }

    @Test public void diagnosticsAreDiscoveredByAnnotationAndRenderAtHubAndDesktopSizes() throws Exception {
        Live.enableDiscovery();
        List<StationMode> modes=SimSession.modes();
        if (Boolean.getBoolean("biobuzz.full")) {
            assertTrue(modes.stream().anyMatch(m -> m.type.getName().contains(".tests.")));
            assertTrue(modes.stream().anyMatch(m -> m.type.getName().contains(".tuners.")));
        }
        double[] voltage={13.11};
        DriverStation ds=new DriverStation(new SimConfig(),modes,()->voltage[0]);
        StationView v=new StationView(ds);
        render(v,"station",1280,720);
        v.click(350,168);
        render(v,"teleop",800,480);
        v.open(StationView.Popup.AUTO);
        v.choose(0);
        if(!modes.stream().anyMatch(m -> !m.auto)) return;
        v.open(StationView.Popup.NEXT);
        render(v,"preselect",1280,720);
        v.choose(0);
        assertNotNull(ds.next);
        ds.phase=READY;
        voltage[0]=10.70;
        ds.tick(System.nanoTime());
        voltage[0]=12.45;
        ds.tick(System.nanoTime());
        assertEquals(10.70,ds.minimum,0);
        render(v,"ready",1280,720);
        ds.toast("Stop the OpMode before selecting another.");
        render(v,"notice",800,480);
    }

    private static void render(StationView view,String name,int w,int h) throws Exception {
        BufferedImage img=new BufferedImage(w,h,BufferedImage.TYPE_INT_RGB);
        Graphics2D g=img.createGraphics();
        view.setSize(w,h);
        view.paint(g);
        g.dispose();
        assertNotEquals(Color.BLACK.getRGB(),img.getRGB(w-20,h-20));
        if(Boolean.getBoolean("biobuzz.previews")) ImageIO.write(img,"png",new File("build/"+name+".png"));
    }
}
