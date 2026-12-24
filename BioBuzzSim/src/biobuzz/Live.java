package biobuzz;

import biobuzz.station.DriverStation;
import org.codeblooded.ftcodesim.simulator.SimSession;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

import java.io.File;

public class Live {
    public static void enableDiscovery() throws Exception {
        // Gradle test workers may expose only gradle-worker.jar on java.class.path.
        // FTCodeSim scans this property for the compiled annotated competition classes.
        String location = new File(RobotConfig.class.getProtectionDomain()
                .getCodeSource().getLocation().toURI()).getAbsolutePath();
        String cp = System.getProperty("java.class.path");
        if (!cp.contains(location)) System.setProperty("java.class.path", cp + File.pathSeparator + location);
    }

    @Test public void driverStation() throws Exception {
        enableDiscovery();
        Scenario settings = Scenario.load();
        if (settings.viewer) LitViewer.launch();
        Rig rig = new Rig(settings);
        Session session = new Session(rig);
        DriverStation station = new DriverStation(rig.liveConfig(), SimSession.modes(),
                rig.battery::getVoltage, rig.scenario.stationRefreshMs);
        rig.beforeStep = () -> session.attach(station.current(), station::requestStop);
        try { station.showAndWait(); } finally { rig.close(); }
    }
}
