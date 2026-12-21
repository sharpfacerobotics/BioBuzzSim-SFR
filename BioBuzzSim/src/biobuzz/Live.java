package biobuzz;

import org.codeblooded.ftcodesim.simulator.FTCodeSim;
import org.codeblooded.ftcodesim.simulator.SimSession;
import org.firstinspires.ftc.teamcode.robot.RobotConfig;
import org.junit.Test;

import java.io.File;

public class Live {
    static void enableDiscovery() throws Exception {
        // Gradle test workers may expose only gradle-worker.jar on java.class.path.
        // FTCodeSim scans this property for the compiled annotated competition classes.
        String location = new File(RobotConfig.class.getProtectionDomain()
                .getCodeSource().getLocation().toURI()).getAbsolutePath();
        String cp = System.getProperty("java.class.path");
        if (!cp.contains(location)) System.setProperty("java.class.path", cp + File.pathSeparator + location);
    }

    @Test public void driverStation() throws Exception {
        enableDiscovery();
        Rig rig = new Rig(Scenario.load());
        Session session = new Session(rig);
        FTCodeSim sim = new FTCodeSim(rig.liveConfig());
        rig.beforeStep = () -> session.attach(SimSession.current(sim), () -> SimSession.stop(sim));
        sim.run();
    }
}
