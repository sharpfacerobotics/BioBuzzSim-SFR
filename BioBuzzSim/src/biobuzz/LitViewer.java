package biobuzz;

import java.io.File;
import java.io.IOException;

/** Start the private viewer only for live desktop runs. Never block the robot loop on the UI. */
final class LitViewer {
    static void launch() {
        if (!System.getProperty("os.name", "").startsWith("Mac")) return;
        File log = new File("build/floodlights.log");
        try {
            new ProcessBuilder("/bin/sh", "Floodlights.command", "--biobuzz-live")
                    .redirectErrorStream(true).redirectOutput(ProcessBuilder.Redirect.appendTo(log)).start();
            System.out.println("Opening BioBuzz Floodlights on RLOG 5800. Viewer log " + log.getAbsolutePath());
        } catch (IOException e) {
            System.err.println("Could not start the floodlight viewer. " + e.getMessage());
        }
    }
}
