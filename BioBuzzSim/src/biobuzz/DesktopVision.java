package biobuzz;

import java.util.Collections;
import java.util.List;
import java.util.Map;

/**
 * The bridge between the desktop VisionPortal and ColorBlobLocatorProcessor stand-ins (test source
 * set only, see BioBuzzSim/src/org/firstinspires/ftc/vision) and the camera helper's webcam blobs.
 * Public because those stand-ins live in the SDK's packages.
 */
public final class DesktopVision {
    private static volatile CameraFeed feed;

    private DesktopVision() {}

    static void use(CameraFeed source) { feed = source; }

    /** Blobs of one colour ("red", "blue", "yellow") in the latest webcam picture, largest first. */
    public static List<double[]> blobs(String color) {
        CameraFeed f = feed;
        CameraFeed.Frame frame = f == null ? null : f.webcam();
        if (frame == null) return Collections.emptyList();
        Map<String, List<double[]>> all = frame.blobs;
        List<double[]> list = all.get(color);
        return list == null ? Collections.<double[]>emptyList() : list;
    }
}
