package biobuzz;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

import static org.mockito.Mockito.*;

/**
 * SCRIPTED: synthetic tag observations exercise HiveVision's two alliance branches and no-frame fallback.
 * BRIDGE: results from a VisionSource, either geometry (TagCamera) or tags decoded from drawn pictures
 * (CameraTags). MISSING keeps the no-frame fallback in every mode.
 */
final class SimVision {
    final Limelight3A camera = mock(Limelight3A.class, withSettings().stubOnly());
    private boolean running;
    // Geometry mode. One mock per tag id, created once; its answers read the latest sighting.
    private final Map<Integer, VisionSource.Sighting> sightings = new HashMap<>();
    private final Map<Integer, FiducialResult> results = new HashMap<>();
    private List<FiducialResult> visible = new ArrayList<>();
    private Pose3D botpose;
    private VisionSource.View view = VisionSource.View.NONE;
    private final VisionSource source;

    SimVision(Scenario.Vision mode) { this(mode, null); }

    /** source null: the scripted PARK/GARDEN observations. */
    SimVision(Scenario.Vision mode, VisionSource source) {
        this.source = source;
        doAnswer(a -> { running = true; return null; }).when(camera).start();
        doAnswer(a -> { running = false; return null; }).when(camera).stop();
        if (mode == Scenario.Vision.MISSING) return;
        LLResult frame = mock(LLResult.class, withSettings().stubOnly());
        if (source != null) {
            // Mock creation takes milliseconds. Make the season's tags now, not mid-match on first sight.
            for (int id = 30; id <= 45; id++) results.put(id, geometric(id));
            // No picture yet, or a dead camera: no result at all. A picture without targets is invalid (tv = 0).
            when(camera.getLatestResult()).thenAnswer(a -> running && view.hasFrame ? frame : null);
            when(frame.isValid()).thenAnswer(a -> !visible.isEmpty());
            when(frame.getFiducialResults()).thenAnswer(a -> new ArrayList<>(visible));
            when(frame.getBotpose()).thenAnswer(a -> visible.isEmpty() ? null : botpose);
            when(frame.getCaptureLatency()).thenAnswer(a -> view.latencyMs);
            when(frame.getStaleness()).thenAnswer(a -> (long) view.latencyMs);
            return;
        }
        when(camera.getLatestResult()).thenAnswer(a -> running ? frame : null);
        int base = mode == Scenario.Vision.PARK ? 30 : 34;
        FiducialResult red = tag(base), blue = tag(base + 8);
        when(frame.isValid()).thenReturn(true);
        when(frame.getFiducialResults()).thenReturn(Arrays.asList(red, blue));
    }

    private FiducialResult tag(int id) {
        FiducialResult tag = mock(FiducialResult.class, withSettings().stubOnly());
        when(tag.getFiducialId()).thenReturn(id);
        when(tag.getTargetArea()).thenReturn(1.0);
        Pose3D targetSpace = mock(Pose3D.class, withSettings().stubOnly());
        when(targetSpace.getPosition()).thenReturn(new Position());
        when(tag.getRobotPoseTargetSpace()).thenReturn(targetSpace);
        return tag;
    }

    private FiducialResult geometric(int id) {
        FiducialResult tag = mock(FiducialResult.class, withSettings().stubOnly());
        when(tag.getFiducialId()).thenReturn(id);
        when(tag.getTargetXDegrees()).thenAnswer(a -> sightings.get(id).tx);
        when(tag.getTargetYDegrees()).thenAnswer(a -> sightings.get(id).ty);
        when(tag.getTargetArea()).thenAnswer(a -> sightings.get(id).area);
        when(tag.getRobotPoseTargetSpace()).thenAnswer(a -> {
            double[] p = sightings.get(id).robotInTag;
            return new Pose3D(new Position(DistanceUnit.METER, p[0], p[1], p[2], 0),
                    new YawPitchRollAngles(AngleUnit.RADIANS, 0, 0, 0, 0));
        });
        return tag;
    }

    /** Refresh what the camera sees. Robot pose in the FTC field frame (metres, radians). */
    void see(double x, double y, double heading, double turretYaw, PhysicsWorld world) {
        show(source.sight(x, y, heading, turretYaw, world));
    }

    /** botpose is the pose the picture was taken from, so it carries the picture's latency. */
    void show(VisionSource.View v) {
        view = v;
        List<FiducialResult> now = new ArrayList<>();
        sightings.clear();
        for (VisionSource.Sighting s : v.tags) {
            sightings.put(s.id, s);
            FiducialResult r = results.get(s.id);
            if (r == null) results.put(s.id, r = geometric(s.id));
            now.add(r);
        }
        visible = now;
        // Limelight botpose is field space with the origin at the field centre, like the FTC frame.
        botpose = new Pose3D(new Position(DistanceUnit.METER, v.x, v.y, 0, 0),
                new YawPitchRollAngles(AngleUnit.RADIANS, v.heading, 0, 0, 0));
    }

    List<Integer> visibleIds() {
        List<Integer> ids = new ArrayList<>();
        for (FiducialResult r : visible) ids.add(r.getFiducialId());
        return ids;
    }
}
