package biobuzz;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.Arrays;

import static org.mockito.Mockito.*;

/** Synthetic tag observations exercise HiveVision's two alliance branches and no-frame fallback. */
final class SimVision {
    final Limelight3A camera = mock(Limelight3A.class, withSettings().stubOnly());
    private boolean running;

    SimVision(Scenario.Vision mode) {
        doAnswer(a -> { running = true; return null; }).when(camera).start();
        doAnswer(a -> { running = false; return null; }).when(camera).stop();
        if (mode == Scenario.Vision.MISSING) return;
        LLResult frame = mock(LLResult.class, withSettings().stubOnly());
        int base = mode == Scenario.Vision.PARK ? 30 : 34;
        FiducialResult red = tag(base), blue = tag(base + 8);
        when(frame.isValid()).thenReturn(true);
        when(frame.getFiducialResults()).thenReturn(Arrays.asList(red, blue));
        when(camera.getLatestResult()).thenAnswer(a -> running ? frame : null);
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
}
