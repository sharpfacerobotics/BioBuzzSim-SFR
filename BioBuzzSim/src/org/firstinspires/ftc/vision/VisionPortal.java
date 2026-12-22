package org.firstinspires.ftc.vision;

import android.util.Size;
import org.firstinspires.ftc.robotcore.external.hardware.camera.CameraName;

import java.util.ArrayList;
import java.util.List;

/**
 * DESKTOP SIMULATOR STAND-IN, test source set only. It shadows the FTC SDK's VisionPortal on the
 * simulator's unit-test classpath and is never compiled into the robot app (sim.init.gradle adds
 * BioBuzzSim/src to TeamCode's test sources only). The SDK class needs Android's camera stack and
 * app context, which do not exist on a desktop JVM. Processors get their results from the camera
 * helper instead (see ColorBlobLocatorProcessor here), so no frames pass through this portal.
 * Only the API the team's code uses is provided.
 */
public abstract class VisionPortal {
    public static class Builder {
        private final List<VisionProcessor> processors = new ArrayList<>();

        public Builder setCamera(CameraName camera) { return this; }
        public Builder enableLiveView(boolean enableLiveView) { return this; }
        public Builder setAutoStopLiveView(boolean autoPause) { return this; }
        public Builder setLiveViewContainerId(int liveViewContainerId) { return this; }
        public Builder setCameraResolution(Size cameraResolution) { return this; }
        public Builder setAutoStartStreamOnBuild(boolean autoStartStreamOnBuild) { return this; }
        public Builder setShowStatsOverlay(boolean showStatsOverlay) { return this; }

        public Builder addProcessor(VisionProcessor processor) {
            processors.add(processor);
            return this;
        }

        public Builder addProcessors(VisionProcessor... list) {
            for (VisionProcessor p : list) addProcessor(p);
            return this;
        }

        public VisionPortal build() { return new Desktop(); }
    }

    public abstract void setProcessorEnabled(VisionProcessor processor, boolean enabled);
    public abstract boolean getProcessorEnabled(VisionProcessor processor);
    public abstract void stopStreaming();
    public abstract void resumeStreaming();
    public abstract void stopLiveView();
    public abstract void resumeLiveView();
    public abstract float getFps();
    public abstract void close();

    private static final class Desktop extends VisionPortal {
        private final List<VisionProcessor> disabled = new ArrayList<>();

        @Override public void setProcessorEnabled(VisionProcessor p, boolean enabled) {
            if (enabled) disabled.remove(p);
            else if (!disabled.contains(p)) disabled.add(p);
        }

        @Override public boolean getProcessorEnabled(VisionProcessor p) { return !disabled.contains(p); }
        @Override public void stopStreaming() {}
        @Override public void resumeStreaming() {}
        @Override public void stopLiveView() {}
        @Override public void resumeLiveView() {}
        @Override public float getFps() { return 0; }
        @Override public void close() {}
    }
}
