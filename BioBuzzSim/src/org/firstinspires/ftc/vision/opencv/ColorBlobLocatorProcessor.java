package org.firstinspires.ftc.vision.opencv;

import android.graphics.Canvas;
import biobuzz.DesktopVision;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.Point;
import org.opencv.core.RotatedRect;
import org.opencv.core.Size;

import java.util.ArrayList;
import java.util.List;

/**
 * DESKTOP SIMULATOR STAND-IN, test source set only (see VisionPortal here). The SDK version thresholds
 * camera frames with OpenCV's Android native library, which a desktop JVM cannot load. This one returns
 * the blobs the camera helper found by colour-thresholding its own drawn webcam picture. Only the API
 * the team's code uses is provided; filters, sorting options and drawing are accepted and ignored,
 * and blobs always come largest first.
 */
public abstract class ColorBlobLocatorProcessor implements VisionProcessor {
    public enum ContourMode { EXTERNAL_ONLY, ALL_FLATTENED_HIERARCHY }

    public enum MorphOperationType { OPENING, CLOSING }

    public static class Builder {
        private ColorRange range;

        public Builder setTargetColorRange(ColorRange colorRange) {
            range = colorRange;
            return this;
        }

        public Builder setContourMode(ContourMode contourMode) { return this; }
        public Builder setDrawContours(boolean drawContours) { return this; }
        public Builder setBoxFitColor(int color) { return this; }
        public Builder setCircleFitColor(int color) { return this; }
        public Builder setRoiColor(int color) { return this; }
        public Builder setContourColor(int color) { return this; }
        public Builder setBlurSize(int blurSize) { return this; }
        public Builder setMorphOperationType(MorphOperationType type) { return this; }
        public Builder setErodeSize(int erodeSize) { return this; }
        public Builder setDilateSize(int dilateSize) { return this; }

        public ColorBlobLocatorProcessor build() {
            if (range == null) throw new IllegalArgumentException("You must set a target color range!");
            return new Desktop(range == ColorRange.RED ? "red" : range == ColorRange.BLUE ? "blue"
                    : range == ColorRange.YELLOW ? "yellow" : null);
        }
    }

    public static abstract class Blob {
        public abstract int getContourArea();
        public abstract double getDensity();
        public abstract double getAspectRatio();
        public abstract RotatedRect getBoxFit();
    }

    public abstract List<Blob> getBlobs();

    @Override public void init(int width, int height, CameraCalibration calibration) {}
    @Override public Object processFrame(Mat frame, long captureTimeNanos) { return null; }
    @Override public void onDrawFrame(Canvas canvas, int w, int h, float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object ctx) {}

    private static final class Desktop extends ColorBlobLocatorProcessor {
        private final String color; // null: a custom range the camera helper does not report

        Desktop(String color) { this.color = color; }

        @Override public List<Blob> getBlobs() {
            List<Blob> out = new ArrayList<>();
            if (color == null) return out;
            for (double[] b : DesktopVision.blobs(color)) out.add(new Found(b));
            return out;
        }
    }

    // {cx, cy, w, h, angleDeg, area} as the camera helper reports them, in OpenCV pixel numbering.
    private static final class Found extends Blob {
        private final double[] b;

        Found(double[] b) { this.b = b; }

        @Override public int getContourArea() { return Math.max(1, (int) b[5]); }
        @Override public double getDensity() { return b[2] * b[3] > 0 ? Math.min(1, b[5] / (b[2] * b[3])) : 0; }
        @Override public double getAspectRatio() { return Math.max(b[2], b[3]) / Math.max(1e-9, Math.min(b[2], b[3])); }
        @Override public RotatedRect getBoxFit() { return new RotatedRect(new Point(b[0], b[1]), new Size(b[2], b[3]), b[4]); }
    }
}
