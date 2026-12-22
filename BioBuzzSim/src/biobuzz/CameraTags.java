package biobuzz;

/** Limelight results only from tags decoded in the camera helper's latest finished picture. */
final class CameraTags implements VisionSource {
    private final CameraFeed feed;

    CameraTags(CameraFeed feed) { this.feed = feed; }

    // The current pose is ignored on purpose: a picture shows the world when it was taken.
    @Override public View sight(double x, double y, double heading, double turretYaw, PhysicsWorld world) {
        CameraFeed.Frame f = feed.limelight();
        if (f == null) return View.NONE;
        return new View(f.tags, f.from.x, f.from.y, f.from.heading, f.latencyMs, true);
    }
}
