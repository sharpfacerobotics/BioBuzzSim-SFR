package biobuzz.station;

import org.codeblooded.ftcodesim.hardware.devices.SimTelemetry;
import org.firstinspires.ftc.robotcore.external.Func;
import java.util.Locale;
import java.util.function.Consumer;

/** FTCodeSim's stock telemetry drops addData. Publish one complete frame per update. */
final class StationTelemetry extends SimTelemetry {
    private final StringBuilder lines = new StringBuilder();
    private final Consumer<String> send;

    StationTelemetry(Consumer<String> send) { this.send = send; }
    @Override public Item addData(String caption, Object value) {
        lines.append(caption).append(" : ").append(value).append('\n');
        return null;
    }
    @Override public Item addData(String caption, String format, Object... args) {
        return addData(caption, String.format(Locale.US, format, args));
    }
    @Override public <T> Item addData(String caption, Func<T> value) {
        return addData(caption, value.value());
    }
    @Override public <T> Item addData(String caption, String format, Func<T> value) {
        return addData(caption, format, value.value());
    }
    @Override public Line addLine() { return addLine(""); }
    @Override public Line addLine(String text) { lines.append(text).append('\n'); return null; }
    @Override public void clear() { lines.setLength(0); }
    @Override public void clearAll() { clear(); }
    @Override public boolean update() {
        if (lines.length() == 0) return false;
        send.accept(lines.toString());
        clear();
        return true;
    }
}
