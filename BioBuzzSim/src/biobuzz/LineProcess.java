package biobuzz;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Map;
import java.util.concurrent.BlockingQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * A Node helper as a child process speaking JSON lines: one request line on stdin, exactly one reply
 * line on stdout, stderr for logs. Shared by the physics and camera helpers. A missing or failing
 * helper is a clear error, never a silent fall back.
 */
final class LineProcess implements AutoCloseable {
    private static final String EOF = "\u0000eof";
    private static final String[] NODE_DIRS = {"/opt/homebrew/bin", "/usr/local/bin", "/usr/bin"};
    private static final String NODE = System.getProperty("os.name", "").startsWith("Windows") ? "node.exe" : "node";
    private final String label;
    private final Process process;
    private final BufferedWriter requests;
    private final BlockingQueue<String> replies = new LinkedBlockingQueue<>();
    private final Deque<String> log = new ArrayDeque<>();
    private final Thread hook;
    private final AtomicBoolean closed = new AtomicBoolean();

    /** A request after close(), for example from a worker thread during JVM shutdown. */
    static final class Closed extends IllegalStateException {
        Closed(String message) { super(message); }
    }

    private LineProcess(String label, Process process) {
        this.label = label;
        this.process = process;
        requests = new BufferedWriter(new OutputStreamWriter(process.getOutputStream(), StandardCharsets.UTF_8));
        pump(new BufferedReader(new InputStreamReader(process.getInputStream(), StandardCharsets.UTF_8)), true);
        pump(new BufferedReader(new InputStreamReader(process.getErrorStream(), StandardCharsets.UTF_8)), false);
        // Live and Replay end by JVM exit, not by a close() call. Never leave an orphaned node process.
        hook = new Thread(this::close, label + "-shutdown");
        Runtime.getRuntime().addShutdownHook(hook);
    }

    /** @param fix what the team can do instead, appended to any start-up error */
    static LineProcess start(String label, Path script, String fix) {
        Path absolute = script.toAbsolutePath().normalize();
        if (!Files.isRegularFile(absolute)) {
            throw new IllegalStateException("The Node " + label + " helper was not found at " + absolute
                    + ". Run from the repository root with ./BioBuzzSim/run, check out that folder, or " + fix + ".");
        }
        String node = findNode(fix);
        if (!installed(absolute)) {
            throw new IllegalStateException("The Node " + label + " helper's packages are not installed. Run"
                    + " ./BioBuzzSim/run setup once from the repository root, or " + fix + ".");
        }
        try {
            ProcessBuilder pb = new ProcessBuilder(node, absolute.getFileName().toString());
            pb.directory(absolute.getParent().toFile());
            return new LineProcess(label, pb.start());
        } catch (IOException e) {
            throw new IllegalStateException("Could not start " + node + " " + absolute + ": " + e.getMessage(), e);
        }
    }

    /** -Dbiobuzz.node wins, then PATH, then Homebrew and system folders (IDE launches get a short PATH). */
    static String findNode(String fix) {
        String chosen = System.getProperty("biobuzz.node");
        if (chosen != null && !chosen.trim().isEmpty()) {
            if (new File(chosen.trim()).canExecute()) return chosen.trim();
            throw new IllegalStateException("-Dbiobuzz.node=" + chosen + " is not an executable file");
        }
        List<String> dirs = new ArrayList<>();
        String path = System.getenv("PATH");
        if (path != null) for (String d : path.split(File.pathSeparator)) if (!d.isEmpty()) dirs.add(d);
        for (String d : NODE_DIRS) dirs.add(d);
        String home = System.getProperty("user.home");
        if (home != null) {
            dirs.add(home + "/.local/bin");
            dirs.add(home + "/.volta/bin");
        }
        for (String d : dirs) {
            File f = new File(d, NODE);
            if (f.canExecute()) return f.getAbsolutePath();
        }
        throw new IllegalStateException("The simulator's Node helpers need Node.js 18 or newer, but no 'node' was"
                + " found on PATH or in " + String.join(", ", NODE_DIRS) + ". Install it from https://nodejs.org, pass"
                + " -Dbiobuzz.node=/full/path/to/node, or " + fix + ".");
    }

    /** False on a fresh clone: the helper has a package.json but its packages were never installed. */
    static boolean installed(Path script) {
        Path folder = script.toAbsolutePath().normalize().getParent();
        return !Files.isRegularFile(folder.resolve("package.json")) || Files.isDirectory(folder.resolve("node_modules"));
    }

    static boolean nodeAvailable() {
        try {
            findNode("");
            return true;
        } catch (IllegalStateException e) {
            return false;
        }
    }

    private void pump(BufferedReader reader, boolean stdout) {
        Thread t = new Thread(() -> {
            try {
                for (String line; (line = reader.readLine()) != null; ) {
                    if (stdout) {
                        replies.add(line);
                        continue;
                    }
                    synchronized (log) {
                        log.addLast(line);
                        if (log.size() > 20) log.removeFirst();
                    }
                    System.err.println("[" + label + "] " + line);
                }
            } catch (IOException ignored) {
                // The process ended. The EOF marker below reports it to a waiting request.
            }
            if (stdout) replies.add(EOF);
        }, label + (stdout ? "-out" : "-err"));
        t.setDaemon(true);
        t.start();
    }

    private String recentLog() {
        synchronized (log) {
            return log.isEmpty() ? "" : "\nHelper stderr:\n  " + String.join("\n  ", log);
        }
    }

    /** Send one request line and return its reply. A reply with ok:false becomes an exception. */
    synchronized Map<String, Object> request(String line, long timeoutMillis) {
        if (closed.get()) throw new Closed("The " + label + " helper was already shut down");
        String reply;
        try {
            requests.write(line);
            requests.write('\n');
            requests.flush();
            reply = replies.poll(timeoutMillis, TimeUnit.MILLISECONDS);
        } catch (IOException e) {
            throw new IllegalStateException("The " + label + " helper stopped accepting requests" + recentLog(), e);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            throw new IllegalStateException("Interrupted waiting for the " + label + " helper", e);
        }
        if (reply == null) {
            // A late reply would pair with the next request. Nothing after a timeout can be trusted.
            close();
            throw new IllegalStateException("No reply from the " + label + " helper in " + timeoutMillis
                    + " ms to " + abbreviate(line) + recentLog());
        }
        if (reply.equals(EOF)) throw new IllegalStateException("The " + label + " helper exited" + exitCode()
                + " while handling " + abbreviate(line) + recentLog());
        Map<String, Object> m = Json.object(Json.parse(reply));
        if (!Boolean.TRUE.equals(m.get("ok"))) {
            throw new IllegalStateException("The " + label + " helper reported: " + m.get("error")
                    + " (request " + abbreviate(line) + ")");
        }
        return m;
    }

    private String exitCode() {
        try {
            return process.waitFor(1, TimeUnit.SECONDS) ? " with code " + process.exitValue() : "";
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return "";
        }
    }

    private static String abbreviate(String line) {
        return line.length() > 160 ? line.substring(0, 160) + "..." : line;
    }

    boolean alive() { return !closed.get() && process.isAlive(); }

    // Not synchronized with request(): close() must be able to break a helper that hangs mid-request.
    @Override public void close() {
        if (!closed.compareAndSet(false, true)) return;
        try {
            requests.write("{\"op\":\"quit\"}\n");
            requests.flush();
            if (!process.waitFor(2, TimeUnit.SECONDS)) process.destroy();
            if (!process.waitFor(1, TimeUnit.SECONDS)) process.destroyForcibly();
        } catch (IOException e) {
            process.destroyForcibly();
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            process.destroyForcibly();
        }
        try {
            Runtime.getRuntime().removeShutdownHook(hook);
        } catch (IllegalStateException alreadyShuttingDown) {
            // Called from the hook itself.
        }
    }
}
