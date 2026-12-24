package biobuzz.station;

import com.studiohartman.jamepad.Configuration;
import com.studiohartman.jamepad.ControllerManager;
import com.studiohartman.jamepad.ControllerState;
import org.codeblooded.ftcodesim.driverstation.packets.ControllerPacket;
import org.codeblooded.ftcodesim.input.Keybinds;
import org.codeblooded.ftcodesim.simulator.OpModeLifecycle;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.HashSet;
import java.util.Set;

/** Poll the same SDL controllers and use the same key mapping as Jacob's station. */
final class StationInputs implements Runnable {
    private final byte[] neutral = new Gamepad().toByteArray();
    private final Set<Integer> keys = new HashSet<>();
    final Keybinds keybinds;
    volatile boolean closed, pad1, pad2;
    volatile String warning;
    private volatile byte[] keyboard = neutral;
    private volatile byte[] first, second;

    StationInputs(Keybinds keybinds) { this.keybinds = keybinds; }

    void key(int key, boolean down) {
        if (down ? keys.add(key) : keys.remove(key)) keyboard = keybinds.getByteArray(keys);
    }

    void release() { keys.clear(); keyboard = neutral; }

    void apply(OpModeLifecycle cycle) {
        byte[] one = first, two = second;
        cycle.latestGamepad1Data = one == null ? keyboard : one;
        cycle.latestGamepad2Data = two == null ? neutral : two;
    }

    private byte[] read(ControllerManager manager, int i) {
        ControllerState pad = manager.getState(i);
        return pad.isConnected ? new ControllerPacket((byte)i, pad).state : null;
    }

    @Override public void run() {
        try {
            ControllerManager manager = new ControllerManager(new Configuration(), "gamecontrollerdb.txt");
            manager.initSDLGamepad();
            try {
                while (!closed) {
                    manager.update();
                    first = read(manager, 0);
                    second = read(manager, 1);
                    pad1 = first != null;
                    pad2 = second != null;
                    Thread.sleep(20);
                }
            } finally {
                manager.quitSDLGamepad();
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
        } catch (RuntimeException | LinkageError e) {
            System.err.println("Controller input unavailable: " + e);
            warning = "Gamepad unavailable. Keyboard control is active.";
        } finally {
            first = second = null;
            pad1 = pad2 = false;
        }
    }
}
