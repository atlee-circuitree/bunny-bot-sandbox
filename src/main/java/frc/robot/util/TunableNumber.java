package frc.robot.util;

import edu.wpi.first.networktables.DoubleEntry;
import edu.wpi.first.networktables.NetworkTableInstance;

/**
 * A number you can change live from Elastic, without redeploying.
 *
 * <p>It shows up in Elastic under "Tuning". Type a new value there and the robot
 * uses it on the next loop (every 20 ms).
 *
 * <p>IMPORTANT: when the robot code restarts, every tunable goes back to the number
 * in the constants file. When you find good values, copy them into the constants file.
 */
public class TunableNumber {

    private final DoubleEntry entry;
    private final double defaultValue;

    /**
     * @param key          the name in Elastic, like "Score Motor/kP"
     * @param defaultValue the starting value, from the constants file
     */
    public TunableNumber(String key, double defaultValue) {
        this.defaultValue = defaultValue;
        entry = NetworkTableInstance.getDefault()
            .getDoubleTopic("/Tuning/" + key)
            .getEntry(defaultValue);
        // Publish the starting value so it shows up in Elastic right away.
        entry.set(defaultValue);
    }

    /** The current value: whatever was last typed in Elastic, or the starting value. */
    public double get() {
        return entry.get(defaultValue);
    }
}