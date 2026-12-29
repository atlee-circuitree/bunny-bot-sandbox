package frc.robot.constants;

import com.ctre.phoenix6.CANBus;

import frc.robot.generated.TunerConstants;

/** Every number for the Example encoder goes in this file. No numbers in the subsystem file. */
public final class FeedEncoderConstants {

    /** CHANGE THIS to the encoder's CAN ID from Phoenix Tuner X. 0 is only a placeholder. */
    public static final int CAN_ID = 26;

    /** The same CAN bus the drivetrain uses. */
    public static final CANBus CAN_BUS = TunerConstants.kCANBus;

    /** The raw reading (in rotations) when the mechanism is where you want 0 degrees to be. */
    public static final double ZERO_ROTATIONS = 0.0;

    /** Set to true if the angle goes down when you want it to go up. */
    public static final boolean INVERTED = false;

    /** The angle always stays between these two numbers. They must be exactly 360 apart. */
    public static final double MIN_ANGLE_DEG = -90.0;
    public static final double MAX_ANGLE_DEG = 270.0;

<<<<<<< Updated upstream
    private
    FeedEncoderConstants() {}

}
=======
    /** Private so nobody can make a "new" one. This class only holds numbers. */
    private FeedEncoderConstants() {}
}
>>>>>>> Stashed changes
