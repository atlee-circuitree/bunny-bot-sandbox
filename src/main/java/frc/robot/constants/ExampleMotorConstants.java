package frc.robot.constants;

import com.ctre.phoenix6.CANBus;

import frc.robot.generated.TunerConstants;

/** Every number for the Example motor goes in this file. No numbers in the subsystem file. */
public final class ExampleMotorConstants {

    /** CHANGE THIS to the motor's CAN ID from Phoenix Tuner X. 0 is only a placeholder. */
    public static final int CAN_ID = 24;

    /** The same CAN bus the drivetrain uses. */
    public static final CANBus CAN_BUS = TunerConstants.kCANBus;

    /** Positive power must make the encoder angle go UP. Set to true if it goes down. */
    public static final boolean INVERTED = false;

    /** The angle the motor goes to when the button is pushed. Must be between MIN and MAX. */
    public static final double TARGET_ANGLE_DEG = 45.0;

    /** The motor turns off outside of these. Set them a few degrees past where the arm can really go. */
    public static final double MIN_ANGLE_DEG = 3.0;
    public static final double MAX_ANGLE_DEG = 86.0;

    /** P: volts for each degree we are away from the target. This does most of the work. */
    public static final double KP = 0.1;

    /** I: slowly adds power if we get stuck close to the target. Leave at 0 until P is tuned. */
    public static final double KI = 0.0;

    /** D: slows us down so we do not shoot past the target. Leave at 0 until P is tuned. */
    public static final double KD = 0.0;

    /** Gravity: the volts it takes to hold the arm still when it is level with the floor. */
    public static final double KG = 0.0;

    /** What the encoder angle reads when the arm is level with the floor. */
    public static final double LEVEL_ANGLE_DEG = 0.0;

    /** The most volts the motor can ever get. Start low. The battery is 12. */
    public static final double MAX_VOLTS = 2.0;

    /** How close counts as being at the target. */
    public static final double TOLERANCE_DEG = 2.0;

    /** Current limits. These protect the motor and the arm. */
    public static final double STATOR_LIMIT_AMPS = 40.0;
    public static final double SUPPLY_LIMIT_AMPS = 30.0;

    /** Private so nobody can make a "new" one. This class only holds numbers. */
    private ExampleMotorConstants() {}
}