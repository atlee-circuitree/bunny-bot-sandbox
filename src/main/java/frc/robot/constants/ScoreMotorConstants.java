package frc.robot.constants;

import com.ctre.phoenix6.CANBus;

import frc.robot.generated.TunerConstants;

/**
 * Every number for the Score pivot goes in this file. No numbers in the subsystem file.
 *
 * <p>The gains and limits marked (LIVE) are only STARTING values. You can change them
 * live in Elastic under "Tuning/Score Motor". When you find good values, copy them here.
 */
public final class ScoreMotorConstants {

    /** The motor's CAN ID from Phoenix Tuner X. */
    public static final int CAN_ID = 24;

    /** The same CAN bus the drivetrain uses. */
    public static final CANBus CAN_BUS = TunerConstants.kCANBus;

    /** Positive volts must make the encoder angle go UP. Set to true if it goes down. */
    public static final boolean INVERTED = true;

    /** (LIVE) The angle the pivot goes to. 0 = fully extended (down), about 80 = all the way up. */
    public static final double TARGET_ANGLE_DEG = 45.0;

    /**
     * Software limits. Past one of these, the motor may only push BACK toward the safe range,
     * so the arm never gets "stuck" past a limit. Set them a few degrees inside the hard stops.
     */
    public static final double MIN_ANGLE_DEG = 3.0;
    public static final double MAX_ANGLE_DEG = 80.0;

    /** (LIVE) P: volts for each degree we are away from the target. Start small. */
    public static final double KP = 0.2;

    /** (LIVE) I: slowly adds power if we stop a little short. Leave at 0 until P is tuned. */
    public static final double KI = 0.0;

    /** (LIVE) D: slows us down so we do not shoot past the target. Leave at 0 until P is tuned. */
    public static final double KD = 0.025;

    /** (LIVE) Gravity: the volts it takes to hold the arm still when it is level. Tune this FIRST. */
    public static final double KG = 0.2;

    /** What the encoder angle reads when the arm is level with the floor. */
    public static final double LEVEL_ANGLE_DEG = 53.0;

    /**
     * (LIVE) Spring: extra volts DOWN for each degree below SPRING_START_DEG.
     * The coil spring pulls the arm up harder the closer it gets to 0. Leave at 0 if no spring.
     */
    public static final double KSPRING = 0.1;

    /** The angle where the spring starts pulling. MEASURE: move the arm by hand, watch the coil. */
    public static final double SPRING_START_DEG = 70.0;

    /** I only builds up when we are this close to the target. Stops big overshoots. */
    public static final double I_ZONE_DEG = 10.0;

    /** (LIVE) The most volts allowed UP and DOWN. Start low. The battery is 12. */
    public static final double MAX_VOLTS_UP = 3.0;
    public static final double MAX_VOLTS_DOWN = 6.0;

    /** How close counts as being at the target. */
    public static final double TOLERANCE_DEG = 1.0;

    /** Current limits. These protect the motor and the gearbox. */
    public static final double STATOR_LIMIT_AMPS = 40.0;
    public static final double SUPPLY_LIMIT_AMPS = 30.0;

    /** Private so nobody can make a "new" one. This class only holds numbers. */
    private ScoreMotorConstants() {}
}