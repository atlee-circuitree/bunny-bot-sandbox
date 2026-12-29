package frc.robot.constants;

import com.ctre.phoenix6.CANBus;
import frc.robot.generated.TunerConstants;

public final class ExampleEncoderConstants {
    public static final int 
    CAN_ID = 0;

    public static final CANBus
    CAN_BUS = TunerConstants.kCANBus;
    
    public static final double 
    ZERO_ROTATIONS = 0.0;

    //Set to true if the angle goes down when you want it to go up
    public static final boolean
    INVERTED = false;

    public static final double
    MIN_ANGLE_DEG = -90.0;

    public static final double
    MAX_ANGLE_DEG = 270.0;


    private
    ExampleEncoderConstants() {}

}
