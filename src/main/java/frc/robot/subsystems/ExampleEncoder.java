package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.CANcoder;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.constants.ExampleEncoderConstants;

/**
 * Reads the Example encoder. It only reads. It never moves anything.
 *
 * <p>RULES:
 * <p>1. Make this ONE time, in RobotContainer. Pass it to anything else that needs the angle.
 * <p>2. Never put an encoder in addRequirements(). Many commands can read it at the same time.
 */
public class ExampleEncoder extends SubsystemBase {

    // STEP 1: Make the encoder. The ID and the CAN bus come from the constants file.
    private final CANcoder encoder =
        new CANcoder(ExampleEncoderConstants.CAN_ID, ExampleEncoderConstants.CAN_BUS);

    // STEP 2: Get the raw value, in rotations. A quarter turn is 0.25.
    public double getRawRotations() {
        return encoder.getAbsolutePosition().getValueAsDouble();
    }

    // STEP 3: Do the math to turn rotations into degrees.
    public double getAngleDegrees() {
        // How far are we from the zero spot? One full rotation is 360 degrees.
        double degrees = (getRawRotations() - ExampleEncoderConstants.ZERO_ROTATIONS) * 360.0;

        // Flip the direction if we need to.
        if (ExampleEncoderConstants.INVERTED) {
            degrees = -degrees;
        }

        // Keep the angle between MIN and MAX, so 370 degrees reads as 10 degrees.
        return MathUtil.inputModulus(
            degrees, ExampleEncoderConstants.MIN_ANGLE_DEG, ExampleEncoderConstants.MAX_ANGLE_DEG);
    }

    // STEP 4: Can the robot see the encoder? False means wrong ID, wrong bus or bad wiring.
    public boolean isConnected() {
        return encoder.isConnected();
    }

    // STEP 5: Send the values to the dashboard. This runs every 20 ms, even when disabled.
    @Override
    public void periodic() {
        SmartDashboard.putNumber("Example Encoder/Raw Rotations", getRawRotations());
        SmartDashboard.putNumber("Example Encoder/Angle Degrees", getAngleDegrees());
        SmartDashboard.putBoolean("Example Encoder/Connected", isConnected());
    }
}