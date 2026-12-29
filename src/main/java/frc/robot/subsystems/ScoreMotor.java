package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.constants.ScoreMotorConstants;

/**
 * Moves the Example motor to an angle and holds it there.
 *
 * <p>RULES:
 * <p>1. Make this ONE time, in RobotContainer.
 * <p>2. Only put ONE motor in here. A second motor gets its own files.
 * <p>3. Every command that moves this motor must put it in addRequirements().
 */
public class ScoreMotor extends SubsystemBase {

    // STEP 1: Make the motor. The ID and the CAN bus come from the constants file.
    private final TalonFX motor =
        new TalonFX(ScoreMotorConstants.CAN_ID, ScoreMotorConstants.CAN_BUS);

    // STEP 2: Make the PID. It does the "how far away are we" math.
    private final PIDController pid = new PIDController(
        ScoreMotorConstants.KP, ScoreMotorConstants.KI, ScoreMotorConstants.KD);

    // The encoder is made in RobotContainer and handed to us. Do not make a new one here.
    private final ScoreEncoder encoder;

    // Saved so we can see them on the dashboard.
    private double targetDegrees = ScoreMotorConstants.TARGET_ANGLE_DEG;
    private double volts = 0.0;

    // STEP 3: Set up the motor. This runs one time, when the robot turns on.
    public ScoreMotor(ScoreEncoder encoder) {
        this.encoder = encoder;

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = ScoreMotorConstants.INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
        config.CurrentLimits.StatorCurrentLimit = ScoreMotorConstants.STATOR_LIMIT_AMPS;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = ScoreMotorConstants.SUPPLY_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        motor.getConfigurator().apply(config);
    }

    // STEP 4: Is it safe to move? No, if the encoder is missing or the arm is out of range.
    public boolean isSafeToMove() {
        double angle = encoder.getAngleDegrees();
        return encoder.isConnected()
            && angle >= ScoreMotorConstants.MIN_ANGLE_DEG
            && angle <= ScoreMotorConstants.MAX_ANGLE_DEG;
    }

    // STEP 5: Go to an angle. A command has to call this over and over, every 20 ms.
    public void goToAngle(double newTargetDegrees) {
        // Never aim for a spot outside of the limits.
        targetDegrees = MathUtil.clamp(newTargetDegrees,
            ScoreMotorConstants.MIN_ANGLE_DEG, ScoreMotorConstants.MAX_ANGLE_DEG);

        if (!isSafeToMove()) {
            stop();
            return;
        }

        double angle = encoder.getAngleDegrees();

        // PID: more power when we are far away, less power when we are close.
        double pidVolts = pid.calculate(angle, targetDegrees);

        // Gravity: the most help when the arm is level, none when it points straight up.
        double gravityVolts = ScoreMotorConstants.KG
            * Math.cos(Math.toRadians(angle - ScoreMotorConstants.LEVEL_ANGLE_DEG));

        // Add them together, but never go over the max.
        volts = MathUtil.clamp(pidVolts + gravityVolts,
            -ScoreMotorConstants.MAX_VOLTS, ScoreMotorConstants.MAX_VOLTS);
        motor.setVoltage(volts);
    }

    // STEP 6: Stop the motor, and clear the old PID math so the next move starts fresh.
    public void stop() {
        volts = 0.0;
        motor.stopMotor();
        pid.reset();
    }

    // STEP 7: Are we there yet?
    public boolean isAtTarget() {
        return Math.abs(encoder.getAngleDegrees() - targetDegrees)
            <= ScoreMotorConstants.TOLERANCE_DEG;
    }

    // STEP 8: Send the values to the dashboard. This runs every 20 ms, even when disabled.
    @Override
    public void periodic() {
        SmartDashboard.putNumber("Score Motor/Target Degrees", targetDegrees);
        SmartDashboard.putNumber("Score Motor/Volts", volts);
        SmartDashboard.putBoolean("Score Motor/At Target", isAtTarget());
        SmartDashboard.putBoolean("Score Motor/Safe To Move", isSafeToMove());
    }
}