package frc.robot.subsystems;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.constants.FeedMotorConstants;
import frc.robot.util.TunableNumber;

/**
 * Moves the Feed (intake) pivot to an angle and holds it there.
 *
 * <p>RULES:
 * <p>1. Make this ONE time, in RobotContainer.
 * <p>2. Only put ONE motor in here. A second motor gets its own files.
 * <p>3. Every command that moves this motor must put it in addRequirements().
 */
public class FeedMotor extends SubsystemBase {

    // STEP 1: Make the motor. The ID and the CAN bus come from the constants file.
    private final TalonFX motor =
        new TalonFX(FeedMotorConstants.CAN_ID, FeedMotorConstants.CAN_BUS);

    // STEP 2: Make the PID. It does the "how far away are we" math.
    private final PIDController pid = new PIDController(
        FeedMotorConstants.KP, FeedMotorConstants.KI, FeedMotorConstants.KD);

    // STEP 3: Numbers you can change live in Elastic, under "Tuning/Feed Motor".
    private final TunableNumber kP = new TunableNumber("Feed Motor/kP", FeedMotorConstants.KP);
    private final TunableNumber kI = new TunableNumber("Feed Motor/kI", FeedMotorConstants.KI);
    private final TunableNumber kD = new TunableNumber("Feed Motor/kD", FeedMotorConstants.KD);
    private final TunableNumber kG = new TunableNumber("Feed Motor/kG", FeedMotorConstants.KG);
    private final TunableNumber kSpring =
        new TunableNumber("Feed Motor/kSpring", FeedMotorConstants.KSPRING);
    private final TunableNumber maxVoltsUp =
        new TunableNumber("Feed Motor/Max Volts Up", FeedMotorConstants.MAX_VOLTS_UP);
    private final TunableNumber maxVoltsDown =
        new TunableNumber("Feed Motor/Max Volts Down", FeedMotorConstants.MAX_VOLTS_DOWN);
    private final TunableNumber tuningTarget =
        new TunableNumber("Feed Motor/Target Degrees", FeedMotorConstants.TARGET_ANGLE_DEG);

    // The encoder is made in RobotContainer and handed to us. Do not make a new one here.
    private final FeedEncoder encoder;

    // Saved so we can see them on the dashboard.
    private double targetDegrees = FeedMotorConstants.TARGET_ANGLE_DEG;
    private double volts = 0.0;

    // STEP 4: Set up the motor. This runs one time, when the robot turns on.
    public FeedMotor(FeedEncoder encoder) {
        this.encoder = encoder;

        TalonFXConfiguration config = new TalonFXConfiguration();
        config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
        config.MotorOutput.Inverted = FeedMotorConstants.INVERTED
            ? InvertedValue.Clockwise_Positive
            : InvertedValue.CounterClockwise_Positive;
        config.CurrentLimits.StatorCurrentLimit = FeedMotorConstants.STATOR_LIMIT_AMPS;
        config.CurrentLimits.StatorCurrentLimitEnable = true;
        config.CurrentLimits.SupplyCurrentLimit = FeedMotorConstants.SUPPLY_LIMIT_AMPS;
        config.CurrentLimits.SupplyCurrentLimitEnable = true;
        motor.getConfigurator().apply(config);

        // I only builds up close to the target.
        pid.setIZone(FeedMotorConstants.I_ZONE_DEG);
    }

    // STEP 5: Can we move at all? Only if we can read the encoder.
    public boolean isSafeToMove() {
        return encoder.isConnected();
    }

    // STEP 6: Go to an angle. A command has to call this over and over, every 20 ms.
    public void goToAngle(double newTargetDegrees) {
        // Never aim for a spot outside of the limits.
        targetDegrees = MathUtil.clamp(newTargetDegrees,
            FeedMotorConstants.MIN_ANGLE_DEG, FeedMotorConstants.MAX_ANGLE_DEG);

        if (!isSafeToMove()) {
            stop();
            return;
        }

        // Use the newest numbers from Elastic.
        pid.setPID(kP.get(), kI.get(), kD.get());
        double up = maxVoltsUp.get();
        double down = maxVoltsDown.get();
        pid.setIntegratorRange(-down, up);

        double angle = encoder.getAngleDegrees();

        // PID: more power when we are far away, less power when we are close.
        double pidVolts = pid.calculate(angle, targetDegrees);

        // Gravity: the most help when the arm is level, less as it points up or down.
        double gravityVolts = kG.get()
            * Math.cos(Math.toRadians(angle - FeedMotorConstants.LEVEL_ANGLE_DEG));

        // Spring: pushes DOWN against the coil, more the closer we get to 0.
        double springVolts = -kSpring.get()
            * Math.max(0.0, FeedMotorConstants.SPRING_START_DEG - angle);

        // Add them together, but never go over the max.
        volts = MathUtil.clamp(pidVolts + gravityVolts + springVolts, -down, up);

        // Past a limit? Only allow pushing back toward the safe range. Never get stuck.
        if (angle >= FeedMotorConstants.MAX_ANGLE_DEG && volts > 0) {
            volts = 0.0;
        }
        if (angle <= FeedMotorConstants.MIN_ANGLE_DEG && volts < 0) {
            volts = 0.0;
        }

        motor.setVoltage(volts);
    }

    // STEP 7: Stop the motor, and clear the old PID math so the next move starts fresh.
    public void stop() {
        volts = 0.0;
        motor.stopMotor();
        pid.reset();
    }

    // STEP 8: Are we there yet? Autos can wait for this.
    public boolean isAtTarget() {
        return Math.abs(encoder.getAngleDegrees() - targetDegrees)
            <= FeedMotorConstants.TOLERANCE_DEG;
    }

    /** The target typed in Elastic under "Tuning/Feed Motor/Target Degrees". */
    public double getTuningTargetDegrees() {
        return tuningTarget.get();
    }

    // STEP 9: Send the values to the dashboard. This runs every 20 ms, even when disabled.
    @Override
    public void periodic() {
        double angle = encoder.getAngleDegrees();
        SmartDashboard.putNumber("Feed Motor/Angle Degrees", angle);
        SmartDashboard.putNumber("Feed Motor/Target Degrees", targetDegrees);
        SmartDashboard.putNumber("Feed Motor/Error Degrees", targetDegrees - angle);
        SmartDashboard.putNumber("Feed Motor/Volts", volts);
        SmartDashboard.putBoolean("Feed Motor/At Target", isAtTarget());
        SmartDashboard.putBoolean("Feed Motor/Safe To Move", isSafeToMove());
        SmartDashboard.putBoolean("Feed Motor/Past A Limit",
            angle >= FeedMotorConstants.MAX_ANGLE_DEG || angle <= FeedMotorConstants.MIN_ANGLE_DEG);
    }
}