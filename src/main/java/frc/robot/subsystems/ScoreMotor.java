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
import frc.robot.util.TunableNumber;

/**
 * Moves the Score pivot to an angle and holds it there.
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

    // STEP 3: Numbers you can change live in Elastic, under "Tuning/Score Motor".
    private final TunableNumber kP = new TunableNumber("Score Motor/kP", ScoreMotorConstants.KP);
    private final TunableNumber kI = new TunableNumber("Score Motor/kI", ScoreMotorConstants.KI);
    private final TunableNumber kD = new TunableNumber("Score Motor/kD", ScoreMotorConstants.KD);
    private final TunableNumber kG = new TunableNumber("Score Motor/kG", ScoreMotorConstants.KG);
    private final TunableNumber kSpring =
        new TunableNumber("Score Motor/kSpring", ScoreMotorConstants.KSPRING);
    private final TunableNumber maxVoltsUp =
        new TunableNumber("Score Motor/Max Volts Up", ScoreMotorConstants.MAX_VOLTS_UP);
    private final TunableNumber maxVoltsDown =
        new TunableNumber("Score Motor/Max Volts Down", ScoreMotorConstants.MAX_VOLTS_DOWN);
    private final TunableNumber tuningTarget =
        new TunableNumber("Score Motor/Target Degrees", ScoreMotorConstants.TARGET_ANGLE_DEG);

    // The encoder is made in RobotContainer and handed to us. Do not make a new one here.
    private final ScoreEncoder encoder;

    // Saved so we can see them on the dashboard.
    private double targetDegrees = ScoreMotorConstants.TARGET_ANGLE_DEG;
    private double volts = 0.0;

    // STEP 4: Set up the motor. This runs one time, when the robot turns on.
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

        // I only builds up close to the target.
        pid.setIZone(ScoreMotorConstants.I_ZONE_DEG);
    }

    // STEP 5: Can we move at all? Only if we can read the encoder.
    public boolean isSafeToMove() {
        return encoder.isConnected();
    }

    // STEP 6: Go to an angle. A command has to call this over and over, every 20 ms.
    public void goToAngle(double newTargetDegrees) {
        // Never aim for a spot outside of the limits.
        targetDegrees = MathUtil.clamp(newTargetDegrees,
            ScoreMotorConstants.MIN_ANGLE_DEG, ScoreMotorConstants.MAX_ANGLE_DEG);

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
            * Math.cos(Math.toRadians(angle - ScoreMotorConstants.LEVEL_ANGLE_DEG));

        // Spring: pushes DOWN against the coil, more the closer we get to 0.
        double springVolts = -kSpring.get()
            * Math.max(0.0, ScoreMotorConstants.SPRING_START_DEG - angle);

        // Add them together, but never go over the max.
        volts = MathUtil.clamp(pidVolts + gravityVolts + springVolts, -down, up);

        // Past a limit? Only allow pushing back toward the safe range. Never get stuck.
        if (angle >= ScoreMotorConstants.MAX_ANGLE_DEG && volts > 0) {
            volts = 0.0;
        }
        if (angle <= ScoreMotorConstants.MIN_ANGLE_DEG && volts < 0) {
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
            <= ScoreMotorConstants.TOLERANCE_DEG;
    }

    /** The target typed in Elastic under "Tuning/Score Motor/Target Degrees". */
    public double getTuningTargetDegrees() {
        return tuningTarget.get();
    }

    // STEP 9: Send the values to the dashboard. This runs every 20 ms, even when disabled.
    @Override
    public void periodic() {
        double angle = encoder.getAngleDegrees();
        SmartDashboard.putNumber("Score Motor/Angle Degrees", angle);
        SmartDashboard.putNumber("Score Motor/Target Degrees", targetDegrees);
        SmartDashboard.putNumber("Score Motor/Error Degrees", targetDegrees - angle);
        SmartDashboard.putNumber("Score Motor/Volts", volts);
        SmartDashboard.putBoolean("Score Motor/At Target", isAtTarget());
        SmartDashboard.putBoolean("Score Motor/Safe To Move", isSafeToMove());
        SmartDashboard.putBoolean("Score Motor/Past A Limit",
            angle >= ScoreMotorConstants.MAX_ANGLE_DEG || angle <= ScoreMotorConstants.MIN_ANGLE_DEG);
    }
}