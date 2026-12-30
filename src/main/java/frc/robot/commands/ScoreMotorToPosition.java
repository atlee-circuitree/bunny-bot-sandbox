package frc.robot.commands;

import java.util.function.DoubleSupplier;

import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.ScoreMotor;

/**
 * Moves the Score pivot to an angle, then holds it there.
 *
 * <p>Two ways to use it:
 * <p>- A fixed angle: new ScoreMotorToPosition(scoreMotor, 70.0)
 * <p>- A changing angle, like the Elastic box: new ScoreMotorToPosition(scoreMotor, scoreMotor::getTuningTargetDegrees)
 */
public class ScoreMotorToPosition extends Command {

    private final ScoreMotor motor;
    private final DoubleSupplier targetDegrees;

    /** Go to an angle that can change while the command runs. */
    public ScoreMotorToPosition(ScoreMotor motor, DoubleSupplier targetDegrees) {
        this.motor = motor;
        this.targetDegrees = targetDegrees;

        // This command moves the motor, so it needs the motor. It does NOT need the encoder.
        addRequirements(motor);
    }

    /** Go to one fixed angle. */
    public ScoreMotorToPosition(ScoreMotor motor, double targetDegrees) {
        this(motor, () -> targetDegrees);
    }

    // Runs every 20 ms while the command is on.
    @Override
    public void execute() {
        motor.goToAngle(targetDegrees.getAsDouble());
    }

    // Runs one time when the command stops, like when the robot is disabled.
    @Override
    public void end(boolean interrupted) {
        motor.stop();
    }

    // Never finish by itself. If it finished, the motor would let go and the arm would fall.
    // In an auto, add .until(scoreMotor::isAtTarget) or .withTimeout(...) when needed.
    @Override
    public boolean isFinished() {
        return false;
    }
}