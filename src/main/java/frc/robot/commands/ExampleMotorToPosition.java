package frc.robot.commands;

import edu.wpi.first.wpilibj2.command.Command;

import frc.robot.subsystems.ExampleMotor;

/** Moves the Example motor to an angle, then holds it there. */
public class ExampleMotorToPosition extends Command {

    private final ExampleMotor motor;
    private final double targetDegrees;

    public ExampleMotorToPosition(ExampleMotor motor, double targetDegrees) {
        this.motor = motor;
        this.targetDegrees = targetDegrees;

        // This command moves the motor, so it needs the motor. It does NOT need the encoder.
        addRequirements(motor);
    }

    // Runs every 20 ms while the command is on.
    @Override
    public void execute() {
        motor.goToAngle(targetDegrees);
    }

    // Runs one time when the command stops, like when the robot is disabled.
    @Override
    public void end(boolean interrupted) {
        motor.stop();
    }

    // Never finish by itself. If it finished, the motor would let go and the arm would fall.
    @Override
    public boolean isFinished() {
        return false;
    }
}