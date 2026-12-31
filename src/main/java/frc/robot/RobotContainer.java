// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;

//import frc.robot.commands.ExampleMotorToPosition;
//import frc.robot.constants.ExampleMotorConstants;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

//import frc.robot.subsystems.ExampleEncoder;
//import frc.robot.subsystems.ExampleMotor;
// SCORE: put your import under this line
import frc.robot.subsystems.ScoreEncoder;
import frc.robot.subsystems.ScoreMotor;
import frc.robot.constants.ScoreMotorConstants;
//import frc.robot.constants.ScoreEncoderConstants;
import frc.robot.commands.ScoreMotorToPosition;


// FEED: put your import under this line
import frc.robot.subsystems.FeedEncoder;
import frc.robot.subsystems.FeedMotor;
import frc.robot.commands.FeedMotorToPosition;


public class RobotContainer {
    private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired top speed
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 of a rotation per second max angular velocity

    /* Setting up bindings for necessary control of the swerve drive platform */
    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive motors
    private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();
    private final SwerveRequest.PointWheelsAt point = new SwerveRequest.PointWheelsAt();

    private final Telemetry logger = new Telemetry(MaxSpeed);

    private final CommandXboxController Player1 = new CommandXboxController(0);

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();

    /* Encoders. Each one is made here, one time only. */
    //public final ExampleEncoder exampleEncoder = new ExampleEncoder();
    // SCORE: make your encoder under this line
    public final ScoreEncoder ScoreEncoder = new ScoreEncoder();

    // FEED: make your encoder under this line
    public final FeedEncoder feedEncoder = new FeedEncoder();

    /* Motors. Each one is made here, one time only. They go below the encoders they use. */
    //public final ExampleMotor exampleMotor = new ExampleMotor(exampleEncoder);
    // SCORE: make your motor under this line
    public final ScoreMotor ScoreMotor = new ScoreMotor(ScoreEncoder);

    // FEED: make your motor under this line
    public final FeedMotor feedMotor = new FeedMotor(feedEncoder);

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Note that X is defined as forward according to WPILib convention,
        // and Y is defined as to the left according to WPILib convention.
        drivetrain.setDefaultCommand(
            // Drivetrain will execute this command periodically
            drivetrain.applyRequest(() ->
                drive.withVelocityX(-Player1.getLeftY() * MaxSpeed) // Drive forward with negative Y (forward)
                    .withVelocityY(-Player1.getLeftX() * MaxSpeed) // Drive left with negative X (left)
                    .withRotationalRate(-Player1.getRightX() * MaxAngularRate) // Drive counterclockwise with negative X (left)
            )
        );

        // Idle while the robot is disabled. This ensures the configured
        // neutral mode is applied to the drive motors while disabled.
        final var idle = new SwerveRequest.Idle();
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest(() -> idle).ignoringDisable(true)
        );

        Player1.rightBumper().whileTrue(drivetrain.applyRequest(() -> brake)); // Moved from A
        Player1.b().whileTrue(drivetrain.applyRequest(() ->
            point.withModuleDirection(new Rotation2d(-Player1.getLeftY(), -Player1.getLeftX()))
        ));

        // Run SysId routines when holding back/start and X/Y.
        // Note that each routine should be run exactly once in a single log.
        Player1.back().and(Player1.y()).whileTrue(drivetrain.sysIdDynamic(Direction.kForward));
        Player1.back().and(Player1.x()).whileTrue(drivetrain.sysIdDynamic(Direction.kReverse));
        Player1.start().and(Player1.y()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kForward));
        Player1.start().and(Player1.x()).whileTrue(drivetrain.sysIdQuasistatic(Direction.kReverse));

        // Reset the field-centric heading on left bumper press.
        Player1.leftBumper().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));

        // Push A one time: the Example motor goes to its target and holds. Disable to stop it.
        //Player1.a().onTrue(
          //  new ExampleMotorToPosition(exampleMotor, ExampleMotorConstants.TARGET_ANGLE_DEG));
        // SCORE: put your button under this line
        //Player1.x().whileTrue(
            //new ScoreMotorToPosition(ScoreMotor, ScoreMotorConstants.TARGET_ANGLE_DEG));
        // Press X once: the pivot follows the target in Elastic. Press X again: stop.
        Player1.x().toggleOnTrue(
            new ScoreMotorToPosition(ScoreMotor, ScoreMotor::getTuningTargetDegrees));
        // FEED: put your button under this line
        // Press A once: the intake pivot follows the target in Elastic. Press A again: stop.
        Player1.a().toggleOnTrue(
            new FeedMotorToPosition(feedMotor, feedMotor::getTuningTargetDegrees));

        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        // Simple drive forward auton
        final var idle = new SwerveRequest.Idle();
        return Commands.sequence(
            // Reset our field centric heading to match the robot
            // facing away from our alliance station wall (0 deg).
            drivetrain.runOnce(() -> drivetrain.seedFieldCentric(Rotation2d.kZero)),
            // Then slowly drive forward (away from us) for 5 seconds.
            drivetrain.applyRequest(() ->
                drive.withVelocityX(0.5)
                    .withVelocityY(0)
                    .withRotationalRate(0)
            )
            .withTimeout(5.0),
            // Finally idle for the rest of auton
            drivetrain.applyRequest(() -> idle)
        );
    }
}