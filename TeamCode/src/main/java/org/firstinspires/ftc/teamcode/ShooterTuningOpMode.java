package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commands.IntakeCommand;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@Configurable
@TeleOp(name = "ShooterTuningOpMode", group = "Tuning")
public class ShooterTuningOpMode extends LinearOpMode {

    public static double SPEED_INCREMENT_FINE = 25.0; // Ticks/sec step for Triangle / X
    public static double SPEED_INCREMENT_COARSE = 100.0; // Ticks/sec step for DPad Up / Down

    private double targetSpeed = Constants.Shooter.defaultSpeed;
    private final List<Double> savedSpeeds = new ArrayList<>();

    private boolean lastTriangle = false;
    private boolean lastX = false;
    private boolean lastDpadUp = false;
    private boolean lastDpadDown = false;
    private boolean lastSquare = false;
    private boolean lastCircle = false;
    private final float manualIntakeControlFactor = 0.7f;

    @Override
    public void runOpMode() {
        MyRobot robotContext = new MyRobot(
                hardwareMap,
                telemetry,
                gamepad1,
                gamepad2
        );

        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(
                robotContext.driveSubsystem,
                robotContext.shooterSubsystem,
                robotContext.intakeSubsystem
        );

        // Drive controls (Field-centric)
        robotContext.driveSubsystem.setDefaultCommand(
                new RunCommand(
                        () -> robotContext.driveSubsystem.driveFieldCentric(
                                Math.pow(gamepad1.left_stick_x, 3),
                                Math.pow(-gamepad1.left_stick_y, 3),
                                Math.pow(-gamepad1.right_stick_x, 3)
                        ),
                        robotContext.driveSubsystem
                )
        );

        Pose startingPose = new Pose(0, 0, Math.PI / 2);
        robotContext.driveSubsystem.setStartingPose(startingPose);

        telemetry.addData("Status", "Initialized. Press START to tune shooter speed.");
        telemetry.update();

        waitForStart();

        robotContext.driveSubsystem.switchToTeleOp();

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();

            robotContext.intakeSubsystem.setDefaultCommand(
                    new IntakeCommand(
                            robotContext.intakeSubsystem,
                            () -> (1 - manualIntakeControlFactor) + (manualIntakeControlFactor) * gamepad1.left_trigger
                    )
            );

            new Trigger(() -> gamepad1.x)
                    .whileActiveContinuous(new IntakeCommand(robotContext.intakeSubsystem, () -> -1.0));

            // Button edge detection for speed adjustments
            boolean currentTriangle = gamepad1.triangle;
            boolean currentX = gamepad1.x;
            boolean currentDpadUp = gamepad1.dpad_up;
            boolean currentDpadDown = gamepad1.dpad_down;
            boolean currentSquare = gamepad1.square;
            boolean currentCircle = gamepad1.circle;

            // Triangle: Increase speed (+25 ticks/sec)
            if (currentTriangle && !lastTriangle) {
                targetSpeed += SPEED_INCREMENT_FINE;
            }

            // X / Cross: Decrease speed (-25 ticks/sec)
            if (currentX && !lastX) {
                targetSpeed = Math.max(0, targetSpeed - SPEED_INCREMENT_FINE);
            }

            // Dpad Up: Coarse increase speed (+100 ticks/sec)
            if (currentDpadUp && !lastDpadUp) {
                targetSpeed += SPEED_INCREMENT_COARSE;
            }

            // Dpad Down: Coarse decrease speed (-100 ticks/sec)
            if (currentDpadDown && !lastDpadDown) {
                targetSpeed = Math.max(0, targetSpeed - SPEED_INCREMENT_COARSE);
            }

            // Square: Save current target speed into separate list
            if (currentSquare && !lastSquare) {
                savedSpeeds.add(targetSpeed);
                telemetry.log().add(String.format(Locale.US, "SAVED SPEED #%d: %.1f ticks/s", savedSpeeds.size(), targetSpeed));
            }

            // Circle: Clear saved speeds list
            if (currentCircle && !lastCircle) {
                savedSpeeds.clear();
                telemetry.log().add("Cleared all saved speeds.");
            }

            lastTriangle = currentTriangle;
            lastX = currentX;
            lastDpadUp = currentDpadUp;
            lastDpadDown = currentDpadDown;
            lastSquare = currentSquare;
            lastCircle = currentCircle;

            // Run shooter motor at targetSpeed when right trigger or bumper is pressed
            if (gamepad1.right_trigger > 0.1 || gamepad1.right_bumper) {
                robotContext.shooterSubsystem.setVelocity(targetSpeed);
                if (robotContext.shooterSubsystem.isAtTargetVelocity(100.0) || gamepad1.right_trigger > 0.8) {
                    robotContext.shooterSubsystem.setTransferPower(1.0);
                } else {
                    robotContext.shooterSubsystem.setTransferPower(0.0);
                }
            } else {
                robotContext.shooterSubsystem.stop();
            }

            // Telemetry output for driver & tuner
            telemetry.addData("=== SHOOTER TUNING ===", "");
            telemetry.addData("Target Speed (ticks/s)", "%.1f", targetSpeed);
            telemetry.addData("Actual Speed (ticks/s)", "%.1f", robotContext.shooterSubsystem.getVelocity());
            telemetry.addData("Shooter At Speed", robotContext.shooterSubsystem.isAtTargetVelocity(100.0));
            telemetry.addData("--- CONTROLS ---", "");
            telemetry.addData("Triangle / X", "+/- %.0f ticks/s", SPEED_INCREMENT_FINE);
            telemetry.addData("DPad Up / Down", "+/- %.0f ticks/s", SPEED_INCREMENT_COARSE);
            telemetry.addData("Right Trigger / Bumper", "Run Shooter & Transfer");
            telemetry.addData("Square", "Save Current Speed to List");
            telemetry.addData("Circle", "Clear Saved Speeds List");

            // Display all saved speeds in separate list
            telemetry.addData("--- SAVED SPEEDS ---", "");
            if (savedSpeeds.isEmpty()) {
                telemetry.addData("Saved Speeds", "No speeds recorded yet. Press Square to save.");
            } else {
                for (int i = 0; i < savedSpeeds.size(); i++) {
                    telemetry.addData(String.format(Locale.US, "Speed #%d", i + 1), "%.1f ticks/s", savedSpeeds.get(i));
                }
            }

            telemetry.update();
        }
    }
}
