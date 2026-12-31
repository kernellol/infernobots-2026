package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.commands.IntakeCommand;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@Configurable
@TeleOp(name = "ShooterTuningOpMode", group = "Tuning")
public class ShooterTuningOpMode extends LinearOpMode {

    public static double SPEED_INCREMENT_FINE = 25.0; // Ticks/sec step for Triangle / X
    public static double SPEED_INCREMENT_COARSE = 100.0; // Ticks/sec step for DPad Up / Down

    // Live shooter PIDF. Change with gamepad 2 or in Panels; no reinstall needed.
    public static double shooterP = Constants.Shooter.pidfCoefficients.p;
    public static double shooterI = Constants.Shooter.pidfCoefficients.i;
    public static double shooterD = Constants.Shooter.pidfCoefficients.d;
    public static double shooterF = Constants.Shooter.pidfCoefficients.f;
    public static double P_STEP = 0.1;
    public static double F_STEP = 0.5;

    public static LimelightLocalizer limelightLocalizer;

    // Last values sent to the motor, and what the motor said it is using
    private double sentP, sentI, sentD, sentF;
    private PIDFCoefficients motorPIDF;

    private boolean lastPUp = false;
    private boolean lastPDown = false;
    private boolean lastFUp = false;
    private boolean lastFDown = false;

    private double targetSpeed = Constants.Shooter.defaultSpeed;

    private static class SavedPoint {
        final double distance;
        final double speed;

        SavedPoint(double distance, double speed) {
            this.distance = distance;
            this.speed = speed;
        }
    }

    private final List<SavedPoint> savedPoints = new ArrayList<>();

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

        robotContext.intakeSubsystem.setDefaultCommand(
                new IntakeCommand(
                        robotContext.intakeSubsystem,
                        () -> (1 - manualIntakeControlFactor) + (manualIntakeControlFactor) * gamepad1.left_trigger
                )
        );

        new Trigger(() -> gamepad1.x)
                .whileActiveContinuous(new IntakeCommand(robotContext.intakeSubsystem, () -> -1.0));

        Pose startingPose = new Pose(0, 0, Math.PI / 2);
        robotContext.driveSubsystem.setStartingPose(startingPose);

        applyPIDF(robotContext);

        try {
            limelightLocalizer = new LimelightLocalizer(hardwareMap.get(Limelight3A.class, "limelight"));
            limelightLocalizer.setPipeline(1); // Pipeline 1 for targeting / shooting
            limelightLocalizer.start();
        } catch (Exception e) {
            limelightLocalizer = null;
        }

        telemetry.addData("Status", "Initialized. Press START to tune shooter speed.");
        telemetry.update();

        waitForStart();

        robotContext.driveSubsystem.switchToTeleOp();

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();

            double distanceToTag = (limelightLocalizer != null) ? limelightLocalizer.getDistanceFromTagInches() : 0.0;
            boolean seesTag = (limelightLocalizer != null) && limelightLocalizer.seesAprilTag();

            // Button edge detection for speed adjustments
            boolean currentTriangle = gamepad1.triangle;
            boolean currentX = gamepad1.cross; // not gamepad1.x: that is the Square button on a PlayStation controller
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

            // Square: Save current AprilTag distance and target speed
            if (currentSquare && !lastSquare) {
                savedPoints.add(new SavedPoint(distanceToTag, targetSpeed));
                Constants.Shooter.distanceFromTagToSpeed.add(distanceToTag, targetSpeed);
                String codeSnippet = String.format(Locale.US, "distanceFromTagToSpeed.add(%.2f, %.1f);", distanceToTag, targetSpeed);
                telemetry.log().add("SAVED POINT #" + savedPoints.size() + ": " + codeSnippet);
            }

            // Circle: Clear saved points list
            if (currentCircle && !lastCircle) {
                savedPoints.clear();
                Constants.Shooter.distanceFromTagToSpeed.clear();
                telemetry.log().add("Cleared all saved Intermap points.");
            }

            lastTriangle = currentTriangle;
            lastX = currentX;
            lastDpadUp = currentDpadUp;
            lastDpadDown = currentDpadDown;
            lastSquare = currentSquare;
            lastCircle = currentCircle;

            // Gamepad 2: live PIDF changes
            boolean pUp = gamepad2.dpad_right;
            boolean pDown = gamepad2.dpad_left;
            boolean fUp = gamepad2.dpad_up;
            boolean fDown = gamepad2.dpad_down;
            if (pUp && !lastPUp) shooterP += P_STEP;
            if (pDown && !lastPDown) shooterP = Math.max(0, shooterP - P_STEP);
            if (fUp && !lastFUp) shooterF += F_STEP;
            if (fDown && !lastFDown) shooterF = Math.max(0, shooterF - F_STEP);
            if (gamepad2.circle) {
                shooterI = 0;
                shooterD = 0;
            }
            if (gamepad2.triangle) {
                shooterP = 1.2;
                shooterI = 0;
                shooterD = 0;
                shooterF = 11.7;
            }
            lastPUp = pUp;
            lastPDown = pDown;
            lastFUp = fUp;
            lastFDown = fDown;

            // Only talk to the motor when a value changed (from the gamepad or from Panels)
            if (shooterP != sentP || shooterI != sentI || shooterD != sentD || shooterF != sentF) {
                applyPIDF(robotContext);
            }

            // Run shooter motor at targetSpeed when right trigger or bumper is pressed
            if (gamepad1.right_trigger > 0.1 || gamepad1.right_bumper) {
                robotContext.shooterSubsystem.setVelocity(targetSpeed);
                if (robotContext.shooterSubsystem.isAtTargetVelocity(100.0)) {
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
            telemetry.addData("Distance to AprilTag", seesTag ? String.format(Locale.US, "%.2f in", distanceToTag) : "No Tag Detected");
            telemetry.addData("Shooter At Speed", robotContext.shooterSubsystem.isAtTargetVelocity(100.0));
            telemetry.addData("PIDF asked for", "P %.2f  I %.2f  D %.2f  F %.2f", shooterP, shooterI, shooterD, shooterF);
            telemetry.addData("PIDF motor is using", motorPIDF == null ? "unknown"
                    : String.format(Locale.US, "P %.2f  I %.2f  D %.2f  F %.2f", motorPIDF.p, motorPIDF.i, motorPIDF.d, motorPIDF.f));
            telemetry.addData("--- CONTROLS ---", "");
            telemetry.addData("Gamepad 2 DPad Up / Down", "F +/- %.1f", F_STEP);
            telemetry.addData("Gamepad 2 DPad Right / Left", "P +/- %.1f", P_STEP);
            telemetry.addData("Gamepad 2 Circle", "Set I and D to 0");
            telemetry.addData("Gamepad 2 Triangle", "Load starting PIDF (1.2, 0, 0, 11.7)");
            telemetry.addData("Triangle / X", "+/- %.0f ticks/s", SPEED_INCREMENT_FINE);
            telemetry.addData("DPad Up / Down", "+/- %.0f ticks/s", SPEED_INCREMENT_COARSE);
            telemetry.addData("Right Trigger / Bumper", "Run Shooter & Transfer");
            telemetry.addData("Square", "Save Current Point (Tag Dist, Speed)");
            telemetry.addData("Circle", "Clear Saved Points");

            // Display all saved points with code snippets
            telemetry.addData("--- SAVED INTERMAP POINTS ---", "");
            if (savedPoints.isEmpty()) {
                telemetry.addData("Saved Points", "No points recorded yet. Press Square to save.");
            } else {
                for (int i = 0; i < savedPoints.size(); i++) {
                    SavedPoint pt = savedPoints.get(i);
                    telemetry.addData(String.format(Locale.US, "Point #%d", i + 1), "TagDist: %.2f in -> Speed: %.1f | Code: distanceFromTagToSpeed.add(%.2f, %.1f);", pt.distance, pt.speed, pt.distance, pt.speed);
                }
            }

            telemetry.update();
        }
    }

    /** Sends the current PIDF values to the motor, then reads back what the motor is using. */
    private void applyPIDF(MyRobot robotContext) {
        robotContext.shooterSubsystem.setPIDF(shooterP, shooterI, shooterD, shooterF);
        sentP = shooterP;
        sentI = shooterI;
        sentD = shooterD;
        sentF = shooterF;
        motorPIDF = robotContext.shooterSubsystem.getPIDF();
    }
}
