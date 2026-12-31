package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.RunCommand;
import com.arcrobotics.ftclib.command.button.Trigger;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.jumpypants.murphy.states.StateMachine;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.commandGroups.ShootOnTheMoveCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.commands.TransferCommand;

@Configurable
@TeleOp(name="TeleopMain", group="Main")
public class MainTeleOp extends LinearOpMode {
    StateMachine stateMachine;

    public static LimelightLocalizer limelightLocalizer;

    @Override
    public void runOpMode() {
        MyRobot robotContext = new MyRobot(
                hardwareMap,
                telemetry,
                gamepad1,
                gamepad2
        );
        TelemetryManager telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(
                robotContext.driveSubsystem,
                robotContext.shooterSubsystem,
                robotContext.intakeSubsystem
        );

        // Gamepad 1: Driver Controls (Field-Centric Drive)
        robotContext.driveSubsystem.setDefaultCommand(
                new RunCommand(
                        () -> robotContext.driveSubsystem.driveFieldCentric(
                                Math.pow(gamepad1.left_stick_x, 3),
                                Math.pow(-gamepad1.left_stick_y, 3),
                                0.6 * Math.pow(-gamepad1.right_stick_x, 3)
                        ),
                        robotContext.driveSubsystem
                )
        );

        // Gamepad 1: Driver Intake Control (Left Trigger runs intake while held; stops when released)
        robotContext.intakeSubsystem.setDefaultCommand(
                new IntakeCommand(
                        robotContext.intakeSubsystem,
                        () -> gamepad1.left_trigger
                )
        );

        // Gamepad 2: Operator Outtake Control (Square Button - Reverse at full power)
        new Trigger(() -> gamepad2.square)
                .whileActiveContinuous(new IntakeCommand(robotContext.intakeSubsystem, () -> -1.0));

        // Gamepad 2 X / Cross Button: Triggers ShootOnTheMoveCommand while held
        new Trigger(() -> gamepad2.x)
                .whileActiveContinuous(
                        new ShootOnTheMoveCommand(
                                robotContext.shooterSubsystem,
                                robotContext.driveSubsystem,
                                limelightLocalizer,
                                () -> Math.pow(gamepad1.left_stick_x, 3),
                                () -> Math.pow(-gamepad1.left_stick_y, 3),
                                () -> gamepad2.right_trigger > 0.2, // Right trigger is driverShootSupplier
                                telemetry,
                                robotContext.getAlliance()
                        )
                );

        new Trigger(() -> gamepad2.right_trigger > 0.2)
                .whileActiveContinuous(new TransferCommand(robotContext.shooterSubsystem, () -> 1.0));

        new Trigger(() -> gamepad2.right_bumper)
                .whileActiveContinuous(new TransferCommand(robotContext.shooterSubsystem, () -> -1.0));

        Pose startingPose = new Pose(0, 0, Math.PI / 2);
        robotContext.driveSubsystem.setStartingPose(startingPose);

        waitForStart();

        robotContext.driveSubsystem.switchToTeleOp();

        try {
            limelightLocalizer = new LimelightLocalizer(hardwareMap.get(Limelight3A.class, "limelight"));
            limelightLocalizer.setPipeline(0);
            limelightLocalizer.start();
        } catch (Exception e) {
            limelightLocalizer = null;
        }

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();

            // Gamepad 2 Cross / A Button (Bottom Button) Edge Detection: Toggle Shooter Flywheel ON / OFF
//            boolean currentA2 = gamepad2.a;
//            if (currentA2 && !lastA2) {
//                shooterFlywheelOn = !shooterFlywheelOn;
//            }
//            lastA2 = currentA2;
//
//            // Shooter Flywheel Control
//            if (shooterFlywheelOn) {
//                robotContext.shooterSubsystem.setVelocity(2000.0);
//            } else {
//                robotContext.shooterSubsystem.stopShooter();
//            }

            if (stateMachine != null) {
                stateMachine.step();
            }

            Pose odoPose = robotContext.driveSubsystem.getPose();
            Pose fusedPose = (limelightLocalizer != null) ? limelightLocalizer.getFusedPose(odoPose) : odoPose;
            Pose currentPoseLL = (limelightLocalizer != null) ? limelightLocalizer.getCorrectedPoseInInches() : null;

            // Gamepad 1: Pose Reset Controls
            if (gamepad1.triangle) {
                robotContext.driveSubsystem.setPose(startingPose);
            }

            // Gamepad 1: Set Pose to Limelight Vision Pose
            if (gamepad1.circle && currentPoseLL != null) {
                robotContext.driveSubsystem.setPose(currentPoseLL);
            }

            telemetry.addData("x pos (fused)", fusedPose.getX());
            telemetry.addData("y pos (fused)", fusedPose.getY());
            telemetry.addData("heading pos (fused)", fusedPose.getHeading());
            if (currentPoseLL != null) {
                telemetry.addData("ll x pos", currentPoseLL.getX());
                telemetry.addData("ll y pos", currentPoseLL.getY());
            }
            if (limelightLocalizer != null) {
                telemetry.addData("AprilTag Sees Target", limelightLocalizer.seesAprilTag());
                telemetry.addData("Active Pipeline", limelightLocalizer.getCurrentPipeline());
                telemetry.addData("Limelight Confidence", limelightLocalizer.getConfidence());
            }
            telemetry.addData("shooter speed", robotContext.shooterSubsystem.getVelocity());
            telemetry.addData("target shooter speed", robotContext.shooterSubsystem.getTargetVelocity());

            telemetry.update();
        }
    }
}
