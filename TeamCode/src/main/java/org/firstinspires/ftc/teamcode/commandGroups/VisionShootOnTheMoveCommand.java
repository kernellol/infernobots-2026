package org.firstinspires.ftc.teamcode.commandGroups;

import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.commands.PointToTargetCommand;
import org.firstinspires.ftc.teamcode.commands.PointToVirtualTargetCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * VisionShootOnTheMoveCommandGroup:
 * 1. Turns towards the target position using PointToVirtualTargetCommand.
 * 2. Checks if Limelight sees an AprilTag.
 * 3. Switches Limelight pipeline to 1 when active for target aiming & shooting.
 * 4. If AprilTag is detected: executes ShootOnTheMoveCommand immediately.
 * 5. If AprilTag is NOT detected: moves to the opposite side of the field (and rotates to face the opposite direction) while taking driver joystick inputs, then retries aiming and shooting.
 * 6. Switches Limelight pipeline back to 0 when finished.
 */
public class VisionShootOnTheMoveCommand extends SequentialCommandGroup {

    public VisionShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        Supplier<Pose> altFieldPoseSupplier = () -> {
            Pose currentPose = driveSubsystem.getPose();
            if (currentPose == null) currentPose = new Pose(72, 72, 0);
            double altX = 144.0 - currentPose.getX();
            // Opposite heading direction (rotated by 180 degrees / PI radians)
            double altHeading = normalizeAngleStatic(currentPose.getHeading() + Math.PI);
            return new Pose(altX, currentPose.getY(), altHeading);
        };

        addCommands(
                new PointToTargetCommand(driveSubsystem, telemetry, driverXSupplier, driverYSupplier, alliance).withTimeout(1500),

                new CommandBase() {
                    private CommandBase activeSubCommand = null;

                    @Override
                    public void initialize() {
                        if (limelightLocalizer != null) {
                            limelightLocalizer.switchToShootingPipeline();
                        }

                        boolean tagSeen = limelightLocalizer != null && limelightLocalizer.seesAprilTag();
                        if (telemetry != null) {
                            telemetry.addData("VisionShoot AprilTag Seen", tagSeen);
                        }

                        if (tagSeen) {
                            activeSubCommand = new ShootOnTheMoveCommand(
                                    shooterSubsystem,
                                    driveSubsystem,
                                    limelightLocalizer,
                                    driverXSupplier,
                                    driverYSupplier,
                                    telemetry,
                                    alliance
                            );
                        } else {
                            activeSubCommand = new SequentialCommandGroup(
                                    new RelocateCommand(driveSubsystem, altFieldPoseSupplier, driverXSupplier, driverYSupplier).withTimeout(3500),
                                    new ShootOnTheMoveCommand(
                                            shooterSubsystem,
                                            driveSubsystem,
                                            limelightLocalizer,
                                            driverXSupplier,
                                            driverYSupplier,
                                            telemetry,
                                            alliance
                                    )
                            );
                        }
                        activeSubCommand.initialize();
                    }

                    @Override
                    public void execute() {
                        if (activeSubCommand != null) {
                            activeSubCommand.execute();
                        }
                    }

                    @Override
                    public boolean isFinished() {
                        return activeSubCommand != null && activeSubCommand.isFinished();
                    }

                    @Override
                    public void end(boolean interrupted) {
                        if (activeSubCommand != null) {
                            activeSubCommand.end(interrupted);
                        }
                        if (limelightLocalizer != null) {
                            limelightLocalizer.switchToLocalizationPipeline();
                        }
                    }
                }
        );
    }

    private static double normalizeAngleStatic(double angle) {
        double normalized = angle;
        while (normalized > Math.PI) normalized -= 2 * Math.PI;
        while (normalized < -Math.PI) normalized += 2 * Math.PI;
        return normalized;
    }

    /**
     * RelocateCommand drives toward the relocation pose while dynamically accepting driver joystick inputs.
     */
    private static class RelocateCommand extends CommandBase {
        private final DriveSubsystem driveSubsystem;
        private final Supplier<Pose> targetPoseSupplier;
        private final DoubleSupplier driverXSupplier;
        private final DoubleSupplier driverYSupplier;

        private double kP_trans = 0.05; // Proportional gain for translation
        private double kP_heading = 1.5; // Proportional gain for heading
        private double positionTolerance = 4.0; // Finish within 4 inches of target

        public RelocateCommand(
                DriveSubsystem driveSubsystem,
                Supplier<Pose> targetPoseSupplier,
                DoubleSupplier driverXSupplier,
                DoubleSupplier driverYSupplier
        ) {
            this.driveSubsystem = driveSubsystem;
            this.targetPoseSupplier = targetPoseSupplier;
            this.driverXSupplier = driverXSupplier;
            this.driverYSupplier = driverYSupplier;
            addRequirements(driveSubsystem);
        }

        @Override
        public void execute() {
            Pose currentPose = driveSubsystem.getPose();
            Pose targetPose = targetPoseSupplier.get();

            if (currentPose == null) currentPose = new Pose(0, 0, 0);
            if (targetPose == null) targetPose = new Pose(0, 0, 0);

            double errorX = targetPose.getX() - currentPose.getX();
            double errorY = targetPose.getY() - currentPose.getY();

            // Auto-relocation translation velocity
            double autoX = Math.max(-1.0, Math.min(1.0, kP_trans * errorX));
            double autoY = Math.max(-1.0, Math.min(1.0, kP_trans * errorY));

            // Heading alignment
            double headingError = normalizeAngleStatic(targetPose.getHeading() - currentPose.getHeading());
            double omega = Math.max(-1.0, Math.min(1.0, kP_heading * headingError));

            // Blend auto relocation translation with driver joystick inputs
            double combinedX = Math.max(-1.0, Math.min(1.0, autoX + driverXSupplier.getAsDouble()));
            double combinedY = Math.max(-1.0, Math.min(1.0, autoY + driverYSupplier.getAsDouble()));

            driveSubsystem.driveFieldCentric(combinedX, combinedY, omega);
        }

        @Override
        public boolean isFinished() {
            Pose currentPose = driveSubsystem.getPose();
            Pose targetPose = targetPoseSupplier.get();
            if (currentPose == null || targetPose == null) return true;

            double dist = Math.hypot(targetPose.getX() - currentPose.getX(), targetPose.getY() - currentPose.getY());
            return dist <= positionTolerance;
        }

        @Override
        public void end(boolean interrupted) {
            driveSubsystem.driveFieldCentric(0, 0, 0);
        }
    }
}
