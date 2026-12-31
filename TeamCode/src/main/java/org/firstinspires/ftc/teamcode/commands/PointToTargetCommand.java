package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * PointToTargetCommand:
 * Rotates the drivebase chassis to align directly with the target using Limelight AprilTag horizontal angle (tx).
 * No Newton-Raphson solver used. Falls back to field pose calculation if AprilTag is not currently detected.
 */
public class PointToTargetCommand extends CommandBase {
    private final DriveSubsystem driveSubsystem;
    private final LimelightLocalizer limelightLocalizer;
    private final Supplier<Pose> robotPoseSupplier;
    private final Supplier<Pose> targetPoseSupplier;
    private final DoubleSupplier driverXSupplier;
    private final DoubleSupplier driverYSupplier;
    private final Telemetry telemetry;
    private final MyRobot.Alliance alliance;

    private double kP = 1.5; // Proportional gain for heading control

    public PointToTargetCommand(
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            Supplier<Pose> robotPoseSupplier,
            Supplier<Pose> targetPoseSupplier,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        this.driveSubsystem = driveSubsystem;
        this.limelightLocalizer = limelightLocalizer;
        this.robotPoseSupplier = robotPoseSupplier;
        this.targetPoseSupplier = targetPoseSupplier;
        this.driverXSupplier = driverXSupplier;
        this.driverYSupplier = driverYSupplier;
        this.telemetry = telemetry;
        this.alliance = alliance;

        addRequirements(driveSubsystem);
    }

    public PointToTargetCommand(
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            Telemetry telemetry,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            MyRobot.Alliance alliance
    ) {
        this(
                driveSubsystem,
                limelightLocalizer,
                driveSubsystem != null ? driveSubsystem::getPose : null,
                driveSubsystem != null ? () -> Constants.Target.getTargetForPose(driveSubsystem.getPose(), alliance) : null,
                driverXSupplier,
                driverYSupplier,
                telemetry,
                alliance
        );
    }

    public PointToTargetCommand(
            DriveSubsystem driveSubsystem,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            MyRobot.Alliance alliance
    ) {
        this(driveSubsystem, null, null, driverXSupplier, driverYSupplier, alliance);
    }

    public void setKP(double kP) {
        this.kP = kP;
    }

    @Override
    public void execute() {
        double omega = 0.0;
        double headingError = 0.0;
        boolean tagTargeted = false;

        // Use Limelight tx horizontal angle error directly if AprilTag is detected
        if (limelightLocalizer != null && limelightLocalizer.seesAprilTag()) {
            double tx = limelightLocalizer.getTx();
            headingError = Math.toRadians(-tx);
            omega = Math.max(-1.0, Math.min(1.0, kP * headingError));
            tagTargeted = true;
        } else if (driveSubsystem != null) {
            // Fallback to field pose heading calculation if tag is not currently visible
            Pose robotPose = (robotPoseSupplier != null) ? robotPoseSupplier.get() : driveSubsystem.getPose();
            Pose targetPose = (targetPoseSupplier != null) ? targetPoseSupplier.get() : Constants.Target.getTargetForPose(robotPose, alliance);

            if (robotPose != null && targetPose != null) {
                double dx = targetPose.getX() - robotPose.getX();
                double dy = targetPose.getY() - robotPose.getY();
                double targetHeading = Math.atan2(dy, dx);
                headingError = normalizeAngle(targetHeading - robotPose.getHeading());
                omega = Math.max(-1.0, Math.min(1.0, kP * headingError));
            }
        }

        double x = (driverXSupplier != null) ? driverXSupplier.getAsDouble() : 0.0;
        double y = (driverYSupplier != null) ? driverYSupplier.getAsDouble() : 0.0;

        if (driveSubsystem != null) {
            driveSubsystem.driveFieldCentric(x, y, omega);
        }

        if (telemetry != null) {
            telemetry.addData("PointToTarget Tag Targeted", tagTargeted);
            telemetry.addData("PointToTarget Heading Error (deg)", Math.toDegrees(headingError));
            telemetry.addData("PointToTarget Omega", omega);
        }
    }

    private double normalizeAngle(double angle) {
        double normalized = angle;
        while (normalized > Math.PI) normalized -= 2 * Math.PI;
        while (normalized < -Math.PI) normalized += 2 * Math.PI;
        return normalized;
    }

    @Override
    public void end(boolean interrupted) {
        if (driveSubsystem != null) {
            driveSubsystem.driveFieldCentric(0, 0, 0);
        }
    }
}
