package org.firstinspires.ftc.teamcode.commandGroups;

import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.commands.PointToVirtualTargetCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.targetingUtils.NewtonRaphsonShooterSolver;
import org.firstinspires.ftc.teamcode.targetingUtils.ShootingTargetInfo;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * CommandGroup that combines PointToVirtualTargetCommand and ShootCommand in parallel.
 * Automatically aims the drivebase at the appropriate Hive target based on field side while calculating
 * target shooter speed using Intermaps / Newton-Raphson solver and executing ShootCommand.
 */
public class ShootOnTheMoveCommand extends ParallelCommandGroup {

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            Supplier<Pose> robotPoseSupplier,
            Supplier<Pose> robotVelocitySupplier,
            Supplier<Pose> targetPoseSupplier,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            DoubleSupplier transferPowerSupplier,
            BooleanSupplier driverShootSupplier,
            double speedTolerance,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        DoubleSupplier targetSpeedSupplier = () -> {
            Pose robotPose = robotPoseSupplier.get();
            Pose robotVelocity = robotVelocitySupplier.get();
            Pose targetPose = targetPoseSupplier.get();

            if (robotPose == null) robotPose = new Pose(0, 0, 0);
            if (robotVelocity == null) robotVelocity = new Pose(0, 0, 0);
            if (targetPose == null) targetPose = Constants.Target.getTargetForPose(robotPose, alliance);

            ShootingTargetInfo targetInfo = NewtonRaphsonShooterSolver.calculateTargeting(
                    robotPose,
                    robotVelocity,
                    targetPose,
                    Constants.Shooter.distanceFromTagToSpeed,
                    Constants.Shooter.distanceFromTagToTimeOfFlight
            );
            return targetInfo.getTargetShooterSpeed();
        };

        BooleanSupplier toShootSupplier = () -> {
            boolean driverShootReady = driverShootSupplier.getAsBoolean();

            Pose robotPose = robotPoseSupplier.get();
            if (robotPose == null) return driverShootReady;
            Pose targetPose = targetPoseSupplier.get();
            if (targetPose == null) return driverShootReady;
            Pose robotVelocity = robotVelocitySupplier.get();
            if (robotVelocity == null) robotVelocity = new Pose(0, 0, 0);

            ShootingTargetInfo targetInfo = NewtonRaphsonShooterSolver.calculateTargeting(
                    robotPose,
                    robotVelocity,
                    targetPose,
                    Constants.Shooter.distanceFromTagToSpeed,
                    Constants.Shooter.distanceFromTagToTimeOfFlight
            );
            double targetHeading = targetInfo.getTargetHeading();
            double currentHeading = robotPose.getHeading();
            double headingError = Math.abs(normalizeAngleStatic(targetHeading - currentHeading));
            boolean pointedReady = headingError <= Math.toRadians(4.0);

            return driverShootReady && pointedReady;
        };

        addCommands(
                new PointToVirtualTargetCommand(
                        driveSubsystem,
                        robotPoseSupplier,
                        robotVelocitySupplier,
                        targetPoseSupplier,
                        driverXSupplier,
                        driverYSupplier,
                        telemetry,
                        alliance
                ),
                new ShootCommand(
                        shooterSubsystem,
                        limelightLocalizer,
                        targetSpeedSupplier,
                        transferPowerSupplier,
                        toShootSupplier,
                        speedTolerance
                )
        );
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            BooleanSupplier driverShootSupplier,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        this(
                shooterSubsystem,
                driveSubsystem,
                limelightLocalizer,
                driveSubsystem::getPose,
                () -> new Pose(0, 0, 0),
                () -> Constants.Target.getTargetForPose(driveSubsystem.getPose(), alliance),
                driverXSupplier,
                driverYSupplier,
                () -> 1.0,
                driverShootSupplier,
                50.0,
                telemetry,
                alliance
        );
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        this(
                shooterSubsystem,
                driveSubsystem,
                limelightLocalizer,
                driverXSupplier,
                driverYSupplier,
                () -> true,
                telemetry,
                alliance
        );
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            MyRobot.Alliance alliance
    ) {
        this(
                shooterSubsystem,
                driveSubsystem,
                null,
                driveSubsystem::getPose,
                () -> new Pose(0, 0, 0),
                () -> Constants.Target.getTargetForPose(driveSubsystem.getPose(), alliance),
                () -> 0.0,
                () -> 0.0,
                () -> 1.0,
                () -> true,
                50.0,
                null,
                alliance
        );
    }

    private static double normalizeAngleStatic(double angle) {
        double normalized = angle;
        while (normalized > Math.PI) normalized -= 2 * Math.PI;
        while (normalized < -Math.PI) normalized += 2 * Math.PI;
        return normalized;
    }
}
