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

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * CommandGroup that combines PointToVirtualTargetCommand and ShootCommand in parallel.
 * Automatically aims the drivebase at the appropriate Hive target based on field side while calculating
 * target shooter speed using Intermaps / Newton-Raphson solver and executing ShootCommand.
 * Switches Limelight pipeline to 1 when active, and back to 0 when finished.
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
            double speedTolerance,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        // DoubleSupplier calculating dynamic target shooter speed from Intermaps & Newton-Raphson solver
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
                    Constants.Shooter.distanceToSpeed,
                    Constants.Shooter.distanceToTimeOfFlight
            );
            return targetInfo.getTargetShooterSpeed();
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
                        speedTolerance
                )
        );
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            Supplier<Pose> robotPoseSupplier,
            Supplier<Pose> robotVelocitySupplier,
            Supplier<Pose> targetPoseSupplier,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            DoubleSupplier transferPowerSupplier,
            double speedTolerance,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, null, robotPoseSupplier, robotVelocitySupplier, targetPoseSupplier, driverXSupplier, driverYSupplier, transferPowerSupplier, speedTolerance, telemetry, alliance);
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
                driveSubsystem::getPose,
                () -> new Pose(0, 0, 0),
                () -> Constants.Target.getTargetForPose(driveSubsystem.getPose(), alliance),
                driverXSupplier,
                driverYSupplier,
                () -> 1.0,
                50.0,
                telemetry,
                alliance
        );
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            Telemetry telemetry,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, null, driverXSupplier, driverYSupplier, telemetry, alliance);
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, driverXSupplier, driverYSupplier, null, alliance);
    }

    public ShootOnTheMoveCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, () -> 0.0, () -> 0.0, alliance);
    }
}
