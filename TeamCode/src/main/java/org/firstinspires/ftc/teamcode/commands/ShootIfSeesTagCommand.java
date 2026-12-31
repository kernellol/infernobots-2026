package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.targetingUtils.NewtonRaphsonShooterSolver;
import org.firstinspires.ftc.teamcode.targetingUtils.ShootingTargetInfo;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * ShootIfSeesTagCommand:
 * Uses ShootCommand directly, supplying toShootSupplier as limelightLocalizer.isTagCenteredHorizontally().
 * Calculates static distance-based shooter speed for current pose and runs transfer when at speed and AprilTag is centered horizontally.
 */
public class ShootIfSeesTagCommand extends CommandBase {
    private final ShootCommand internalShootCommand;

    public ShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance,
            DoubleSupplier transferPowerSupplier,
            double speedTolerance,
            double maxTxDegrees
    ) {
        BooleanSupplier tagCenteredSupplier = () -> limelightLocalizer != null && limelightLocalizer.isTagCenteredHorizontally(maxTxDegrees);

        DoubleSupplier staticSpeedSupplier = () -> {
            Pose robotPose = (driveSubsystem != null) ? driveSubsystem.getPose() : new Pose(0, 0, 0);
            if (robotPose == null) robotPose = new Pose(0, 0, 0);

            Pose targetPose = Constants.Target.getTargetForPose(robotPose, alliance);

            ShootingTargetInfo targetInfo = NewtonRaphsonShooterSolver.calculateTargeting(
                    robotPose,
                    new Pose(0, 0, 0), // Stationary velocity assumption
                    targetPose,
                    Constants.Shooter.distanceFromTagToSpeed,
                    Constants.Shooter.distanceFromTagToTimeOfFlight
            );
            return targetInfo.getTargetShooterSpeed();
        };

        this.internalShootCommand = new ShootCommand(
                shooterSubsystem,
                limelightLocalizer,
                staticSpeedSupplier,
                transferPowerSupplier,
                tagCenteredSupplier,
                speedTolerance
        );

        addRequirements(shooterSubsystem);
    }

    public ShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance,
            DoubleSupplier transferPowerSupplier,
            double speedTolerance
    ) {
        this(shooterSubsystem, driveSubsystem, limelightLocalizer, alliance, transferPowerSupplier, speedTolerance, 5.0);
    }

    public ShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, limelightLocalizer, alliance, () -> 1.0, 100.0, 5.0);
    }

    @Override
    public void initialize() {
        internalShootCommand.initialize();
    }

    @Override
    public void execute() {
        internalShootCommand.execute();
    }

    @Override
    public void end(boolean interrupted) {
        internalShootCommand.end(interrupted);
    }
}
