package org.firstinspires.ftc.teamcode.commandGroups;

import com.arcrobotics.ftclib.command.ParallelDeadlineGroup;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.commands.FollowPathWithVirtualTargetHeadingCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.targetingUtils.NewtonRaphsonShooterSolver;
import org.firstinspires.ftc.teamcode.targetingUtils.ShootingTargetInfo;

/**
 * FollowPathAndShootCommand follows a PedroPathing path along X and Y while continuously
 * orienting the casemate robot toward the virtual target and shooting on the move in parallel.
 * The path following serves as the deadline, automatically ending the shooting sequence when the path completes.
 */
public class FollowPathAndShootCommand extends ParallelDeadlineGroup {

    public FollowPathAndShootCommand(
            DriveSubsystem driveSubsystem,
            ShooterSubsystem shooterSubsystem,
            Follower follower,
            Path path,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance,
            Telemetry telemetry
    ) {
        super(
                new FollowPathWithVirtualTargetHeadingCommand(
                        driveSubsystem,
                        follower,
                        path,
                        alliance
                ),
                new ShootCommand(
                        shooterSubsystem,
                        limelightLocalizer,
                        () -> {
                            Pose currentPose = (driveSubsystem != null) ? driveSubsystem.getPose() : new Pose(0, 0, 0);
                            Pose targetPose = Constants.Target.getTargetForPose(currentPose, alliance);
                            ShootingTargetInfo targetInfo = NewtonRaphsonShooterSolver.calculateTargeting(
                                    currentPose,
                                    new Pose(0, 0, 0),
                                    targetPose,
                                    Constants.Shooter.distanceToSpeed,
                                    Constants.Shooter.distanceToTimeOfFlight
                            );
                            return targetInfo.getTargetShooterSpeed();
                        },
                        () -> 1.0,
                        100.0
                )
        );
    }

    public FollowPathAndShootCommand(
            DriveSubsystem driveSubsystem,
            ShooterSubsystem shooterSubsystem,
            Follower follower,
            Path path,
            MyRobot.Alliance alliance
    ) {
        this(driveSubsystem, shooterSubsystem, follower, path, null, alliance, null);
    }
}
