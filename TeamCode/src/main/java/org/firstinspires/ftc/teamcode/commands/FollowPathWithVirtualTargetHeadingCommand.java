package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.Constants;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.targetingUtils.NewtonRaphsonShooterSolver;
import org.firstinspires.ftc.teamcode.targetingUtils.ShootingTargetInfo;

import java.util.function.Supplier;

/**
 * FollowPathWithVirtualTargetHeadingCommand:
 * Follows a PedroPathing Path or PathChain along X and Y (translation)
 * while dynamically updating the robot heading to point towards the virtual target
 * calculated by NewtonRaphsonShooterSolver for the active Hive.
 */
public class FollowPathWithVirtualTargetHeadingCommand extends CommandBase {
    private final DriveSubsystem driveSubsystem;
    private final Follower follower;
    private final Path path;
    private final PathChain pathChain;
    private final Supplier<Pose> targetPoseSupplier;
    private final MyRobot.Alliance alliance;

    public FollowPathWithVirtualTargetHeadingCommand(
            DriveSubsystem driveSubsystem,
            Follower follower,
            Path path,
            Supplier<Pose> targetPoseSupplier,
            MyRobot.Alliance alliance
    ) {
        this.driveSubsystem = driveSubsystem;
        this.follower = follower;
        this.path = path;
        this.pathChain = null;
        this.targetPoseSupplier = targetPoseSupplier;
        this.alliance = alliance;
        if (driveSubsystem != null) {
            addRequirements(driveSubsystem);
        }
    }

    public FollowPathWithVirtualTargetHeadingCommand(
            DriveSubsystem driveSubsystem,
            Follower follower,
            PathChain pathChain,
            Supplier<Pose> targetPoseSupplier,
            MyRobot.Alliance alliance
    ) {
        this.driveSubsystem = driveSubsystem;
        this.follower = follower;
        this.path = null;
        this.pathChain = pathChain;
        this.targetPoseSupplier = targetPoseSupplier;
        this.alliance = alliance;
        if (driveSubsystem != null) {
            addRequirements(driveSubsystem);
        }
    }

    public FollowPathWithVirtualTargetHeadingCommand(
            DriveSubsystem driveSubsystem,
            Follower follower,
            Path path,
            MyRobot.Alliance alliance
    ) {
        this(
                driveSubsystem,
                follower,
                path,
                () -> Constants.Target.getTargetForPose(driveSubsystem != null ? driveSubsystem.getPose() : null, alliance),
                alliance
        );
    }

    @Override
    public void initialize() {
        if (follower == null) return;

        applyVirtualTargetHeading();

        if (pathChain != null) {
            follower.followPath(pathChain);
        } else if (path != null) {
            follower.followPath(path);
        }
    }

    @Override
    public void execute() {
        if (follower != null) {
            applyVirtualTargetHeading();
        }
    }

    private void applyVirtualTargetHeading() {
        if (driveSubsystem == null) return;

        Pose robotPose = driveSubsystem.getPose();
        if (robotPose == null) robotPose = new Pose(0, 0, 0);

        Supplier<Pose> targetSupplier = (targetPoseSupplier != null)
                ? targetPoseSupplier
                : () -> Constants.Target.getTargetForPose(driveSubsystem.getPose(), alliance);

        Pose targetPose = targetSupplier.get();
        if (targetPose == null) targetPose = new Pose(0, 0, 0);

        ShootingTargetInfo targetInfo = NewtonRaphsonShooterSolver.calculateTargeting(
                robotPose,
                new Pose(0, 0, 0),
                targetPose,
                Constants.Shooter.distanceToSpeed,
                Constants.Shooter.distanceToTimeOfFlight
        );

        double virtualTargetHeading = targetInfo.getTargetHeading();

        if (path != null) {
            path.setConstantHeadingInterpolation(virtualTargetHeading);
        }
    }

    @Override
    public boolean isFinished() {
        return follower == null || !follower.isBusy();
    }
}
