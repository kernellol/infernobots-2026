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

import java.util.function.DoubleSupplier;

/**
 * ShootIfSeesTagCommand:
 * Checks if Limelight sees an AprilTag. If an AprilTag is detected,
 * calculates proper shooter speed for current distance (assuming stationary robot velocity)
 * and runs transfer motor once flywheel reaches speed.
 */
public class ShootIfSeesTagCommand extends CommandBase {
    private final ShooterSubsystem shooterSubsystem;
    private final DriveSubsystem driveSubsystem;
    private final LimelightLocalizer limelightLocalizer;
    private final MyRobot.Alliance alliance;
    private final DoubleSupplier transferPowerSupplier;
    private final double speedTolerance;

    public ShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance,
            DoubleSupplier transferPowerSupplier,
            double speedTolerance
    ) {
        this.shooterSubsystem = shooterSubsystem;
        this.driveSubsystem = driveSubsystem;
        this.limelightLocalizer = limelightLocalizer;
        this.alliance = alliance;
        this.transferPowerSupplier = transferPowerSupplier;
        this.speedTolerance = speedTolerance;

        addRequirements(shooterSubsystem);
    }

    public ShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, limelightLocalizer, alliance, () -> 1.0, 100.0);
    }

    @Override
    public void initialize() {
        if (limelightLocalizer != null) {
            limelightLocalizer.switchToShootingPipeline();
        }
    }

    @Override
    public void execute() {
        boolean seesTag = (limelightLocalizer != null) && limelightLocalizer.seesAprilTag();

        if (seesTag) {
            Pose robotPose = (driveSubsystem != null) ? driveSubsystem.getPose() : new Pose(0, 0, 0);
            if (robotPose == null) robotPose = new Pose(0, 0, 0);

            Pose targetPose = Constants.Target.getTargetForPose(robotPose, alliance);

            // Calculate static distance-based shooter speed (assuming zero robot velocity)
            ShootingTargetInfo targetInfo = NewtonRaphsonShooterSolver.calculateTargeting(
                    robotPose,
                    new Pose(0, 0, 0), // Stationary velocity assumption
                    targetPose,
                    Constants.Shooter.distanceToSpeed,
                    Constants.Shooter.distanceToTimeOfFlight
            );

            double targetSpeed = targetInfo.getTargetShooterSpeed();
            shooterSubsystem.setVelocity(targetSpeed);

            if (shooterSubsystem.isAtTargetVelocity(speedTolerance)) {
                shooterSubsystem.setTransferPower(transferPowerSupplier.getAsDouble());
            } else {
                shooterSubsystem.setTransferPower(0.0);
            }
        } else {
            shooterSubsystem.stop();
        }
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stop();
        if (limelightLocalizer != null) {
            limelightLocalizer.switchToLocalizationPipeline();
        }
    }
}
