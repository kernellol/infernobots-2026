package org.firstinspires.ftc.teamcode.commandGroups;

import com.arcrobotics.ftclib.command.ParallelCommandGroup;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.MyRobot;
import org.firstinspires.ftc.teamcode.commands.PointToTargetCommand;
import org.firstinspires.ftc.teamcode.commands.ShootIfSeesTagCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.util.function.DoubleSupplier;

/**
 * PointAndShootIfSeesTagCommand:
 * Rotates the drivebase chassis using Limelight tag offset angle while concurrently
 * checking if Limelight sees an AprilTag and executing stationary distance-based shooting.
 */
public class PointAndShootIfSeesTagCommand extends ParallelCommandGroup {

    public PointAndShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance,
            DoubleSupplier driverXSupplier,
            DoubleSupplier driverYSupplier,
            Telemetry telemetry
    ) {
        addCommands(
                new PointToTargetCommand(
                        driveSubsystem,
                        limelightLocalizer,
                        telemetry,
                        driverXSupplier,
                        driverYSupplier,
                        alliance
                ),
                new ShootIfSeesTagCommand(
                        shooterSubsystem,
                        driveSubsystem,
                        limelightLocalizer,
                        alliance
                )
        );
    }

    public PointAndShootIfSeesTagCommand(
            ShooterSubsystem shooterSubsystem,
            DriveSubsystem driveSubsystem,
            LimelightLocalizer limelightLocalizer,
            MyRobot.Alliance alliance
    ) {
        this(shooterSubsystem, driveSubsystem, limelightLocalizer, alliance, () -> 0.0, () -> 0.0, null);
    }
}
