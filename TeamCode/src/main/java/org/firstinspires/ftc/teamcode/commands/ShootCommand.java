package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.LimelightLocalizer;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Basic ShootCommand that spins up the shooter motor to a target velocity.
 * When the shooter motor reaches the target speed (within a specified tolerance)
 * AND toShootSupplier is true, it turns on the transfer motor.
 * Switches Limelight to pipeline 1 when shooting, and back to 0 when finished.
 */
public class ShootCommand extends CommandBase {
    private final ShooterSubsystem shooterSubsystem;
    private final LimelightLocalizer limelightLocalizer;
    private final DoubleSupplier targetSpeedSupplier;
    private final DoubleSupplier transferPowerSupplier;
    private final BooleanSupplier toShootSupplier;
    private final double speedTolerance;

    /**
     * Full constructor including LimelightLocalizer and toShootSupplier condition.
     */
    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            LimelightLocalizer limelightLocalizer,
            DoubleSupplier targetSpeedSupplier,
            DoubleSupplier transferPowerSupplier,
            BooleanSupplier toShootSupplier,
            double speedTolerance
    ) {
        this.shooterSubsystem = shooterSubsystem;
        this.limelightLocalizer = limelightLocalizer;
        this.targetSpeedSupplier = targetSpeedSupplier;
        this.transferPowerSupplier = transferPowerSupplier;
        this.toShootSupplier = toShootSupplier != null ? toShootSupplier : () -> true;
        this.speedTolerance = speedTolerance;
        addRequirements(shooterSubsystem);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            DoubleSupplier targetSpeedSupplier,
            DoubleSupplier transferPowerSupplier,
            BooleanSupplier toShootSupplier,
            double speedTolerance
    ) {
        this(shooterSubsystem, null, targetSpeedSupplier, transferPowerSupplier, toShootSupplier, speedTolerance);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            LimelightLocalizer limelightLocalizer,
            DoubleSupplier targetSpeedSupplier,
            DoubleSupplier transferPowerSupplier,
            double speedTolerance
    ) {
        this(shooterSubsystem, limelightLocalizer, targetSpeedSupplier, transferPowerSupplier, () -> true, speedTolerance);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            DoubleSupplier targetSpeedSupplier,
            DoubleSupplier transferPowerSupplier,
            double speedTolerance
    ) {
        this(shooterSubsystem, null, targetSpeedSupplier, transferPowerSupplier, () -> true, speedTolerance);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            DoubleSupplier targetSpeedSupplier,
            DoubleSupplier transferPowerSupplier
    ) {
        this(shooterSubsystem, targetSpeedSupplier, transferPowerSupplier, 50.0);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            double targetSpeed,
            double transferPower,
            double speedTolerance
    ) {
        this(shooterSubsystem, () -> targetSpeed, () -> transferPower, speedTolerance);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            double targetSpeed,
            double transferPower
    ) {
        this(shooterSubsystem, () -> targetSpeed, () -> transferPower, 50.0);
    }

    public ShootCommand(
            ShooterSubsystem shooterSubsystem,
            double targetSpeed
    ) {
        this(shooterSubsystem, targetSpeed, 1.0);
    }

    @Override
    public void initialize() {
        if (limelightLocalizer != null) {
            limelightLocalizer.switchToShootingPipeline();
        }
    }

    @Override
    public void execute() {
        double targetSpeed = targetSpeedSupplier.getAsDouble();
        shooterSubsystem.setVelocity(targetSpeed);

        double transferPower = transferPowerSupplier.getAsDouble();
        boolean speedReady = shooterSubsystem.isAtTargetVelocity(speedTolerance);
        boolean toShootReady = toShootSupplier.getAsBoolean();

        if (speedReady && toShootReady) {
            shooterSubsystem.setTransferPower(transferPower);
        } else {
            shooterSubsystem.setTransferPower(0.0);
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
