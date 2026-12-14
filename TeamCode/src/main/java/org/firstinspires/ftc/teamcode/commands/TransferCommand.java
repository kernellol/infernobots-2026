package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.util.function.DoubleSupplier;

public class TransferCommand extends CommandBase {
    private final ShooterSubsystem shooterSubsystem;
    private final DoubleSupplier power;

    public TransferCommand(
            ShooterSubsystem shooterSubsystem,
            DoubleSupplier transferPower
    ) {
        this.shooterSubsystem = shooterSubsystem;
        power = transferPower;
        addRequirements(shooterSubsystem);
    }

    @Override
    public void initialize() {}

    @Override
    public void execute() {
        shooterSubsystem.setTransferPower(power.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) {
        shooterSubsystem.stopTransfer();
    }
}
