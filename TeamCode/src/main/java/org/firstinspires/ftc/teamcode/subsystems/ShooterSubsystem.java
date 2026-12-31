package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.Subsystem;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Constants;

public class ShooterSubsystem implements Subsystem {
    private final DcMotorEx shooterMotor;
    private final DcMotorEx transferMotor; //28 ticks per revolution
    private double targetVelocity = 0.0;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        this.shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        this.shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        this.shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        this.shooterMotor.setVelocityPIDFCoefficients(Constants.Shooter.pidfCoefficients.p, Constants.Shooter.pidfCoefficients.i, Constants.Shooter.pidfCoefficients.d, Constants.Shooter.pidfCoefficients.f);
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public ShooterSubsystem() {
        this(org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap);
    }

    public void setPower(double power) {
        shooterMotor.setPower(power);
    }

    public void setVelocity(double ticksPerSec) {
        this.targetVelocity = ticksPerSec;
        shooterMotor.setVelocity(ticksPerSec);
    }

    /** Sends new PIDF values to the shooter motor. Works while the program is running. */
    public void setPIDF(double p, double i, double d, double f) {
        shooterMotor.setVelocityPIDFCoefficients(p, i, d, f);
    }

    /** Asks the hub which PIDF values the shooter motor is really using. */
    public PIDFCoefficients getPIDF() {
        return shooterMotor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public double getVelocity() {
        return shooterMotor.getVelocity();
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    public boolean isAtTargetVelocity(double toleranceTicksPerSec) {
        return Math.abs(getVelocity() - targetVelocity) <= toleranceTicksPerSec;
    }

    public void setTransferPower(double power) {
        if (transferMotor != null) {
            transferMotor.setPower(power);
        }
    }

    public void stopShooter() {
        targetVelocity = 0.0;
        shooterMotor.setPower(0);
    }

    public void stopTransfer() {
        if (transferMotor != null) {
            transferMotor.setPower(0);
        }
    }

    public void stop() {
        stopShooter();
        stopTransfer();
    }

    @Override
    public void periodic() {
        // Periodic updates if required
    }
}
