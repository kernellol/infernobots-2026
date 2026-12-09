package org.firstinspires.ftc.teamcode;

import com.jumpypants.murphy.util.RobotContext;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/**
 * MyRobot class that extends RobotContext to include robot-specific subsystems and Alliance configuration.
 */
public class MyRobot extends RobotContext {

    public enum Alliance {
        RED, BLUE
    }

    public static Follower follower = null;

    private Alliance alliance = Alliance.BLUE;

    public final HardwareMap HARDWARE_MAP;
    public final DriveSubsystem driveSubsystem;
    public final ShooterSubsystem shooterSubsystem;
    public final IntakeSubsystem intakeSubsystem;

    /**
     * Creates a new RobotContext with the specified hardware map, telemetry and gamepad references.
     * All parameters are required and cannot be null.
     *
     * @param hardwareMap the hardware map for accessing hardware components
     * @param telemetry   the telemetry instance for driver station communication
     * @param gamepad1    the primary gamepad controller
     * @param gamepad2    the secondary gamepad controller
     */
    public MyRobot(HardwareMap hardwareMap, Telemetry telemetry, Gamepad gamepad1, Gamepad gamepad2) {
        super(telemetry, gamepad1, gamepad2);
        this.HARDWARE_MAP = hardwareMap;
        this.driveSubsystem = new DriveSubsystem(hardwareMap);
        this.shooterSubsystem = new ShooterSubsystem(hardwareMap);
        this.intakeSubsystem = new IntakeSubsystem(hardwareMap);
        follower = driveSubsystem.getFollower();
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }
}
