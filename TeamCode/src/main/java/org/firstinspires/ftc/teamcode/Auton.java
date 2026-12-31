package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandBase;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.MathFunctions;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.commandGroups.PointAndShootIfSeesTagCommand;
import org.firstinspires.ftc.teamcode.commands.IntakeCommand;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Modular FTC Autonomous Framework for Biobuzz.
 * 
 * Features:
 * 1. Pose Tracking: Track current estimated robot position directly via Pose object.
 * 2. Path Storage: HashMap storing preset waypoints mapped to alliance start positions ("RED_LEFT", "BLUE_RIGHT", "BLUE_SOLO", etc.).
 * 3. Trust Partner Toggle: Configures shared partner pathing vs solo full autonomous pathing.
 * 4. Command Scheduler Integration: Uses FTCLib Commands and CommandGroups for autonomous execution.
 * 5. Limelight Vision & Fused Pose Integration: Blends Limelight vision and PedroPathing odometry based on confidence weighting.
 * 6. Next Waypoint Telemetry: Real-time telemetry tracking of the next active target waypoint.
 */
@Configurable
@Autonomous(name = "Biobuzz Main Auton", group = "Main")
public class Auton extends LinearOpMode {

    // =========================================================================
    // 1. ALLIANCE & STARTING LOCATION & PARTNER TRUST SELECTION
    // =========================================================================
    public enum StartLocation {
        LEFT, RIGHT
    }

    public static MyRobot.Alliance alliance = MyRobot.Alliance.BLUE;
    public static StartLocation startLocation = StartLocation.LEFT;
    public static boolean trustPartner = true; // Toggle: true = shared auton, false = solo full auton

    // How long each shooting step lasts before driving on. PointAndShootIfSeesTagCommand never finishes
    // by itself, so without this limit auton stays at the first shooting spot forever.
    public static long shootTimeoutMs = 4000;

    // Intake power while driving / shooting, and while picking up balls in the garden
    public static double intakeIdlePower = 0.3;
    public static double intakePickupPower = 1.0;
    public static long pickupPauseMs = 500; // wait at the garden wall so the last ball gets in
    private double intakePower = intakeIdlePower;

    // Static pose storage for hand-off to TeleOp
    public static Pose savedAutonEndPose = new Pose(0, 0, 0);
    public static MyRobot.Alliance savedAlliance = MyRobot.Alliance.BLUE;

    // Track active next waypoint for live telemetry
    public static Pose nextWaypoint = null;

    // =========================================================================
    // 2. POSITION & PATH STORAGE PLACEHOLDERS
    // =========================================================================
    private Pose currentPose = new Pose(0, 0, 0);

    // Default landmark poses (in field-centric inches and radians)
    private final Pose START_POSE_LEFT = new Pose(8.5, 132, 0.0);
    private final Pose START_POSE_RIGHT = new Pose(8.5, 12, 0.0); // front points straight out from the wall

    // Structural Collection storing preset movement paths mapped to starting keys ("RED_LEFT", "BLUE_RIGHT", "BLUE_SOLO", etc.)
    private final Map<String, List<Pose>> pathStorage = new HashMap<>();
    private final List<Path> generatedPedroPaths = new ArrayList<>();

    // =========================================================================
    // 3. STATE MACHINE DEFINITION
    // =========================================================================
    public enum AutonState {
        INIT,
        START_PATH,
        EXECUTING_PATH,
        MECHANISM_ACTION,
        PARK,
        COMPLETED
    }

    private AutonState currentState = AutonState.INIT;

    // Robot & Subsystem References
    private MyRobot robotContext;
    private Follower follower;
    private LimelightLocalizer limelightLocalizer;

    @Override
    public void runOpMode() {
        // Initialize MyRobot Context
        robotContext = new MyRobot(
                hardwareMap,
                telemetry,
                gamepad1,
                gamepad2
        );
        robotContext.setAlliance(alliance);

        follower = MyRobot.follower;
        nextWaypoint = null;
        intakePower = intakeIdlePower;

        // Register Subsystems with FTCLib CommandScheduler
        CommandScheduler.getInstance().reset();
        CommandScheduler.getInstance().registerSubsystem(
                robotContext.driveSubsystem,
                robotContext.shooterSubsystem,
                robotContext.intakeSubsystem
        );

        // Initialize Limelight Vision Camera
        try {
            Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelightLocalizer = new LimelightLocalizer(limelight);
            limelightLocalizer.setPipeline(0);
            limelightLocalizer.start();
        } catch (Exception e) {
            limelightLocalizer = null;
        }

        // Populate preset path waypoints in pathStorage HashMap
        loadAutonPaths();

        // ---------------------------------------------------------------------
        // INIT LOOP: Gamepad Alliance, Starting Location, Partner Trust & Vision Check
        // ---------------------------------------------------------------------
        while (opModeInInit()) {
            if (gamepad2.left_bumper) {
                alliance = MyRobot.Alliance.BLUE;
            } else if (gamepad2.right_bumper) {
                alliance = MyRobot.Alliance.RED;
            }

            if (gamepad2.dpad_left) {
                startLocation = StartLocation.LEFT;
            } else if (gamepad2.dpad_right) {
                startLocation = StartLocation.RIGHT;
            }

            // Gamepad2 tri / circ toggles partner trust (tri = Trust / Shared, circ = No Trust / Solo)
            if (gamepad2.triangle) {
                trustPartner = true;
            } else if (gamepad2.circle) {
                trustPartner = false;
            }

            robotContext.setAlliance(alliance);

            telemetry.addLine("=== BIOBUZZ AUTONOMOUS FRAMEWORK ===");
            telemetry.addData("Selected Alliance", alliance.name());
            telemetry.addData("Selected Start Location", startLocation.name());
            telemetry.addData("Trust Alliance Partner (tri/circ)", trustPartner ? "YES (Shared)" : "NO (Solo Full Auton)");
            telemetry.addData("Active Path Key", getAlliancePathKey());

            List<Pose> activeWaypoints = pathStorage.get(getAlliancePathKey());
            if (activeWaypoints != null && !activeWaypoints.isEmpty()) {
                Pose firstWp = activeWaypoints.get(0);
                telemetry.addData("Next Waypoint (Init)", "X: %.1f, Y: %.1f, H: %.1f deg",
                        firstWp.getX(), firstWp.getY(), Math.toDegrees(firstWp.getHeading()));
            }

            if (limelightLocalizer != null) {
                Pose llPose = limelightLocalizer.getCorrectedPoseInInches();
                if (llPose != null) {
                    telemetry.addData("Limelight Vision Pose", "X: %.1f, Y: %.1f, H: %.1f deg",
                            llPose.getX(), llPose.getY(), Math.toDegrees(llPose.getHeading()));
                    telemetry.addData("Limelight Confidence", "%.2f", limelightLocalizer.getConfidence());
                } else {
                    telemetry.addData("Limelight Vision Pose", "No target detected");
                }
            } else {
                telemetry.addData("Limelight Status", "Not configured / unavailable");
            }
            telemetry.update();
        }

        // Configure starting pose based on alliance choice and trust mode
        Pose baseStart = startsLeft() ? START_POSE_LEFT : START_POSE_RIGHT;
        Pose startingPose = mirrorForAlliance(baseStart.getX(), baseStart.getY(), baseStart.getHeading());

        if (follower != null) {
            follower.setStartingPose(startingPose);
        }

        currentPose = startingPose;

        // Build PedroPathing path objects from pathStorage waypoints
        buildPedroPathsFromStorage();

        // Build FTCLib Command Sequence
        Command mainCommand = buildMainCommand(robotContext, follower, generatedPedroPaths);

        currentState = AutonState.START_PATH;

        waitForStart();

        // Schedule FTCLib Autonomous Command Sequence
        if (mainCommand != null) {
            CommandScheduler.getInstance().schedule(mainCommand);
        }

        // ---------------------------------------------------------------------
        // MAIN AUTONOMOUS EXECUTION LOOP
        // ---------------------------------------------------------------------
        while (opModeIsActive() && !isStopRequested()) {
            // Run FTCLib Command Scheduler. This also calls follower.update() once per loop,
            // through DriveSubsystem.periodic(), so don't call it again here.
            CommandScheduler.getInstance().run();

            if (follower != null) {
                currentPose = follower.getPose();
            }

            // Save ending pose continuously for seamless TeleOp hand-off
            savedAutonEndPose = currentPose;
            savedAlliance = alliance;

            // Execute State Machine
            runStateMachine();

            // Telemetry Status
            telemetry.addData("Auton State", currentState);
            telemetry.addData("Robot Fused X", currentPose.getX());
            telemetry.addData("Robot Fused Y", currentPose.getY());
            telemetry.addData("Robot Heading (deg)", Math.toDegrees(currentPose.getHeading()));

            if (nextWaypoint != null) {
                telemetry.addData("Next Waypoint", "X: %.1f, Y: %.1f, H: %.1f deg",
                        nextWaypoint.getX(), nextWaypoint.getY(), Math.toDegrees(nextWaypoint.getHeading()));
            } else {
                telemetry.addData("Next Waypoint", "None / Finished");
            }

            if (limelightLocalizer != null) {
                telemetry.addData("AprilTag Sees Target", limelightLocalizer.seesAprilTag());
                telemetry.addData("Limelight Confidence", limelightLocalizer.getConfidence());
            }

            telemetry.update();
        }

        // Clean up Limelight stream on opmode exit
        if (limelightLocalizer != null) {
            try {
                limelightLocalizer.stop();
            } catch (Exception ignored) {}
        }
    }

    // =========================================================================
    // 4. PATH STORAGE & MODULAR VECTOR / COORDINATE METHODS
    // =========================================================================

    /**
     * Loads preset path coordinates inside the pathStorage HashMap.
     */
    private void loadAutonPaths() {
        pathStorage.clear();

        // Path for "BLUE_LEFT" (Shared partner)
        List<Pose> leftWaypoints = new ArrayList<>();
        leftWaypoints.add(new Pose(9.5, 96, 0)); // 0: do nothing

        // Path for "BLUE_RIGHT" (Shared partner)
        List<Pose> rightWaypoints = new ArrayList<>();
        rightWaypoints.add(new Pose(47.27, 12, 0.5 * Math.PI)); // 0: straight out, turn 90 left, lined up with hive (x = 47.27)
        rightWaypoints.add(new Pose(14, 32, 1.5 * Math.PI));  // 1: line up with garden, intake (front) facing it
        rightWaypoints.add(new Pose(10, 9.5, 1.5 * Math.PI)); // 2: drive forward into the balls
        rightWaypoints.add(new Pose(47.27, 14, 0.5 * Math.PI)); // 3: shoot when sees tags

        // Path for Solo Full Auton. Starts at the RIGHT end of the wall.
        // Shoot -> garden -> around the hive -> shoot from the other side -> park.
        // A hive tip raises the opposite cell, so the second shot is from the opposite side.
        List<Pose> soloWaypoints = new ArrayList<>();
        soloWaypoints.add(new Pose(47.27, 12, 0.5 * Math.PI));  // 0: first shooting spot
        soloWaypoints.add(new Pose(14, 32, 1.5 * Math.PI));     // 1: line up with garden, intake (front) facing it
        soloWaypoints.add(new Pose(10, 9.5, 1.5 * Math.PI));    // 2: drive forward into the balls
        soloWaypoints.add(new Pose(28, 36, 1.5 * Math.PI));     // 3: back out, clear of the wall flower
        soloWaypoints.add(new Pose(28, 116, 1.5 * Math.PI));    // 4: drive past the hive
        soloWaypoints.add(new Pose(47.27, 127, 1.5 * Math.PI)); // 5: second shooting spot (flower behind it at y 138)
        soloWaypoints.add(new Pose(14, 108, 1.5 * Math.PI));    // 6: park, partly in the loading zone

        // Store paths in map for Blue and Red alliances
        pathStorage.put("BLUE_LEFT", mirrorForAlliance(leftWaypoints, MyRobot.Alliance.BLUE));
        pathStorage.put("BLUE_RIGHT", mirrorForAlliance(rightWaypoints, MyRobot.Alliance.BLUE));
        pathStorage.put("RED_LEFT", mirrorForAlliance(leftWaypoints, MyRobot.Alliance.RED));
        pathStorage.put("RED_RIGHT", mirrorForAlliance(rightWaypoints, MyRobot.Alliance.RED));

        pathStorage.put("BLUE_SOLO", mirrorForAlliance(soloWaypoints, MyRobot.Alliance.BLUE));
        pathStorage.put("RED_SOLO", mirrorForAlliance(soloWaypoints, MyRobot.Alliance.RED));
    }

    /**
     * Only the shared LEFT route starts at the left end of the wall. RIGHT and Solo start at the right end.
     */
    private boolean startsLeft() {
        return trustPartner && startLocation == StartLocation.LEFT;
    }

    /**
     * Helper method returning the current path key string ("BLUE_LEFT", "RED_SOLO", etc.).
     */
    public String getAlliancePathKey() {
        if (!trustPartner) {
            return alliance.name() + "_SOLO";
        }
        return alliance.name() + "_" + startLocation.name();
    }

    /**
     * Drives the robot directly to a target coordinate vector.
     */
    public void driveToPose(double targetX, double targetY, double targetHeading) {
        if (follower != null) {
            Pose target = new Pose(targetX, targetY, targetHeading);
            Path p = new Path(new BezierLine(currentPose, target));
            follower.followPath(p);
        }
    }

    /**
     * Poses are written for RED. For BLUE, rotates them 180 degrees around the field center
     * (X -> 144 - X, Y -> 144 - Y, Heading -> Heading + PI). The Biobuzz field is rotated, not
     * flipped: the red and blue gardens are in opposite corners.
     */
    public Pose mirrorForAlliance(double x, double y, double heading) {
        if (alliance == MyRobot.Alliance.RED) {
            return new Pose(x, y, heading);
        } else {
            return new Pose(144.0 - x, 144.0 - y, heading + Math.PI);
        }
    }

    public Pose mirrorForAlliance(double x, double y, double heading, MyRobot.Alliance alliance) {
        if (alliance == MyRobot.Alliance.RED) {
            return new Pose(x, y, heading);
        } else {
            return new Pose(144.0 - x, 144.0 - y, heading + Math.PI);
        }
    }

    public Pose mirrorForAlliance(Pose p, MyRobot.Alliance alliance) {
        if (alliance == MyRobot.Alliance.RED) {
            return p;
        } else {
            return new Pose(144.0 - p.getX(), 144.0 - p.getY(), p.getHeading() + Math.PI);
        }
    }

    public List<Pose> mirrorForAlliance(List<Pose> unmirrored, MyRobot.Alliance alliance) {
        if (alliance == MyRobot.Alliance.RED) {
            return unmirrored;
        } else {
            List<Pose> mirrored = new ArrayList<>();
            for (Pose p : unmirrored) {
                mirrored.add(mirrorForAlliance(p, alliance));
            }
            return mirrored;
        }
    }

    /**
     * Converts waypoints stored in pathStorage for the active path key into PedroPathing Path objects.
     */
    private void buildPedroPathsFromStorage() {
        generatedPedroPaths.clear();
        String activeKey = getAlliancePathKey();
        List<Pose> waypoints = pathStorage.get(activeKey);

        if (waypoints == null || waypoints.isEmpty()) return;

        Pose lastPose = startsLeft() ?
                mirrorForAlliance(START_POSE_LEFT.getX(), START_POSE_LEFT.getY(), START_POSE_LEFT.getHeading()) :
                mirrorForAlliance(START_POSE_RIGHT.getX(), START_POSE_RIGHT.getY(), START_POSE_RIGHT.getHeading());

        for (Pose targetPose : waypoints) {
            Path path = new Path(new BezierLine(lastPose, targetPose));
            // Drive straight first, then turn between 40% and 85% of the way, so the corners clear the walls.
            final double startHeading = lastPose.getHeading();
            final double turn = targetPose.getHeading() - startHeading;
            path.setHeadingInterpolation(point -> MathFunctions.normalizeAngle(
                    startHeading + turn * Math.max(0.0, Math.min(1.0, (point.tValue - 0.4) / 0.45))));
            generatedPedroPaths.add(path);
            lastPose = targetPose;
        }
    }

    // =========================================================================
    // 5. FTCLIB COMMAND SEQUENCE BUILDER & STATE MACHINE INTEGRATION
    // =========================================================================

    @NonNull
    private Command buildMainCommand(MyRobot robotContext, Follower follower, List<Path> pedroPaths) {
        if (pedroPaths.isEmpty()) return new WaitCommand(20000);

        if (!trustPartner) {
            return new ParallelCommandGroup(
                    new SequentialCommandGroup(
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(0)),
                            new PointAndShootIfSeesTagCommand(robotContext.shooterSubsystem, robotContext.driveSubsystem, limelightLocalizer, robotContext.getAlliance()).withTimeout(shootTimeoutMs),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(1)),
                            new InstantCommand(() -> intakePower = intakePickupPower),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(2)),
                            new WaitCommand(pickupPauseMs),
                            new InstantCommand(() -> intakePower = intakeIdlePower),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(3)),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(4)),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(5)),
                            new PointAndShootIfSeesTagCommand(robotContext.shooterSubsystem, robotContext.driveSubsystem, limelightLocalizer, robotContext.getAlliance()).withTimeout(shootTimeoutMs),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(6))
                    ),
                    new IntakeCommand(robotContext.intakeSubsystem, () -> intakePower)
            );
        } else if (startLocation == StartLocation.LEFT) {
            // Shared Left
            return new ParallelCommandGroup(
                    new SequentialCommandGroup(
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(0))
                    ),
                    new IntakeCommand(robotContext.intakeSubsystem, () -> intakePower)
            );
        } else {
            // Shared Right
            return new ParallelCommandGroup(
                    new SequentialCommandGroup(
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(0)),
                            new PointAndShootIfSeesTagCommand(robotContext.shooterSubsystem, robotContext.driveSubsystem, limelightLocalizer, robotContext.getAlliance()).withTimeout(shootTimeoutMs),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(1)),
                            new InstantCommand(() -> intakePower = intakePickupPower),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(2)),
                            new WaitCommand(pickupPauseMs),
                            new InstantCommand(() -> intakePower = intakeIdlePower),
                            new FollowPathCommand(robotContext.driveSubsystem, follower, pedroPaths.get(3)),
                            new PointAndShootIfSeesTagCommand(robotContext.shooterSubsystem, robotContext.driveSubsystem, limelightLocalizer, robotContext.getAlliance()).withTimeout(shootTimeoutMs)
                    ),
                    new IntakeCommand(robotContext.intakeSubsystem, () -> intakePower)
            );
        }
    }

    /**
     * Switch-case state machine dynamically handling high-level autonomous phases.
     */
    private void runStateMachine() {
        switch (currentState) {
            case INIT:
                // Waiting for start
                break;

            case START_PATH:
                currentState = AutonState.EXECUTING_PATH;
                break;

            case EXECUTING_PATH:
                if (follower != null && !follower.isBusy()) {
                    currentState = AutonState.MECHANISM_ACTION;
                }
                break;

            case MECHANISM_ACTION:
                // TODO: Perform mechanism actions (Shooter, Intake, Transfer)
                currentState = AutonState.PARK;
                break;

            case PARK:
                // Finished
                currentState = AutonState.COMPLETED;
                break;

            case COMPLETED:
                break;
        }
    }

    // =========================================================================
    // 6. FTCLIB FOLLOW PATH COMMAND
    // =========================================================================
    private static class FollowPathCommand extends CommandBase {
        private final Follower follower;
        private final Path path;

        public FollowPathCommand(DriveSubsystem driveSubsystem, Follower follower, Path path) {
            this.follower = follower;
            this.path = path;
            if (driveSubsystem != null) {
                addRequirements(driveSubsystem);
            }
        }

        @Override
        public void initialize() {
            if (follower != null && path != null) {
                nextWaypoint = path.getLastControlPoint();
                follower.followPath(path);
            }
        }

        @Override
        public boolean isFinished() {
            return follower == null || !follower.isBusy();
        }
    }
}
