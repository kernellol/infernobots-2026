package org.firstinspires.ftc.teamcode;

import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

public class Constants {
    public static class Conversions {
        public static double metersToInches = 39.3701;
    }

    public static class FieldSize {
        public static double yInches = 144;
        public static double xInches = 144;
    }

    public static class OdometryWheels {
        public static double parOffsetMM = 0;
        public static double perpOffsetMM = 0;
    }

    public static class Target {
        // The 4 Hive Target Positions on the field (Blue / Red Side Hives)
        public static Pose blueHive1 = new Pose(96.73, 62.60, 0);   // Blue Main Hive
        public static Pose blueHive2 = new Pose(96.73, 81.40, 0);  // Blue Far Hive
        public static Pose redHive1 = new Pose(47.27, 62.60, 0);  // Red Main Hive
        public static Pose redHive2 = new Pose(47.27, 81.40, 0); // Red Far Hive

        // Primary Target positions for Blue and Red field sides
        public static Pose blueTarget = blueHive1;
        public static Pose redTarget = redHive1;

        /**
         * Dynamically selects the active Hive target based on Alliance and robot's Y position
         * (checking if the robot is aligned with the upper Hive 2 vs lower Hive 1 target).
         *
         * @param robotPose Current pose of the robot
         * @param alliance  Current Alliance (BLUE vs RED)
         * @return Selected Hive Pose
         */
        public static Pose getTargetForPose(Pose robotPose, MyRobot.Alliance alliance) {
            if (robotPose == null) return (alliance == MyRobot.Alliance.BLUE) ? blueHive1 : redHive1;

            boolean isUpperField = robotPose.getY() > 72.0;

            if (alliance == MyRobot.Alliance.BLUE) {
                return isUpperField ? blueHive2 : blueHive1;
            } else {
                return isUpperField ? redHive2 : redHive1;
            }
        }

        public static Pose getTargetForPose(Pose robotPose) {
            return getTargetForPose(robotPose, MyRobot.Alliance.BLUE);
        }
    }

    public static class Shooter {
        // Intermaps for distance from AprilTag -> shooting speed and distance from AprilTag -> time of flight
        public static Intermap distanceFromTagToSpeed = new Intermap(
                new Intermap.KeyValuePair(48.0, 1400.0)
        );
        public static Intermap distanceFromTagToTimeOfFlight = new Intermap();

        // PIDF coefficients for velocity-controlled shooter flywheel
        public static PIDFCoefficients pidfCoefficients = new PIDFCoefficients(10.0, 2, 0.1, 10);

        // Fallback values if Intermaps are unpopulated
        public static double defaultSpeed = 2200.0; // ticks/sec
        public static double defaultTimeOfFlight = 0.5; // seconds
    }
}
