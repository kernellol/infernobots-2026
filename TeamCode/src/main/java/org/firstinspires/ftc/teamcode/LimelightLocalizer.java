package org.firstinspires.ftc.teamcode;

import com.pedropathing.ftc.FTCCoordinates;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

public class LimelightLocalizer {
    private final Limelight3A limelight;
    private int currentPipeline = 0;

    public LimelightLocalizer(Limelight3A limelight) {
        this.limelight = limelight;
    }

    public void start() {
        if (limelight != null) {
            this.limelight.start();
        }
    }

    public void stop() {
        if (limelight != null) {
            this.limelight.stop();
        }
    }

    public void setPipeline(int pipeline) {
        this.currentPipeline = pipeline;
        if (limelight != null) {
            this.limelight.pipelineSwitch(pipeline);
        }
    }

    /**
     * Switches Limelight to Pipeline 1 for target aiming and shooting.
     */
    public void switchToShootingPipeline() {
        setPipeline(1);
    }

    /**
     * Switches Limelight back to Pipeline 0 for static wall field localization.
     */
    public void switchToLocalizationPipeline() {
        setPipeline(0);
    }

    public int getCurrentPipeline() {
        return currentPipeline;
    }

    public Pose3D getLimelightPose() {
        if (limelight == null) return null;
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            return result.getBotpose();
        }
        return null;
    }

    /**
     * Returns 3D pose of the robot relative to the detected target itself (Target-Space).
     * This remains 100% accurate for aiming & distance even if the target moves on the field.
     */
    public Pose3D getTargetSpacePose() {
        if (limelight == null) return null;
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty()) {
            return result.getFiducialResults().get(0).getRobotPoseTargetSpace();
        }
        return null;
    }

    /**
     * Calculates direct distance to the detected target in inches using Target-Space coordinates.
     */
    public double getTargetDistanceInches() {
        Pose3D targetSpace = getTargetSpacePose();
        if (targetSpace == null) return 0.0;
        double dx = targetSpace.getPosition().x * Constants.Conversions.metersToInches;
        double dz = targetSpace.getPosition().z * Constants.Conversions.metersToInches;
        return Math.hypot(dx, dz);
    }

    /**
     * Calculates direct distance to the detected AprilTag in inches.
     */
    public double getDistanceFromTagInches() {
        return getTargetDistanceInches();
    }

    public double getDistanceFromTag() {
        return getDistanceFromTagInches();
    }

    /**
     * Returns horizontal offset angle (tx) in degrees to the target center.
     */
    public double getTx() {
        if (limelight == null) return 0.0;
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid()) ? result.getTx() : 0.0;
    }

    /**
     * Returns vertical offset angle (ty) in degrees to the target center.
     */
    public double getTy() {
        if (limelight == null) return 0.0;
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid()) ? result.getTy() : 0.0;
    }

    /**
     * Checks if Limelight currently detects a valid AprilTag.
     */
    public boolean seesAprilTag() {
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid() && result.getFiducialResults() != null && !result.getFiducialResults().isEmpty();
    }

    /**
     * Checks if an AprilTag is detected AND its horizontal offset angle (tx) is within a specified angular tolerance of screen center.
     *
     * @param maxTxDegrees Maximum allowed horizontal angular offset from center in degrees (e.g. 5.0).
     * @return true if an AprilTag is seen and |tx| <= maxTxDegrees.
     */
    public boolean isTagCenteredHorizontally(double maxTxDegrees) {
        if (!seesAprilTag()) return false;
        return Math.abs(getTx()) <= maxTxDegrees;
    }

    public boolean isTagCenteredHorizontally() {
        return isTagCenteredHorizontally(5.0);
    }

    /**
     * Checks if any visible AprilTag matches a known static wall tag ID (to avoid movable tag corruption).
     */
    public boolean seesStaticWallTag(int... staticTagIds) {
        if (limelight == null) return false;
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            for (LLResultTypes.FiducialResult fr : result.getFiducialResults()) {
                int id = fr.getFiducialId();
                for (int staticId : staticTagIds) {
                    if (id == staticId) return true;
                }
            }
        }
        return false;
    }

    /**
     * Returns the count of AprilTags currently detected by Limelight.
     */
    public int getAprilTagCount() {
        if (limelight == null) return 0;
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid() && result.getFiducialResults() != null) {
            return result.getFiducialResults().size();
        }
        return 0;
    }

    /**
     * Calculates confidence level in Limelight pose based on AprilTag count.
     * When currentPipeline == 1 (shooting), confidence is 0.0 so fused pose relies exclusively on odometry.
     * 0 tags -> 0.0 confidence
     * 1 tag  -> 0.6 confidence
     * 2+ tags -> 0.95 confidence
     */
    public double getConfidence() {
        if (currentPipeline == 1) {
            return 0.0;
        }
        int tagCount = getAprilTagCount();
        if (tagCount == 0) {
            return 0.0;
        } else if (tagCount == 1) {
            return 0.6;
        } else {
            return 0.95;
        }
    }

    public void telemetrizeLimelightPose(Telemetry telemetry) {
        LLResult result = (limelight != null) ? limelight.getLatestResult() : null;

        if (result != null && result.isValid() && telemetry != null) {
            Pose3D botpose = result.getBotpose();
            telemetry.addData("Botpose", botpose.toString());
            telemetry.addData("Target Distance", "%.2f in", getTargetDistanceInches());
            telemetry.addData("Tx (deg)", "%.2f", getTx());
            telemetry.addData("Active Pipeline", currentPipeline);
            telemetry.addData("AprilTags Count", getAprilTagCount());
            telemetry.addData("Limelight Confidence", "%.2f", getConfidence());
        }
    }

    public void telemetrizeLimelightPose() {
        telemetrizeLimelightPose(org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry);
    }

    public Pose getCorrectedPoseInInches() {
        Pose3D llOutput = getLimelightPose();

        if (llOutput == null) return null;

        Pose limelightPose = new Pose(
                llOutput.getPosition().x * Constants.Conversions.metersToInches,
                llOutput.getPosition().y * Constants.Conversions.metersToInches,
                llOutput.getOrientation().getYaw(AngleUnit.RADIANS),
                FTCCoordinates.INSTANCE
        );

        double heading = limelightPose.getHeading();
        heading -= Math.PI / 2;
        heading = heading < 0 ? heading + Math.PI * 2 : heading;

        double x = limelightPose.getY() + Constants.FieldSize.yInches / 2;
        double y = -limelightPose.getX() + Constants.FieldSize.xInches / 2;

        return new Pose(x, y, heading);
    }

    /**
     * Interpolates between odometry pose and Limelight vision pose weighted by Limelight confidence.
     * When currentPipeline == 1 (shooting), returns odometry pose exclusively.
     */
    public Pose getFusedPose(Pose odoPose, double confidence) {
        if (currentPipeline == 1) {
            return odoPose;
        }
        Pose llPose = getCorrectedPoseInInches();

        if (llPose == null || confidence <= 0.0) {
            return odoPose;
        }
        if (odoPose == null) {
            return llPose;
        }

        double fusedX = odoPose.getX() * (1.0 - confidence) + llPose.getX() * confidence;
        double fusedY = odoPose.getY() * (1.0 - confidence) + llPose.getY() * confidence;
        double fusedHeading = interpolateAngle(odoPose.getHeading(), llPose.getHeading(), confidence);

        return new Pose(fusedX, fusedY, fusedHeading);
    }

    public Pose getFusedPose(Pose odoPose) {
        return getFusedPose(odoPose, getConfidence());
    }

    private double interpolateAngle(double a1, double a2, double weight) {
        double diff = a2 - a1;
        while (diff > Math.PI) diff -= 2 * Math.PI;
        while (diff < -Math.PI) diff += 2 * Math.PI;
        return a1 + diff * weight;
    }
}
