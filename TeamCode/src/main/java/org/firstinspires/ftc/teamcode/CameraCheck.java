package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Camera Check: shows what the robot is getting from the Limelight. Does not use any motors.
 * Gamepad 1: D-pad left = pipeline 0 (TeleOp), D-pad right = pipeline 1 (auton shooting).
 */
@TeleOp(name = "Camera Check", group = "Test")
public class CameraCheck extends LinearOpMode {
    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        int requested = 1; // auton shoots with pipeline 1, so check that one first
        limelight.pipelineSwitch(requested);
        limelight.start();

        telemetry.addLine("Press start. D-pad left = pipeline 0, right = pipeline 1");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.dpad_left && requested != 0) {
                requested = 0;
                limelight.pipelineSwitch(requested);
            } else if (gamepad1.dpad_right && requested != 1) {
                requested = 1;
                limelight.pipelineSwitch(requested);
            }

            LLStatus status = limelight.getStatus();
            LLResult result = limelight.getLatestResult();
            boolean valid = result != null && result.isValid();

            StringBuilder ids = new StringBuilder();
            if (valid && result.getFiducialResults() != null) {
                for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                    ids.append(tag.getFiducialId()).append(" ");
                }
            }

            telemetry.addData("Camera FPS (0 = not connected)", (int) status.getFps());
            telemetry.addData("Pipeline asked for", requested);
            telemetry.addData("Pipeline running", "%d, type: %s", status.getPipelineIndex(), status.getPipelineType());
            telemetry.addData("Camera sees a target", valid);
            telemetry.addData("Camera results exist", result != null);
            telemetry.addData("Camera Data", result);
            telemetry.addData("AprilTag IDs", ids.length() == 0 ? "none" : ids.toString());
            telemetry.update();
        }
        limelight.stop();
    }
}
