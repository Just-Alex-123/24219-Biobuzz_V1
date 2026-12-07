package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;   // PANELS: match the import your other Panels files use
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;

/**
 * LIMELIGHT TAG VIEWER (test only, nothing moves).
 * Shows every AprilTag the Limelight sees: id, family, tx, ty.
 *
 * Controls (gamepad1):
 *   DPAD UP / DOWN = switch pipeline (0..9). The current pipeline and its type are shown.
 *
 * Use it to check:
 *   1. The tag you want (e.g. 35) shows up. If other tags show but not yours, the pipeline has an
 *      ID filter: fix it in the Limelight web page (http://limelight.local:5801).
 *   2. Pipeline type is an AprilTag / fiducial pipeline.
 *   3. Which way tx goes: hold the tag to the RIGHT of the camera. If it says "RIGHT", the camera is
 *      mounted normally -> VISION_SIGN = -1 in turret_v1. If it says "LEFT", the camera is flipped ->
 *      VISION_SIGN = +1.
 */
@Configurable
@TeleOp
public class tag_viewer extends LinearOpMode {

    public static int START_PIPELINE = 0;          // pipeline loaded at INIT
    public static double MAX_STALENESS_MS = 100;   // results older than this are marked OLD

    @Override
    public void runOpMode() {
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, "limelight");
        int pipeline = START_PIPELINE;
        limelight.pipelineSwitch(pipeline);
        limelight.setPollRateHz(100);
        limelight.start();

        boolean lastUp = false, lastDown = false;

        // Runs in INIT too, so you can look before pressing START.
        while (!isStopRequested()) {

            // ---- pipeline switching ----
            if (gamepad1.dpad_up && !lastUp && pipeline < 9) {
                pipeline++;
                limelight.pipelineSwitch(pipeline);
            }
            if (gamepad1.dpad_down && !lastDown && pipeline > 0) {
                pipeline--;
                limelight.pipelineSwitch(pipeline);
            }
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;

            // ---- Limelight status ----
            LLStatus status = limelight.getStatus();
            telemetry.addLine("DPAD UP/DOWN = change pipeline");
            telemetry.addData("pipeline asked", pipeline);
            if (status != null) {
                telemetry.addData("pipeline running", "%d (%s)", status.getPipelineIndex(), status.getPipelineType());
                telemetry.addData("LL", "fps %d  temp %.0f C", (int) status.getFps(), status.getTemp());
            } else {
                telemetry.addData("LL", "NO STATUS (check config name \"limelight\" and the USB cable)");
            }

            // ---- results ----
            LLResult result = limelight.getLatestResult();
            if (result == null) {
                telemetry.addData("result", "NONE");
            } else {
                long age = result.getStaleness();
                telemetry.addData("result age", "%d ms%s", age, age > MAX_STALENESS_MS ? "  (OLD)" : "");
                telemetry.addData("latency", "%.0f ms",
                        result.getCaptureLatency() + result.getTargetingLatency());

                List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
                if (!result.isValid() || tags == null || tags.isEmpty()) {
                    telemetry.addData("tags", "none seen");
                } else {
                    telemetry.addData("tags seen", tags.size());
                    for (LLResultTypes.FiducialResult tag : tags) {
                        double tx = tag.getTargetXDegrees();
                        String side = Math.abs(tx) < 1.0 ? "CENTER" : (tx > 0 ? "RIGHT" : "LEFT");
                        telemetry.addData("ID " + tag.getFiducialId(),
                                "%s  tx %.1f  ty %.1f  -> %s",
                                tag.getFamily(), tx, tag.getTargetYDegrees(), side);
                    }
                }
            }
            telemetry.update();
            sleep(20);
        }

        limelight.stop();
    }
}