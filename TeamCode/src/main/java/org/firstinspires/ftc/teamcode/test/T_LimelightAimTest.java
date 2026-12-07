
package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;

@TeleOp(name = "T_LimelightAimTest", group = "Test")
public class T_LimelightAimTest extends LinearOpMode {

    private Limelight3A limelight;

    @Override
    public void runOpMode() {

        // Connect to Limelight using the Robot Configuration name
        limelight = hardwareMap.get(
                Limelight3A.class, "limelight");

        // Display telemetry more frequently
        telemetry.setMsTransmissionInterval(50);

        // Select AprilTag pipeline 0
        limelight.pipelineSwitch(0);

        // Start camera data collection
        limelight.start();

        telemetry.addLine("Limelight initialized");
        telemetry.addLine("Waiting for START...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Read the latest camera result
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {

                // Horizontal and vertical aiming errors
                double tx = result.getTx();
                double ty = result.getTy();

                // Display camera measurements
                telemetry.addData("Target", "DETECTED");
                telemetry.addData("TX (Horizontal)", "%.2f deg", tx);
                telemetry.addData("TY (Vertical)", "%.2f deg", ty);

                // Check whether the camera is centered
                if (Math.abs(tx) < 1.0) {
                    telemetry.addData("Aiming", "HORIZONTAL LOCK");
                } else {
                    telemetry.addData("Aiming", "NOT CENTERED");
                }

            } else {

                telemetry.addData("Target", "NOT DETECTED");
                telemetry.addData("Aiming", "SEARCHING");
            }

            telemetry.update();

            sleep(20);
        }
    }
}
