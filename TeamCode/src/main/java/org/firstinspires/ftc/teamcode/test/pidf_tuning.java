package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Configurable
@TeleOp
public class pidf_tuning extends LinearOpMode {

    // Panels configurables - editable live from the Panels web page
    public static double P = 1.6;
    public static double I = 0;
    public static double D = 0.0;
    public static double F = 16; // starting guess
    public static double TARGET_VELOCITY = 1500.0; // ticks per second

    private DcMotorEx pfw;
    private TelemetryManager panels;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize hardware
        pfw = hardwareMap.get(DcMotorEx.class, "nfw");
        pfw.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        pfw.setDirection(DcMotorEx.Direction.FORWARD); // Change to REVERSE if needed

        // Initialize Panels telemetry
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        panels.addData("Status", "Waiting for Start");
        panels.update(telemetry); // sends to both Panels and the Driver Station

        waitForStart();

        while (opModeIsActive()) {
            // Apply the PIDF values live
            pfw.setVelocityPIDFCoefficients(P, I, D, F);

            // Hold left bumper to run the flywheel
            double target = gamepad1.left_bumper ? TARGET_VELOCITY : 0.0;
            if (gamepad1.left_bumper) {
                pfw.setVelocity(TARGET_VELOCITY);
            } else {
                pfw.setPower(0.0);
            }

            // Send data to Panels for graphing
            double currentVelocity = pfw.getVelocity();
            panels.addData("Target Velocity", target);
            panels.addData("Current Velocity", currentVelocity);
            panels.addData("Error", target - currentVelocity);
            panels.addData("Motor Power", pfw.getPower());
            panels.addData("P", P);
            panels.addData("I", I);
            panels.addData("D", D);
            panels.addData("F", F);
            panels.addData("Applied PIDF",
                    pfw.getPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER).toString());
            panels.update(telemetry);
        }
    }
}