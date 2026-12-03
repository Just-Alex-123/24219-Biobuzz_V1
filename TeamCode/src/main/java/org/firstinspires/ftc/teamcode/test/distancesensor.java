package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp
public class distancesensor extends LinearOpMode {

    private DistanceSensor ds;

    @Override
    public void runOpMode() throws InterruptedException {
        // Initialize the distance sensor using the hardware map name "ds"
        ds = hardwareMap.get(DistanceSensor.class, "ds");

        telemetry.addData("Status", "Initialized. Waiting for start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Read distance in millimeters
            double distanceMm = ds.getDistance(DistanceUnit.MM);
//85 mm
            // Display telemetry on the Driver Station
            telemetry.addData("Distance (mm)", "%.2f mm", distanceMm);
            telemetry.update();
        }

    }
}