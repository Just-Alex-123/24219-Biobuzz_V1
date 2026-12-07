package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

/**
 * Checks the AndyMark Hex Bore Encoder (am-5200) on the turret.
 *
 * Config: Expansion Hub, analog port 2, type "Analog Input", name "turretencoder".
 * Run it and turn the encoder shaft slowly one full turn by hand.
 * The voltage should sweep smoothly from 0 to about 1.056 V.
 * The max reading is sensormaxvolts in T_TurretMultiServo.
 */
@Configurable
@TeleOp(name = "T_EncoderChannelTest", group = "Test")
public class T_EncoderChannelTest extends LinearOpMode {

    private AnalogInput turretencoder;

    // Measured max from this test (2026-11-04)
    public static double sensormaxvolts = 1.056;

    @Override
    public void runOpMode() throws InterruptedException {

        turretencoder = hardwareMap.get(AnalogInput.class, "turretencoder");

        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        double minvolts = Double.MAX_VALUE;
        double maxvolts = 0;

        telemetry.addLine("Press start, then turn the encoder slowly one full turn");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {
            double volts = turretencoder.getVoltage();
            minvolts = Math.min(minvolts, volts);
            maxvolts = Math.max(maxvolts, volts);
            double rawdeg = volts / sensormaxvolts * 360.0;

            panels.addData("Encoder volts", volts);
            panels.addData("Raw deg", rawdeg);
            telemetry.addData("Encoder volts", "%.3f", volts);
            telemetry.addData("Min / Max volts", "%.3f / %.3f", minvolts, maxvolts);
            telemetry.addData("Raw deg", "%.1f", rawdeg);
            telemetry.addLine("Clockwise (label facing you) = voltage goes DOWN.");
            telemetry.addLine("Use the max volts as sensormaxvolts in T_TurretMultiServo.");
            panels.update(telemetry);
        }
    }
}
