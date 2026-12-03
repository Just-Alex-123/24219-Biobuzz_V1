package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;

@TeleOp(name = "Control Hub Temp Monitor", group = "Test")
public class temp_monitor extends OpMode {

    @Override
    public void init() {
        telemetry.addData("Status", "Initialized. Ready to monitor CPU temperature.");
        telemetry.update();
    }

    @Override
    public void loop() {
        double cpuTempC = getControlHubCpuTemperature();

        if (cpuTempC != -1.0) {
            telemetry.addData("Control Hub CPU Temp", "%.2f °C", cpuTempC);
            telemetry.addData("Control Hub CPU Temp (F)", "%.2f °F", (cpuTempC * 9.0 / 5.0) + 32.0);

            // Add a simple status warning if it runs hot
            if (cpuTempC > 80.0) {
                telemetry.addData("WARNING", "CPU is running hot! Consider shutting down to cool.");
            } else if (cpuTempC > 70.0) {
                telemetry.addData("Status", "Warm");
            } else {
                telemetry.addData("Status", "Normal");
            }
        } else {
            telemetry.addData("Control Hub CPU Temp", "Unable to read temperature");
        }

        telemetry.update();
    }

    /**
     * Reads the CPU temperature from the Android thermal zone file on the REV Control Hub.
     * @return Temperature in Celsius, or -1.0 if it fails.
     */
    private double getControlHubCpuTemperature() {
        // The standard path for thermal zones on Android-based Control Hubs
        // Usually, thermal zone 0 or 1 corresponds to the CPU/SOC thermal sensor.
        String[] thermalPaths = {
                "/sys/class/thermal/thermal_zone0/temp",
                "/sys/class/thermal/thermal_zone1/temp"
        };

        for (String path : thermalPaths) {
            File tempFile = new File(path);
            if (tempFile.exists()) {
                try (BufferedReader reader = new BufferedReader(new FileReader(tempFile))) {
                    String line = reader.readLine();
                    if (line != null) {
                        double temp = Double.parseDouble(line.trim());
                        // Android thermal values are typically in millidegrees Celsius (e.g., 55000 = 55.0 °C)
                        // Some systems report it directly in degrees, so we check the magnitude:
                        if (temp > 1000.0) {
                            temp /= 1000.0;
                        }
                        return temp;
                    }
                } catch (IOException | NumberFormatException e) {
                    // Ignore and try next path if available
                }
            }
        }
        return -1.0;
    }
}