package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

/**
 * duckbuzz turret: 2 Axon servos in continuous (CR) mode driven by one PID loop,
 * AndyMark Hex Bore Encoder (analog) on a 36T gear meshing the 70T turret ring.
 *
 * Config:
 *   Control Hub   servo 1   Continuous Rotation Servo   "t1"
 *   Control Hub   servo 2   Continuous Rotation Servo   "t2"
 *   Expansion Hub analog 2  Analog Input                "turretencoder"
 *
 * Controls (gamepad1): dpad left/right = move 15 deg, A = center (0 deg).
 */
@Configurable
@TeleOp(name = "T_TurretMultiServo", group = "Test")
public class T_TurretMultiServo extends LinearOpMode {

    private CRServoImplEx t1, t2;
    private AnalogInput turretencoder;

    // ===== Servo direction (flip one if the two servos fight) =====
    public static boolean t1reversed = false;
    public static boolean t2reversed = false;

    // ===== Encoder =====
    public static double sensormaxvolts = 1.056;          // measured max from T_EncoderChannelTest (2026-11-04)
    public static double sensorperturret = 70.0 / 36.0;   // 36T encoder gear on 70T ring
    public static double zerooffsetdeg = 171.8;           // "Raw deg" when the turret points straight forward (2026-12-03)
    public static boolean encoderreversed = true;         // encoder mounted upside down: raw deg goes DOWN when turret turns right (2026-12-03)
    // The encoder can only tell apart 360 / 1.944 = 185.1 deg of turret travel. This is the middle of that window.
    // Hard stops measured 2026-12-04: left -89.4, right +56.1. The window is centered between them:
    // valid from (wrapcenterdeg - 92.5) to (wrapcenterdeg + 92.5) = -109.2 .. +75.9, ~20 deg spare past each stop.
    public static double wrapcenterdeg = -16.7;

    // ===== Control =====
    public static double mindeg = -84.0;                  // soft limits, never remove: left stop -89.4 + 5 deg
    public static double maxdeg = 51.0;                   // right stop +56.1 - 5 deg
    // Tuned 2026-12-04
    public static double ks = 0.14;                       // static friction: minimum push that moves the turret
    public static double kp = 0.007;
    public static double ki = 0.0;
    public static double kd = 0.001;
    public static double maxpower = 0.6;
    public static double tolerancedeg = 1.5;              // stop pushing when this close (stops kS from buzzing on target)
    public static double stepdeg = 15.0;
    public static double dfilter = 0.3;                   // 0..1 smoothing of the turret speed for D (lower = smoother)

    @Override
    public void runOpMode() throws InterruptedException {

        t1 = hardwareMap.get(CRServoImplEx.class, "t1");
        t2 = hardwareMap.get(CRServoImplEx.class, "t2");
        turretencoder = hardwareMap.get(AnalogInput.class, "turretencoder");

        // Axon CR range, 1500 us = stop
        t1.setPwmRange(new PwmControl.PwmRange(1050, 1950));
        t2.setPwmRange(new PwmControl.PwmRange(1050, 1950));

        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        double target = 0.0;
        double integral = 0.0;
        double lastangle = 0.0;
        double velocity = 0.0;                            // filtered turret speed, deg/s
        double seenmin = Double.MAX_VALUE;                // smallest / largest Turret deg seen (for finding limits)
        double seenmax = -Double.MAX_VALUE;
        boolean previousDpadLeft = false;
        boolean previousDpadRight = false;
        ElapsedTime timer = new ElapsedTime();

        // INIT: servos are not powered. Turn the turret by hand to find the real limits.
        while (!isStarted() && !isStopRequested()) {
            double angle = getturretangle();
            seenmin = Math.min(seenmin, angle);
            seenmax = Math.max(seenmax, angle);
            telemetry.addLine("Dpad L/R = move 15 deg, A = center");
            telemetry.addData("Raw deg", "%.1f", getrawdeg());
            telemetry.addData("Turret deg", "%.1f", angle);
            telemetry.addData("Seen left / right", "%.1f / %.1f", seenmin, seenmax);
            telemetry.addData("Limits in code", "%.1f / %.1f", mindeg, maxdeg);
            telemetry.update();
        }

        if (isStopRequested()) return;

        lastangle = getturretangle();
        timer.reset();

        while (opModeIsActive()) {

            // Directions can be changed live from Panels
            t1.setDirection(t1reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            t2.setDirection(t2reversed ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

            // ----- Input -----
            boolean currentDpadLeft = gamepad1.dpad_left;
            boolean currentDpadRight = gamepad1.dpad_right;
            if (currentDpadLeft && !previousDpadLeft) target -= stepdeg;
            if (currentDpadRight && !previousDpadRight) target += stepdeg;
            if (gamepad1.a) target = 0.0;
            previousDpadLeft = currentDpadLeft;
            previousDpadRight = currentDpadRight;
            target = Range.clip(target, mindeg, maxdeg);

            // ----- PID -----
            double angle = getturretangle();
            double dt = Math.max(timer.seconds(), 0.001);
            timer.reset();
            double error = target - angle;
            integral = (Math.abs(error) < 10) ? integral + error * dt : 0.0;
            // D uses the turret's own speed (not the error), so pressing start or the dpad gives no kick
            velocity += dfilter * ((angle - lastangle) / dt - velocity);
            lastangle = angle;

            double power = kp * error + ki * integral - kd * velocity;
            // kS: the minimum push needed to get the turret moving at all (friction + Axon dead zone)
            power += ks * Math.signum(error);
            if (Math.abs(error) < tolerancedeg) power = 0.0;
            power = Range.clip(power, -maxpower, maxpower);
            if (angle >= maxdeg && power > 0) power = 0.0;
            if (angle <= mindeg && power < 0) power = 0.0;

            // ----- Same power to both turret servos -----
            t1.setPower(power);
            t2.setPower(power);

            panels.addData("Turret deg", angle);
            panels.addData("Target", target);
            panels.addData("Power", power);
            panels.addData("Error", error);
            panels.addData("ks", ks);
            telemetry.addData("Encoder volts", "%.3f", turretencoder.getVoltage());
            telemetry.addData("Raw deg", "%.1f", getrawdeg());
            telemetry.addData("Turret deg", "%.1f", angle);
            telemetry.addData("Target", "%.1f", target);
            telemetry.addData("Error", "%.1f", error);
            telemetry.addData("Power", "%.2f", power);
            panels.update(telemetry);
        }

        t1.setPower(0);
        t2.setPower(0);
    }

    /** Encoder shaft angle 0..360 deg (averaged over 3 reads to reduce noise). */
    private double getrawdeg() {
        double v = 0;
        for (int i = 0; i < 3; i++) v += turretencoder.getVoltage();
        v /= 3.0;
        return v / sensormaxvolts * 360.0;
    }

    /**
     * Turret angle in degrees, 0 = straight ahead, + = right.
     * Valid from (wrapcenterdeg - 92.5) to (wrapcenterdeg + 92.5); outside that the reading jumps by 185 deg.
     */
    private double getturretangle() {
        double rel = getrawdeg() - zerooffsetdeg;
        if (encoderreversed) rel = -rel;
        double angle = rel / sensorperturret;
        double window = 360.0 / sensorperturret;          // 185.1 deg of turret per encoder turn
        while (angle > wrapcenterdeg + window / 2) angle -= window;
        while (angle <= wrapcenterdeg - window / 2) angle += window;
        return angle;
    }
}
