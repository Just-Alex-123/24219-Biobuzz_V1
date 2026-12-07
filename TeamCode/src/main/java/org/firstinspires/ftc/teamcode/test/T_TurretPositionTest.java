package org.firstinspires.ftc.teamcode.test;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

/**
 * Turret test for Axon servos in POSITION (standard) mode, without the Axon programmer.
 * Only use this if the Axons are NOT set to continuous mode; otherwise use T_TurretMultiServo.
 *
 * Config for this test: Control Hub servo 1 "t1" and servo 2 "t2" as type "Servo",
 * Expansion Hub analog 2 "turretencoder" (optional).
 * Start with ONE servo. Two servos can work with the live trim, but may fight.
 */
@Configurable
@TeleOp(name = "T_TurretPositionTest", group = "Test")
public class T_TurretPositionTest extends LinearOpMode {

    private ServoImplEx t1, t2;
    private AnalogInput turretencoder;

    // ===== Settings =====
    public static boolean usetwoservos = false;      // start with false (one servo)
    public static double servorangedeg = 350.0;      // Axon full range (500-2500 us)
    public static double gearratio = 70.0 / 46.0;    // servo degrees per turret degree (check your servo gear)
    public static double mindeg = -88.0;             // turret soft limits
    public static double maxdeg = 88.0;
    public static double stepdeg = 5.0;              // dpad step
    public static double trimstep = 0.001;           // live trim step for servo 2
    public static double sensormaxvolts = 1.056;     // from T_EncoderChannelTest

    private double trim2 = 0.0;

    @Override
    public void runOpMode() throws InterruptedException {

        t1 = hardwareMap.get(ServoImplEx.class, "t1");
        t1.setPwmRange(new PwmControl.PwmRange(500, 2500));
        t1.setDirection(Servo.Direction.FORWARD);

        if (usetwoservos) {
            t2 = hardwareMap.get(ServoImplEx.class, "t2");
            t2.setPwmRange(new PwmControl.PwmRange(500, 2500));
            t2.setDirection(Servo.Direction.FORWARD); // REVERSE if mounted the other way
        }

        // Optional: AndyMark encoder to check the real turret angle
        turretencoder = hardwareMap.tryGet(AnalogInput.class, "turretencoder");

        double target = 0.0;
        boolean lastl = false, lastr = false, lastx = false, lasty = false;

        telemetry.addLine("Dpad L/R = move 5 deg, A = center");
        if (usetwoservos) telemetry.addLine("X/Y = trim servo 2 until quiet");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {
            boolean left = gamepad1.dpad_left;
            boolean right = gamepad1.dpad_right;
            boolean x = gamepad1.x;
            boolean y = gamepad1.y;

            if (left && !lastl) target -= stepdeg;
            if (right && !lastr) target += stepdeg;
            if (gamepad1.a) target = 0.0;
            if (x && !lastx) trim2 -= trimstep;
            if (y && !lasty) trim2 += trimstep;
            lastl = left;
            lastr = right;
            lastx = x;
            lasty = y;

            target = Range.clip(target, mindeg, maxdeg);

            double pos = turretdegtoposition(target);
            t1.setPosition(pos);
            if (usetwoservos) t2.setPosition(Range.clip(pos + trim2, 0.0, 1.0));

            telemetry.addData("Target turret deg", "%.1f", target);
            telemetry.addData("Servo position", "%.4f", pos);
            if (usetwoservos) telemetry.addData("Trim 2", "%.4f", trim2);
            if (turretencoder != null) {
                telemetry.addData("Encoder raw deg", "%.1f",
                        turretencoder.getVoltage() / sensormaxvolts * 360.0);
            }
            telemetry.update();
        }
    }

    /** Turret angle (0 = straight ahead) -> servo position 0..1 (0.5 = center). */
    private double turretdegtoposition(double turretdeg) {
        double servodeg = turretdeg * gearratio;
        return Range.clip(0.5 + servodeg / servorangedeg, 0.0, 1.0);
    }
}
