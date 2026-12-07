package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
@TeleOp
public class blue_teleop extends LinearOpMode {

    // =====================================================================
    // TARGET & GOAL SWITCHING CONFIG (Y = 70 Threshold - Blue Side Preserved)
    // =====================================================================
    public static double Y_SWITCH_THRESHOLD = 70.0;
    public static double TARGET_X_LOW = 70.75 + 14;
    public static double TARGET_Y_LOW = 70.75 - 14;
    public static double TARGET_Y_HIGH = 70.75 + 14;
    public static double TARGET_X_HIGH = 70.75 + 14;

    // Limelight Settings & Oscillation Smoothing (Blue Tag 40, Pipeline 1 Preserved)
    public static String LIMELIGHT_NAME = "limelight";
    public static int TARGET_TAG_ID = 40;
    public static int PIPELINE_INDEX = 1;
    public static double LL_TX_SIGN = 1.0;
    public static double VISION_POWER_SCALE = 0.45; // Scales down Limelight power to prevent overshoot
    public static double VISION_HOLD_TIME = 0.35;   // Seconds to hold vision mode if tag flickers out of view

    // Turret Geometry & Limits
    public static double TURRET_MOUNT_X = -2.5;
    public static double TURRET_MOUNT_Y = 0.0;
    public static double MIN_ANGLE_DEG = -233;
    public static double MAX_ANGLE_DEG = 26;
    public static double SOFT_LIMIT_MARGIN_DEG = 8.0;
    public static double INIT_LIMIT_SLACK_DEG = 15.0;

    // Turret Encoder Settings
    public static double ENCODER_REVS_PER_TURRET_REV = 1.94;
    public static double ENCODER_MIN_VOLTS = 0.0;
    public static double ENCODER_MAX_VOLTS = 1.04;
    public static double ENC_ZERO_DEG = 163;
    public static double ENC_SIGN = 1.0;
    public static double INIT_HINT_DEG = 0.0;
    public static double MAX_ENC_STEP_DEG = 90.0;
    public static int GLITCH_ACCEPT_COUNT = 3;

    // Turret Servo Signs
    public static double LEFT_POWER_SIGN = -1.0;
    public static double RIGHT_POWER_SIGN = -1.0;

    // Turret Control Gains (Tuned to eliminate stationary oscillation & gear backlash buzz)
    public static double MAX_POWER = 0.14;
    public static double KS = 0.008;              // Reduced static friction kick to stop limit-cycle buzzing
    public static double KP = 0.0075;             // Slightly softer P-gain for slower TeleOp loop rate
    public static double KD = 0.0012;             // Stronger velocity damping to brake before overshooting
    public static double KV = 0.0008;
    public static double KI = 0.0;
    public static double I_ZONE_DEG = 5.0;
    public static double I_MAX_POWER = 0.1;
    public static double DEADBAND_DEG = 1.2;        // Widened deadband to absorb gear backlash & encoder noise
    public static double ON_TARGET_TOL_DEG = 2.0;
    public static double VEL_FILTER_ALPHA = 0.2;

    // ---- Turret State Variables ----
    private double rawEncDeg, lastRawEncDeg, encTotalDeg, volts;
    private double minVoltsSeen = Double.MAX_VALUE;
    private double maxVoltsSeen = -Double.MAX_VALUE;
    private int rejectStreak = 0, glitchCount = 0;
    private boolean initAmbiguous = false;
    private double initAltDeg = Double.NaN;
    private double angleDeg, lastAngleDeg, measVelDegPerSec;
    private double desiredDeg, cmdDeg, errDeg, aimErrDeg;
    private boolean reachable;
    private double ffVelDeg, integral, lastPower;
    private boolean initialized = false;

    // Anti-oscillation tracking variables
    private boolean limelightHasTarget = false;
    private double limelightTx = 0.0;
    private ElapsedTime visionLossTimer = new ElapsedTime();
    private boolean activeVisionState = false;

    // Turret Toggle State (Controlled by Right Bumper)
    private boolean turretEnabled = true;
    private boolean previousRightBumper = false;

    // =====================================================================
    // DRIVE & MECHANISM VARIABLES
    // =====================================================================
    private DcMotor intake, transfer, fl, bl, fr, br;
    private Servo Lflap, Rflap, flower;
    private DcMotorEx pfw, nfw;
    private DistanceSensor ds;
    private CRServo leftServo, rightServo;
    private AnalogInput turretEncoder;
    private Limelight3A limelight;

    public static double Nvelocity = 1350;
    public static double Pvelocity = 1450;

    public static double pP = 1.4;
    public static double pI = 0;
    public static double pD = 0;
    public static double pF = 15;

    public static double nP = 1.6;
    public static double nI = 0;
    public static double nD = 0;
    public static double nF = 16;

    private static final double DETECTION_THRESHOLD_MM = 85.0;
    public static double VELOCITY_STEP = 10;

    private Follower follower;
    private final Pose startpose = new Pose(70.75, 70.75, Math.toRadians(90));
    private boolean previousAButton = false;

    @Override
    public void runOpMode() throws InterruptedException {

        // Hardware Mapping
        fl = hardwareMap.get(DcMotor.class, "fl");
        bl = hardwareMap.get(DcMotor.class, "bl");
        fr = hardwareMap.get(DcMotor.class, "fr");
        br = hardwareMap.get(DcMotor.class, "br");

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");

        pfw = hardwareMap.get(DcMotorEx.class, "pfw");
        nfw = hardwareMap.get(DcMotorEx.class, "nfw");

        Lflap = hardwareMap.get(Servo.class, "Lflap");
        Rflap = hardwareMap.get(Servo.class, "Rflap");
        flower = hardwareMap.get(Servo.class, "flower");

        ds = hardwareMap.get(DistanceSensor.class, "ds");

        leftServo = hardwareMap.get(CRServo.class, "t1");
        rightServo = hardwareMap.get(CRServo.class, "t2");
        turretEncoder = hardwareMap.get(AnalogInput.class, "turretencoder");

        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.start();

        fr.setDirection(DcMotorSimple.Direction.REVERSE);
        br.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        pfw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nfw.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pfw.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pfw.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nfw.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nfw.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        boolean intakeToggle = false;
        boolean previousLeftBumper = false;
        boolean previousDpadRight = false;
        boolean previousDpadLeft = false;

        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.create(hardwareMap);
        follower.setPose(startpose);

        flower.setPosition(0.1);

        while (!isStarted() && !isStopRequested()) {
            readEncoder(turretEncoder, 0.02);

            LLResult initResult = limelight.getLatestResult();
            boolean tagSeenInit = false;
            if (initResult != null && initResult.isValid()) {
                for (LLResultTypes.FiducialResult f : initResult.getFiducialResults()) {
                    if (f.getFiducialId() == TARGET_TAG_ID) {
                        tagSeenInit = true;
                        break;
                    }
                }
            }

            telemetry.addLine("Ready. Press START.");
            telemetry.addData("Limelight Seeing Tag " + TARGET_TAG_ID, tagSeenInit ? "YES" : "NO");
            telemetry.addData("Turret Angle", "%.1f", angleDeg);
            telemetry.update();
        }

        waitForStart();
        if (isStopRequested()) return;

        ElapsedTime timer = new ElapsedTime();
        timer.reset();
        visionLossTimer.reset();

        while (opModeIsActive()) {
            double dt = Math.max(1e-3, Math.min(timer.seconds(), 0.1));
            timer.reset();

            // =====================================================================
            // 1. RELOCALIZE BUTTON (Press A to reset pose to Blue 131.5, 131.5, 270 deg)
            // =====================================================================
            boolean currentAButton = gamepad1.a;
            if (currentAButton && !previousAButton) {
                follower.setPose(new Pose(131.5, 131.5, Math.toRadians(270)));
            }
            previousAButton = currentAButton;

            // =====================================================================
            // 2. TURRET TOGGLE (Press Right Bumper to turn turret tracking on/off)
            // =====================================================================
            boolean currentRightBumper = gamepad1.right_bumper;
            if (currentRightBumper && !previousRightBumper) {
                turretEnabled = !turretEnabled;
            }
            previousRightBumper = currentRightBumper;

            // =====================================================================
            // 3. READ LIMELIGHT & APPLY DEBOUNCE FILTER TO PREVENT SHAKING
            // =====================================================================
            limelightHasTarget = false;
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                    if (fiducial.getFiducialId() == TARGET_TAG_ID) {
                        limelightHasTarget = true;
                        limelightTx = result.getTx();
                        visionLossTimer.reset();
                        break;
                    }
                }
            }

            if (limelightHasTarget) {
                activeVisionState = true;
            } else if (visionLossTimer.seconds() > VISION_HOLD_TIME) {
                activeVisionState = false;
            }

            follower.update();
            Pose robotPose = follower.pose();
            double x = robotPose.x();
            double y = robotPose.y();
            double h = robotPose.heading();
            double vx = follower.velocity().vx;
            double vy = follower.velocity().vy;
            double omega = follower.velocity().omega;

            // =====================================================================
            // 4. DYNAMIC TARGET SELECTION BASED ON Y = 70 LINE
            // =====================================================================
            double activeTargetX = (y >= Y_SWITCH_THRESHOLD) ? TARGET_X_HIGH : TARGET_X_LOW;
            double activeTargetY = (y >= Y_SWITCH_THRESHOLD) ? TARGET_Y_HIGH : TARGET_Y_LOW;

            // =====================================================================
            // 5. UPDATE TURRET AIM & CONTROL (Only if enabled)
            // =====================================================================
            double turretPower = 0.0;
            if (turretEnabled) {
                turretPower = updateTurret(turretEncoder, dt, x, y, h, vx, vy, omega, activeTargetX, activeTargetY);
            } else {
                // Keep reading encoder while disabled so angleDeg stays accurate when re-enabled
                readEncoder(turretEncoder, dt);
            }
            leftServo.setPower(LEFT_POWER_SIGN * turretPower);
            rightServo.setPower(RIGHT_POWER_SIGN * turretPower);

            // =====================================================================
            // 6. DRIVE TRAIN
            // =====================================================================
            pfw.setVelocityPIDFCoefficients(pP, pI, pD, pF);
            nfw.setVelocityPIDFCoefficients(nP, nI, nD, nF);

            double driveY = -gamepad1.left_stick_y;
            double driveX = gamepad1.left_stick_x;
            double rx = gamepad1.right_stick_x;
            double denominator = Math.max(Math.abs(driveY) + Math.abs(driveX) + Math.abs(rx), 1);

            fl.setPower((driveY + driveX + rx) / denominator);
            bl.setPower((driveY - driveX + rx) / denominator);
            fr.setPower((driveY - driveX - rx) / denominator);
            br.setPower((driveY + driveX - rx) / denominator);

            // =====================================================================
            // 7. INTAKE, TRANSFER & MECHANISMS
            // =====================================================================
            double currentDistanceMm = ds.getDistance(DistanceUnit.MM);
            boolean isObjectDetected = currentDistanceMm <= DETECTION_THRESHOLD_MM;

            boolean currentLeftBumper = gamepad1.left_trigger_pressed;
            if (currentLeftBumper && !previousLeftBumper) {
                intakeToggle = !intakeToggle;
            }
            previousLeftBumper = currentLeftBumper;

            double intakePower = 0.0;
            double transferPower = 0.0;

            if (gamepad1.y) {
                Lflap.setPosition(0.55);
                intakePower = 1.0;
                transferPower = 1.0;
            } else if (gamepad1.b) {
                Rflap.setPosition(0.6);
                intakePower = 1.0;
                transferPower = 1.0;
            } else if (gamepad1.x) {
                Rflap.setPosition(0.6);
                Lflap.setPosition(0.55);
                intakePower = 1.0;
                transferPower = 1.0;
            } else {
                Lflap.setPosition(0.35);
                Rflap.setPosition(0.7);

                if (intakeToggle) {
                    intakePower = 0.7;
                    transferPower = 0.6;
                }
            }

            if (gamepad1.right_trigger_pressed) {
                intakePower = -0.7;
            }

            intake.setPower(intakePower);
            transfer.setPower(transferPower);

            if (gamepad1.dpad_down) {
                flower.setPosition(.5);
            } else if (gamepad1.dpad_up) {
                flower.setPosition(0.1);
            }

            boolean currentDpadRight = gamepad1.dpad_right;
            boolean currentDpadLeft = gamepad1.dpad_left;
            if (currentDpadRight && !previousDpadRight) Pvelocity += VELOCITY_STEP;
            if (currentDpadLeft && !previousDpadLeft) Pvelocity -= VELOCITY_STEP;
            previousDpadRight = currentDpadRight;
            previousDpadLeft = currentDpadLeft;

            if (gamepad1.left_bumper) {
                pfw.setVelocity(Pvelocity);
            } else {
                pfw.setVelocity(0);
                nfw.setVelocity(0);
            }

            // =====================================================================
            // 8. TELEMETRY
            // =====================================================================
            double goalDistance = Math.hypot(activeTargetX - x, activeTargetY - y);

            panels.addData("Turret State", turretEnabled ? (activeVisionState ? "LIMELIGHT" : "ODOMETRY") : "DISABLED");
            panels.addData("Active Goal X", activeTargetX);
            panels.addData("p vel", pfw.getVelocity());
            panels.addData("n vel", nfw.getVelocity());
            panels.addData("target vel", Pvelocity);
            panels.addData("Robot X", x);
            panels.addData("Robot Y", y);
            panels.addData("Heading (deg)", Math.toDegrees(h));
            panels.addData("Goal distance (in)", goalDistance);
            panels.update(telemetry);

            telemetry.addData("Turret State", turretEnabled ? (activeVisionState ? "LIMELIGHT (Tag " + TARGET_TAG_ID + ")" : "ODOMETRY") : "DISABLED");
            telemetry.addData("Active Target X", activeTargetX);
            telemetry.addData("Robot X", x);
            telemetry.addData("Robot Y", y);
            telemetry.addData("Heading (deg)", Math.toDegrees(h));
            telemetry.addData("Turret Angle", angleDeg);
            telemetry.addData("Aim Error", "%.2f deg", aimErrDeg);
            telemetry.update();
        }

        leftServo.setPower(0);
        rightServo.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
    }

    // =====================================================================
    // TURRET METHODS (Encoder, Branching, and Control Loop)
    // =====================================================================
    private void readEncoder(AnalogInput enc, double dt) {
        volts = enc.getVoltage();
        if (volts < minVoltsSeen) minVoltsSeen = volts;
        if (volts > maxVoltsSeen) maxVoltsSeen = volts;

        double span = Math.max(1e-3, ENCODER_MAX_VOLTS - ENCODER_MIN_VOLTS);
        rawEncDeg = wrap360((volts - ENCODER_MIN_VOLTS) / span * 360.0);
        double ratio = ENCODER_REVS_PER_TURRET_REV;

        if (!initialized) {
            double base = wrap360(rawEncDeg - ENC_ZERO_DEG) * ENC_SIGN / ratio;
            double period = 360.0 / ratio;
            double lo = MIN_ANGLE_DEG - INIT_LIMIT_SLACK_DEG;
            double hi = MAX_ANGLE_DEG + INIT_LIMIT_SLACK_DEG;
            double best = Double.NaN, bestDist = Double.MAX_VALUE;
            double alt = Double.NaN;
            int found = 0;
            for (int k = -10; k <= 10; k++) {
                double c = base + k * period;
                if (c < lo - 1e-6 || c > hi + 1e-6) continue;
                found++;
                double d = Math.abs(c - INIT_HINT_DEG);
                if (d < bestDist) {
                    alt = best;
                    bestDist = d;
                    best = c;
                } else if (Double.isNaN(alt)) {
                    alt = c;
                }
            }
            angleDeg = Double.isNaN(best) ? base : best;
            initAmbiguous = found > 1;
            initAltDeg = alt;
            lastAngleDeg = angleDeg;
            lastRawEncDeg = rawEncDeg;
            encTotalDeg = 0;
            measVelDegPerSec = 0;
            rejectStreak = 0;
            initialized = true;
            return;
        }

        double delta = rawEncDeg - lastRawEncDeg;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;

        if (Math.abs(delta) > MAX_ENC_STEP_DEG && rejectStreak < GLITCH_ACCEPT_COUNT) {
            rejectStreak++;
            glitchCount++;
            return;
        }
        rejectStreak = 0;
        lastRawEncDeg = rawEncDeg;

        encTotalDeg += delta;
        angleDeg += ENC_SIGN * delta / ratio;

        double rawVel = (angleDeg - lastAngleDeg) / dt;
        lastAngleDeg = angleDeg;
        measVelDegPerSec += VEL_FILTER_ALPHA * (rawVel - measVelDegPerSec);
    }

    private double chooseBranch(double desired) {
        double lo = MIN_ANGLE_DEG, hi = MAX_ANGLE_DEG;
        double bestIn = Double.NaN, bestInDist = Double.MAX_VALUE;
        double bestOut = Double.NaN, bestOutOver = Double.MAX_VALUE;
        for (int k = -3; k <= 3; k++) {
            double c = desired + 360.0 * k;
            if (c >= lo - 1e-6 && c <= hi + 1e-6) {
                double d = Math.abs(c - angleDeg);
                if (d < bestInDist) { bestInDist = d; bestIn = c; }
            } else {
                double over = (c < lo) ? (lo - c) : (c - hi);
                if (over < bestOutOver) { bestOutOver = over; bestOut = c; }
            }
        }
        if (!Double.isNaN(bestIn)) return bestIn;
        return Math.max(lo, Math.min(hi, bestOut));
    }

    private double updateTurret(AnalogInput enc, double dt, double robotX, double robotY, double h,
                                double vx, double vy, double omega, double tx, double ty) {
        readEncoder(enc, dt);

        if (activeVisionState) {
            // Keep desiredDeg pure (don't multiply angle by scale)
            desiredDeg = angleDeg - (LL_TX_SIGN * limelightTx);
            ffVelDeg = 0.0;
        } else {
            double cosH = Math.cos(h), sinH = Math.sin(h);
            double rx = TURRET_MOUNT_X * cosH - TURRET_MOUNT_Y * sinH;
            double ry = TURRET_MOUNT_X * sinH + TURRET_MOUNT_Y * cosH;

            double dx = tx - (robotX + rx);
            double dy = ty - (robotY + ry);
            double fieldBearing = Math.atan2(dy, dx);

            desiredDeg = Math.toDegrees(wrapPi(fieldBearing - h));

            double vxm = vx - omega * ry;
            double vym = vy + omega * rx;
            double r2 = Math.max(dx * dx + dy * dy, 1.0);
            double bearingRate = (dy * vxm - dx * vym) / r2;
            ffVelDeg = Math.toDegrees(bearingRate - omega);
        }

        cmdDeg = chooseBranch(desiredDeg);
        errDeg = cmdDeg - angleDeg;
        aimErrDeg = wrap180(desiredDeg - angleDeg);
        reachable = Math.abs(wrap180(cmdDeg - desiredDeg)) < 0.5;

        // If inside deadband, hold still completely so KS never causes buzzing
        if (Math.abs(errDeg) <= DEADBAND_DEG) {
            integral = 0;
            lastPower = 0;
            return 0.0;
        }

        if (Math.abs(errDeg) < I_ZONE_DEG) {
            integral += errDeg * dt;
            double iMax = (KI > 1e-9) ? I_MAX_POWER / KI : 0;
            integral = Math.max(-iMax, Math.min(iMax, integral));
        } else {
            integral = 0;
        }

        double ff = reachable ? ffVelDeg : 0.0;

        // Use pure velocity damping (-measVelDegPerSec) to stop oscillation cleanly
        double power = KP * errDeg
                + KD * (-measVelDegPerSec)
                + KV * ff
                + KI * integral
                + KS * Math.signum(errDeg);

        // Apply VISION_POWER_SCALE specifically when in vision mode to damp down camera-driven snapping
        if (activeVisionState) {
            power *= VISION_POWER_SCALE;
        }

        power = Math.max(-MAX_POWER, Math.min(MAX_POWER, power));

        double lo = MIN_ANGLE_DEG, hi = MAX_ANGLE_DEG;
        if (power > 0 && angleDeg > hi - SOFT_LIMIT_MARGIN_DEG) {
            power *= Math.max(0, (hi - angleDeg) / SOFT_LIMIT_MARGIN_DEG);
        } else if (power < 0 && angleDeg < lo + SOFT_LIMIT_MARGIN_DEG) {
            power *= Math.max(0, (angleDeg - lo) / SOFT_LIMIT_MARGIN_DEG);
        }

        lastPower = power;
        return power;
    }

    private static double wrapPi(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double wrap180(double a) {
        a = wrap360(a);
        return a > 180.0 ? a - 360.0 : a;
    }

    private static double wrap360(double a) {
        a %= 360.0;
        return a < 0 ? a + 360.0 : a;
    }
}