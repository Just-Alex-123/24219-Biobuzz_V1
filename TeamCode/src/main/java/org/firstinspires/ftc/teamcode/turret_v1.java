package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;   // PANELS: match the import your other Panels files use
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * TURRET TELEOP WITH ODOMETRY + LIMELIGHT APRILTAG (TAG 35) OVERRIDE.
 */
@Configurable   // PANELS: every public static field below shows up in Panels and can be changed live
@TeleOp
public class turret_v1 extends LinearOpMode {

    // =====================================================================
    // TARGET + ROBOT START POSE + LIMELIGHT CONFIG
    // =====================================================================
    public static double TARGET_X = 56.75;
    public static double TARGET_Y = 56.75;
    public static double START_X = 72.0;
    public static double START_Y = 72.0;
    public static double START_HEADING_RAD = 0.0;
    public static boolean USE_ODOMETRY = true;

    // Limelight Settings
    public static String LIMELIGHT_NAME = "limelight";
    public static int TARGET_TAG_ID = 35;
    public static int PIPELINE_INDEX = 0;
    public static double LL_TX_SIGN = 1.0; // Flip to -1.0 if the turret turns the wrong way when seeing the tag

    // =====================================================================
    // TUNE 1: GEOMETRY
    // =====================================================================
    public static double TURRET_MOUNT_X = -2.5;
    public static double TURRET_MOUNT_Y = 0.0;

    // =====================================================================
    // TUNE 2: TRAVEL LIMITS (software limits, robot frame, degrees)
    // =====================================================================
    public static double MIN_ANGLE_DEG = -233;
    public static double MAX_ANGLE_DEG = 26;
    public static double SOFT_LIMIT_MARGIN_DEG = 8.0;
    public static double INIT_LIMIT_SLACK_DEG = 15.0;

    // =====================================================================
    // TUNE 3: ENCODER (Hex Bore Encoder, analog output, on a geared shaft)
    // =====================================================================
    public static double ENCODER_REVS_PER_TURRET_REV = 1.94;
    public static double ENCODER_MIN_VOLTS = 0.0;
    public static double ENCODER_MAX_VOLTS = 1.04;
    public static double ENC_ZERO_DEG = 163;
    public static double ENC_SIGN = 1.0;
    public static double INIT_HINT_DEG = 0.0;
    public static double MAX_ENC_STEP_DEG = 90.0;
    public static int GLITCH_ACCEPT_COUNT = 3;

    // =====================================================================
    // TUNE 4: SERVO DIRECTION (+1 or -1 for each servo)
    // =====================================================================
    public static double LEFT_POWER_SIGN  = -1.0;
    public static double RIGHT_POWER_SIGN = -1.0;

    // =====================================================================
    // TUNE 5: CONTROL GAINS
    // =====================================================================
    public static double MAX_POWER = 0.15;
    public static double KS = 0.014;
    public static double KP = 0.01;
    public static double KD = 0.0005;
    public static double KV = 0.0008;
    public static double KI = 0.0;
    public static double I_ZONE_DEG = 5.0;
    public static double I_MAX_POWER = 0.1;
    public static double DEADBAND_DEG = 0.5;
    public static double ON_TARGET_TOL_DEG = 2.0;
    public static double VEL_FILTER_ALPHA = 0.3;

    // ---- turret state ----
    private double rawEncDeg;
    private double lastRawEncDeg;
    private double encTotalDeg;
    private double volts;
    private double minVoltsSeen = Double.MAX_VALUE;
    private double maxVoltsSeen = -Double.MAX_VALUE;
    private int rejectStreak = 0;
    private int glitchCount = 0;
    private boolean initAmbiguous = false;
    private double initAltDeg = Double.NaN;
    private double angleDeg;
    private double lastAngleDeg;
    private double measVelDegPerSec;
    private double desiredDeg;
    private double cmdDeg;
    private double errDeg;
    private double aimErrDeg;
    private boolean reachable;
    private double ffVelDeg;
    private double integral;
    private double lastPower;
    private boolean initialized = false;

    // Limelight state tracking
    private boolean limelightHasTarget = false;
    private double limelightTx = 0.0;

    @Override
    public void runOpMode() {
        CRServo leftServo = hardwareMap.get(CRServo.class, "t1");
        CRServo rightServo = hardwareMap.get(CRServo.class, "t2");
        AnalogInput enc = hardwareMap.get(AnalogInput.class, "turretencoder");

        // Initialize Limelight 3A
        Limelight3A limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.pipelineSwitch(PIPELINE_INDEX);
        limelight.start();

        Follower follower = null;
        if (USE_ODOMETRY) {
            follower = Constants.create(hardwareMap);
            follower.setPose(new Pose(START_X, START_Y, START_HEADING_RAD));
        }

        ElapsedTime timer = new ElapsedTime();

        while (!isStarted() && !isStopRequested()) {
            readEncoder(enc, 0.02);

            // Preview Limelight status in init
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

            telemetry.addLine("Ready. Press START to aim the turret.");
            telemetry.addData("Limelight Seeing Tag " + TARGET_TAG_ID, tagSeenInit ? "YES" : "NO");
            if (initAmbiguous) {
                telemetry.addLine(String.format(
                        "WARNING: 2 possible angles (%.1f or %.1f). Turn the turret to FORWARD, then re-INIT.",
                        angleDeg, initAltDeg));
            }
            telemetry.addData("volts", "%.3f", volts);
            telemetry.addData("turret angle", "%.1f", angleDeg);
            telemetry.update();
        }

        waitForStart();
        timer.reset();

        while (opModeIsActive()) {
            double dt = Math.max(1e-3, Math.min(timer.seconds(), 0.1));
            timer.reset();

            // ---- Read Limelight ----
            limelightHasTarget = false;
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid()) {
                for (LLResultTypes.FiducialResult fiducial : result.getFiducialResults()) {
                    if (fiducial.getFiducialId() == TARGET_TAG_ID) {
                        limelightHasTarget = true;
                        limelightTx = result.getTx();
                        break;
                    }
                }
            }

            // ---- robot pose + velocity ----
            double x = START_X, y = START_Y, h = START_HEADING_RAD;
            double vx = 0, vy = 0, omega = 0;
            if (USE_ODOMETRY && follower != null) {
                follower.update();
                Pose p = follower.pose();
                x = p.x();
                y = p.y();
                h = p.heading();
                vx = follower.velocity().vx;
                vy = follower.velocity().vy;
                omega = follower.velocity().omega;
            }

            double power = updateTurret(enc, dt, x, y, h, vx, vy, omega, TARGET_X, TARGET_Y);
            leftServo.setPower(LEFT_POWER_SIGN * power);
            rightServo.setPower(RIGHT_POWER_SIGN * power);

            String status;
            if (!reachable) status = "  OUT OF RANGE (parked at limit)";
            else if (Math.abs(aimErrDeg) < ON_TARGET_TOL_DEG) status = "  ON TARGET";
            else status = "";

            telemetry.addData("Tracking Mode", limelightHasTarget ? "LIMELIGHT (Tag " + TARGET_TAG_ID + ")" : "ODOMETRY");
            telemetry.addData("robot", "x %.1f  y %.1f  h %.1f deg", x, y, Math.toDegrees(h));
            telemetry.addData("angle / cmd / desired", "%.1f / %.1f / %.1f", angleDeg, cmdDeg, desiredDeg);
            telemetry.addData("aim error", "%.2f deg%s", aimErrDeg, status);
            telemetry.addData("control error", "%.2f deg", errDeg);
            telemetry.addData("power", "%.2f", lastPower);
            telemetry.update();
        }

        leftServo.setPower(0);
        rightServo.setPower(0);
    }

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

        // 1. Determine desired angle: Limelight override if Tag 35 is visible, otherwise Odometry
        if (limelightHasTarget) {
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

        if (Math.abs(errDeg) < I_ZONE_DEG) {
            integral += errDeg * dt;
            double iMax = (KI > 1e-9) ? I_MAX_POWER / KI : 0;
            integral = Math.max(-iMax, Math.min(iMax, integral));
        } else {
            integral = 0;
        }

        double ff = reachable ? ffVelDeg : 0.0;

        double power = KP * errDeg
                + KD * (ff - measVelDegPerSec)
                + KV * ff
                + KI * integral;
        if (Math.abs(errDeg) > DEADBAND_DEG) {
            power += KS * Math.signum(errDeg);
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