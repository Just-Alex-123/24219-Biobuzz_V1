package org.firstinspires.ftc.teamcode.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
@TeleOp
public class Teleop extends LinearOpMode {

    private DcMotor intake, transfer, fl, bl, fr, br;
    private Servo Lflap, Rflap, flower;
    private DcMotorEx pfw, nfw;
    private DistanceSensor ds;

    public static double Nvelocity = 1350;
    public static double Pvelocity = 1490;

    public static double pP = 1.4;
    public static double pI = 0;
    public static double pD = 0;
    public static double pF = 15;

    public static double nP = 1.6;
    public static double nI = 0;
    public static double nD = 0;
    public static double nF = 16;

    // Detection threshold in millimeters
    private static final double DETECTION_THRESHOLD_MM = 85.0;

    private Follower follower;
    private final Pose startpose = new Pose(70.75,70.75,90);

    @Override
    public void runOpMode() throws InterruptedException {

        fl = hardwareMap.get(DcMotor.class,"fl");
        bl = hardwareMap.get(DcMotor.class,"bl");
        fr = hardwareMap.get(DcMotor.class,"fr");
        br = hardwareMap.get(DcMotor.class,"br");

        intake = hardwareMap.get(DcMotor.class,"intake");
        transfer = hardwareMap.get(DcMotor.class,"transfer");

        pfw = hardwareMap.get(DcMotorEx.class, "pfw");
        nfw = hardwareMap.get(DcMotorEx.class, "nfw");

        Lflap = hardwareMap.get(Servo.class, "Lflap");
        Rflap = hardwareMap.get(Servo.class, "Rflap");
        flower = hardwareMap.get(Servo.class, "flower");

        ds = hardwareMap.get(DistanceSensor.class, "ds");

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

        // Toggle state variables
        boolean intakeToggle = false;
        boolean previousLeftBumper = false;

        TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.create(hardwareMap);
        follower.setPose(startpose);


        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {

            pfw.setVelocityPIDFCoefficients(pP,pI,pD,pF);
            nfw.setVelocityPIDFCoefficients(nP,nI,nD,nF);

            // Drivetrain
            double y = gamepad1.left_stick_y;
            double x = -gamepad1.left_stick_x;
            double rx = -gamepad1.right_stick_x;
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double frontLeftPower = (y + x + rx) / denominator;
            double backLeftPower = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower = (y + x - rx) / denominator;

            fl.setPower(frontLeftPower);
            bl.setPower(backLeftPower);
            fr.setPower(frontRightPower);
            br.setPower(backRightPower);

            // 1. Read Distance Sensor
            double currentDistanceMm = ds.getDistance(DistanceUnit.MM);
            boolean isObjectDetected = currentDistanceMm <= DETECTION_THRESHOLD_MM;

            // Left Bumper Toggle Logic
            boolean currentLeftBumper = gamepad1.left_trigger_pressed;
            if (currentLeftBumper && !previousLeftBumper) {
                intakeToggle = !intakeToggle;
            }
            previousLeftBumper = currentLeftBumper;

            double intakePower = 0.0;
            double transferPower = 0.0;

            // Flap & Intake Control
            if (gamepad1.y){
                Lflap.setPosition(0.55);
                intakePower = 1.0;
                transferPower = 1.0;
            } else if (gamepad1.b){
                Rflap.setPosition(0.6);
                intakePower = 1.0;
                transferPower = 1.0;
            } else if (gamepad1.x){
                Rflap.setPosition(0.6);
                Lflap.setPosition(0.55);
                intakePower = 1.0;
                transferPower = 1.0;
            } else {
                Lflap.setPosition(0.35);
                Rflap.setPosition(0.8);

                if (intakeToggle) {
                    intakePower = 0.7;
                    transferPower = 0.6;
                } else {
                    intakePower = 0;
                    transferPower = 0;
                }
            }

            // Reverse intake override on right trigger
            if (gamepad1.right_trigger_pressed){
                intakePower = -0.7;
            }

            // DISTANCE SENSOR AUTO-STOP: If an object is closer than 85mm, stop intake and transfer.
            // (You can still force them back on by holding Y, B, X, or using your intake toggle if needed)
//            if (isObjectDetected && !gamepad1.y && !gamepad1.b && !gamepad1.x && !gamepad1.right_trigger_pressed) {
//                intakePower = 0.0;
//                transferPower = 0.0;
//            }

            intake.setPower(intakePower);
            transfer.setPower(transferPower);

            if (gamepad1.dpad_up){
                flower.setPosition(flower.getPosition() + 0.1);
            } else if (gamepad1.dpad_down) {
                flower.setPosition(flower.getPosition() - 0.05);
            }

            if (gamepad1.left_bumper){
                pfw.setVelocity(Pvelocity);
            } else if (gamepad1.right_bumper){
                nfw.setVelocity(Nvelocity);
            } else {
                pfw.setVelocity(0);
                nfw.setVelocity(0);
            }

            follower.update();
            Pose robotPose = follower.pose();

            

            panels.addData("p vel", pfw.getVelocity());
            panels.addData("n vel", nfw.getVelocity());
            panels.addData("target vel", Pvelocity);
            panels.addData("error", Pvelocity - pfw.getVelocity());
            panels.addData("Distance (mm)", currentDistanceMm);
            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.addData("Distance (mm)", currentDistanceMm);
            telemetry.addData("Object Detected (<85mm)", isObjectDetected ? "YES (Auto-stopped)" : "NO");
            panels.update(telemetry);


        }
    }
}