package org.firstinspires.ftc.teamcode.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class test_servo extends LinearOpMode {
    private Servo flower;
    @Override

    public void runOpMode() throws InterruptedException {

        flower = hardwareMap.get(Servo.class, "flower");

        flower.setPosition(0.5);
        waitForStart();

        if (isStopRequested()) return;

        while (opModeIsActive()) {
          if (gamepad1.left_bumper){
              flower.setPosition(flower.getPosition() + 0.05);
              sleep(300);
          } else if (gamepad1.right_bumper) {
              flower.setPosition(flower.getPosition() - 0.05);
              sleep(300);
          }

          //for Lflap
            if (gamepad1.a){
                flower.setPosition(0.5);
            } else if (gamepad1.b) {
                flower.setPosition(0.25);
            }
            //for Lflap
            if (gamepad1.x){
                flower.setPosition(0.6);
            } else if (gamepad1.y) {
                flower.setPosition(0.8);
            }



            telemetry.addData("current servo pos", flower.getPosition());
          telemetry.update();

        }
    }
}
