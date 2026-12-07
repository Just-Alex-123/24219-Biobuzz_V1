package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;


public class Transfer {
    private final DcMotor motor;

    public Transfer(HardwareMap hardwaremap){
        motor = hardwaremap.get(DcMotor.class, VisionConstants.TRANSFER_NAME);
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
    }
    public void start() {
        motor.setPower(VisionConstants.TRANSFER_POWER);
    }
    public void stop() {
        motor.setPower(0);
    }
}