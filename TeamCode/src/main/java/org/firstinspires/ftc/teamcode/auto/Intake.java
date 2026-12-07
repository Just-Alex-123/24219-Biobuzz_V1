package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake {
    private final DcMotor motor;
    public Intake(HardwareMap hardwaremap) {
        motor = hardwaremap.get(DcMotor.class, VisionConstants.INTAKE_NAME);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);

    }
    public void start() {
        motor.setPower(VisionConstants.INTAKE_POWER);
    }
    public void stop() {
        motor.setPower(0);
    }
}