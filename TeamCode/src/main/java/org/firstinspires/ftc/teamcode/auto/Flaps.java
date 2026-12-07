package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.auto.VisionConstants;

public class Flaps {
    private final Servo lservo;
    private final Servo rservo;
    public Flaps(HardwareMap hardwareMap) {
        lservo = hardwareMap.get(Servo.class, VisionConstants.POLLEN_FLAP);
        rservo = hardwareMap.get(Servo.class, VisionConstants.NECTAR_FLAP);
    }

    public void set_lflap(double pose){
        lservo.setPosition(pose);
    }

    public void set_rflap(double pose){
        rservo.setPosition(pose);
    }
}