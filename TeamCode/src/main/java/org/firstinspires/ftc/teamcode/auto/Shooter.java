package org.firstinspires.ftc.teamcode.auto;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
public class Shooter {
    private final DcMotorEx pollen_flywheel;
    private final DcMotorEx nectar_flywheel;

    public Shooter (HardwareMap hardwareMap){
        pollen_flywheel = hardwareMap.get(DcMotorEx.class, VisionConstants.POLLEN_FLYWHEEL);
        nectar_flywheel = hardwareMap.get(DcMotorEx.class, VisionConstants.NECTAR_FLYWHEEL);

        pollen_flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        nectar_flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        pollen_flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        pollen_flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectar_flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        nectar_flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);


    }
    public void setPFWVelocityPIDFCoefficients(double P,double I,double D,double F){
        pollen_flywheel.setVelocityPIDFCoefficients(P,I,D,F);
    }
    public void setNFWVelocityPIDFCoefficients(double P,double I,double D,double F){
        nectar_flywheel.setVelocityPIDFCoefficients(P,I,D,F);
    }
    public void setPFWVelocity(double velocity){
        pollen_flywheel.setVelocity(velocity);
    }
    public void setNFWVelocity(double velocity){
        nectar_flywheel.setVelocity(velocity);
    }
    public double getPFWVelocity(){
        return pollen_flywheel.getVelocity();
    }
    public void getNFWVelocity(){
        nectar_flywheel.getVelocity();
    }


}