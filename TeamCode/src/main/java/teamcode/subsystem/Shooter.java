package teamcode.subsystem;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import teamcode.teleop.*;


public class Shooter {
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final Servo gate;
    private final Servo baffle;

    private double targetPower = 0.0;

    public Shooter(DcMotorEx m1, DcMotorEx m2, Servo gate, Servo baffle) {//传入两个motor和gate
        this.motor1 = m1;
        this.motor2 = m2;
        this.gate = gate;
        this.baffle = baffle;
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);


    }

    public void setPower(double power) {  // 0.0 ~ 1.0 让motor跑起来
        targetPower = power;
        motor1.setPower(power);
        motor2.setPower(power);
    }
    public void setPIDF(double P, double I, double D, double F){
        PIDFCoefficients PIDF = new PIDFCoefficients(P,I,D,F);
        motor1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, PIDF);
    }



    public void setVelocity(double velocity) {  // 0.0 ~ 1.0 让motor跑起来
        motor1.setVelocity(velocity);
        motor2.setVelocity(velocity);
    }
    public double getVelocity() {  // 0.0 ~ 1.0 让motor跑起来
        return ((motor1.getVelocity()+motor2.getVelocity()) / 2);
    }
    public void switchBaffle(double baffleAngle){
        baffle.setPosition(baffleAngle);
    }
    public void openGate() {//开门
        gate.setPosition(0.80);
    }
    public void closeGate() {//关门
        gate.setPosition(0.27);//0.30
    }//0.25
    public void stop() {//急停（如需要）
        //setPower(0.0);
        closeGate();
    }




    public double getPower() { return targetPower; }
}