package teamcode.subsystem;

import static teamcode.common.panelsConst.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;


public class SuperShooter {
    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final Servo gate;
    private final Servo baffle;

    private double targetVelocity = 0.0;
    private double targetAngle = 0.0;

    public SuperShooter(DcMotorEx m1, DcMotorEx m2, Servo gate, Servo baffle) {//传入两个motor和gate
        this.motor1 = m1;
        this.motor2 = m2;
        this.gate = gate;
        this.baffle = baffle;
        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor1.setDirection(DcMotor.Direction.FORWARD);
        motor2.setDirection(DcMotor.Direction.REVERSE);
    }
    public void setPower(double power) {
        motor1.setPower(power);
        motor2.setPower(power);
    }
    public void setShooter(double velocity) {
        motor1.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
        motor2.setVelocityPIDFCoefficients(SHOOTER_KP, SHOOTER_KI, SHOOTER_KD, SHOOTER_KF);
        motor1.setVelocity(velocity);
        motor2.setVelocity(velocity);
    }
    public void setShooterByDis(double distance) {
        targetVelocity = Range.clip(f(0.0365664,-1.25152,1268.642, distance), 750, 1980);
        targetAngle = Range.clip(f( 0, 0.00750010, -0.401965, distance), 0.05, 0.95);
        setShooter(targetVelocity);
        switchBaffle(targetAngle);
    }
    public static double f(double a, double b, double c, double x) {
        return a * Math.pow(x, 2) + b * x + c;
    }
    public double getAverageVelocity() {  // 0.0 ~ 1.0 让motor跑起来
        return ((motor1.getVelocity()+motor2.getVelocity()) / 2);
    }
    public double getMotor1Velocity(){
        return motor1.getVelocity();
    }
    public double getMotor2Velocity(){
        return  motor2.getVelocity();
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
        closeGate();
    }
}