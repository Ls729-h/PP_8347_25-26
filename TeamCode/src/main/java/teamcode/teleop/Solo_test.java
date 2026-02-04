package teamcode.teleop;

import static pedroPathing.Constants.Tuning.follower;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.Velocity;

import teamcode.subsystem.Command;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.Shooter;
import teamcode.subsystem.Transfer;
import teamcode.subsystem.Vision;
@Config
@TeleOp(name = "Solo_test")
public class Solo_test extends LinearOpMode {
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Transfer transfer;
    private Vision vision;
    private Limelight3A limelight;
    private boolean lastRBState = false;
    private boolean lastRBState1 = false;
    private boolean lastLBState = false;
    private boolean shooterON = false;
    private boolean intakeON = false;
    private boolean transferAuto = true;
    private double targetHeading = Math.toRadians(90);
    private double averagedistance;

    private int DEBOUNCE_TIME = 200;
    private long lastToggleTime1 = 0;
    private long lastToggleTime2 = 0;
    private long lastToggleTime3 = 0;
    public int remainingShots = 0;
    //public double shooterPower = 0;
    /// ***
    public static double shooterVelocity = 0;
    public static double shooterAngle = 1.0;
    /// ***
    public static int intertime = 10;
    public static double Velocity1 = 0;
    public static double Velocity2 = 0;
    private double voltage = 0;
    private final double ALIGN_TOLERANCE = 0.5;    // tx 容差（度），对齐后停止旋转
    private final double MAX_ALIGN_POWER = 1.0;    // 自动对齐时的最大旋转功率（可调）

    public static double P = 0;
    public static double F = 0;
    public static double kP = 0.007;
    public static double kI = 0.000;
    public static double kD = 0.000;
    public static double MAX_POWER = 0.6;
    private double prevError = 0;
    private double integral = 0;
    private ElapsedTime pidTimer = new ElapsedTime();

    public static double flywheelSpeed(double d){
        if(d <= 2.03){
            return(-1268.11594* Math.pow(d,3) + 7283.38509 * Math.pow(d,2) - 13870.4322 * d +10093.8158);
        }else if( d >= 3.6){
            return(1830);
        }else{
            return(180.03671* Math.pow(d,2)-673.99697* d+1968.52201);
        }
    }
    public static double hoodAngle(double d) {
        if (d <= 1.88) {
            return (0);
        } else if (d > 1.88 && d <= 2.28) {
            return (0.05);
        } else if (d > 2.28 && d <= 2.38) {
            return (0.4);
        } else if (d > 2.38 && d <= 2.9) {
            return (0.5);
        } else if (d > 2.9 && d <= 3.4) {
            return (0.55);
        } else if (d > 3.5) {
            return (0.70);
        }else {
            return (0.3);
        }
    }
    public static double V1(double d){
        if(d <= 2.08){
            return(50);
        }else if( d > 2.08 && d <= 2.9){
            return(200);
        }else if( d > 2.9) {
            return (950);
        }else{
            return(200);
        }
    }
    public static double V2(double d){
        if(d <= 1.88){
            return(310);
        }else if( d > 1.88 && d <= 2.08){
            return(600);
        }else if( d > 2.08 && d <= 2.9) {
            return (800);
        }else if( d > 2.9 && d <= 3.4) {
            return (1000);
        }else if( d > 3.4) {
            return (1100);
        }else{
            return (800);
        }
    }

    public void autoShootBall(){
        //shooter.setVelocity(Math.max(shooterVelocity,500));
        shooter.setVelocity(shooterVelocity);
        shooter.switchBaffle(shooterAngle);
        shooter.openGate();
        intake.stop();
        drivetrain.autoRotatePower = 0.0;
        //Velocity1 = (int)V1(vision.getDistanceForBlue());
        //Velocity2 = (int)V2(vision.getDistanceForBlue());
        sleep(300);
        //autoAlign()
        /*
        if(shooterVelocity>=1600){
            intertime = 200;
        }else{
            intertime = 10;
        }
        */
        while(remainingShots > 0){
            transfer.pushOnce();
            //transfer.update();
            if(!transfer.isRunning()){
                remainingShots--;
                sleep(intertime);
            }

            if (remainingShots==2){
                shooter.setVelocity(shooterVelocity + Velocity1);}
            if (remainingShots==1){
                shooter.setVelocity(shooterVelocity + Velocity2);}
        }
        sleep(300);
        intakeON = true;
        shooter.closeGate();
        shooterON = false;
    }
    public void waitForBeep(){
        //DriverStation.getInstance().beep();
    }

    public void autoAlign(){
        double alignPower = vision.getAlignPower();
//      /*
        while(alignPower > 0.0){
            alignPower = vision.getAlignPower();
            Pose currentPose = follower.getPose();
            Pose holdPose = new Pose(currentPose.getX(), currentPose.getY(),
                    Command.KalmanFiltering(currentPose, alignPower));
            follower.holdPoint(holdPose);

        }
    }
    @Override
    public void runOpMode() {
        // 硬件映射
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        drivetrain = new Drivetrain(
                hardwareMap.get(DcMotor.class, "front_left_drive"),
                hardwareMap.get(DcMotor.class, "front_right_drive"),
                hardwareMap.get(DcMotor.class, "back_left_drive"),
                hardwareMap.get(DcMotor.class, "back_right_drive"),
                hardwareMap.get(IMU.class, "imu"));

        intake   = new Intake(
                hardwareMap.get(DcMotor.class, "intake_motor"),
                hardwareMap.get(Servo.class, "servo1"),
                hardwareMap.get(Servo.class, "servo2"));

        shooter  = new Shooter(hardwareMap.get(DcMotorEx.class, "shooter_motor1"),
                hardwareMap.get(DcMotorEx.class, "shooter_motor2"),
                hardwareMap.get(Servo.class, "gate_servo"),
                hardwareMap.get(Servo.class, "baffle_servo"));

        transfer = new Transfer(hardwareMap.get(DcMotor.class, "transfer_motor"),
                hardwareMap.get(DigitalChannel.class, "switch1"),
                hardwareMap.get(DigitalChannel.class, "switch2"),
                gamepad1.dpad_left);

        vision   = new Vision(hardwareMap.get(Limelight3A.class, "limelight"));

        VoltageSensor voltageSensor = hardwareMap.voltageSensor.get("Control Hub");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");  // 配置名
        limelight.pipelineSwitch(2);  // 切换到你的 pipeline（0 为 AprilTag 或 neural detector）
        limelight.start();  // 开始追踪

        shooter.closeGate();
        telemetry.addData(">", "INITIALIZED! Press 'Start' button to start");
        telemetry.update();

        waitForStart();

        // 底盘线程
        new Thread(() -> {
            while (opModeIsActive()) {
                drivetrain.teleopDrive(
                        gamepad1.left_stick_y,
                        -gamepad1.left_stick_x,
                        -gamepad1.right_stick_x,
                        !gamepad1.dpad_up
                );
                sleep(20);
            }
        }).start();

        //transfer线程
        new Thread(() -> {
            while (opModeIsActive()) {
                transfer.transferBall(
                        gamepad1.dpad_right,
                        shooterON
                );
                sleep(20);
            }
        }).start();
        // 射击+视觉主线程
        while (opModeIsActive()) {
            voltage = voltageSensor.getVoltage();
            LLResult result = limelight.getLatestResult();
            shooter.switchBaffle(shooterAngle);
            shooter.setVelocity(shooterVelocity);
            //shooter.setPIDF(P,0,0,F);
            ///
            // X 切换射击模式
            if(transfer.ballcontain >= 3){
                intakeON = false;
                averagedistance = vision.getSmoothedDistanceforRed();
                waitForBeep();
            }
            boolean currentRB = gamepad1.right_bumper;
            boolean currentRB1 = gamepad2.right_bumper;
            boolean currentLB = gamepad1.left_bumper;

            if (gamepad1.y || gamepad2.y){
                shooterVelocity = 1600;//0.505;
                shooter.setVelocity(shooterVelocity);
            }else if (gamepad1.x  || gamepad2.x){
                shooterVelocity = 1800;//0.45;
                shooter.setVelocity(shooterVelocity);
                //800
            }else if (gamepad1.a  || gamepad2.a){
                shooterVelocity = 2000;//0.40;
                shooter.setVelocity(shooterVelocity);
                //intakeON = false;
            }


            if (gamepad1.right_trigger >= 0.5 || gamepad2.right_trigger >= 0.5){
                /*if (result != null && result.isValid()) {
                    double tx = result.getTx();  // 水平偏移角度（负=目标在左，正=目标在右）
                    if (Math.abs(tx) > ALIGN_TOLERANCE) {
                        // 简单比例控制：tx 越大，转得越快
                        // 注意负号方向：tx > 0 时目标在右，需要向右转（取决于你的坐标系）
                        double rotatePower = - tx / 50.0;  // 30 是经验值，可在 FTC Dashboard 调小变快、调大变慢
                        rotatePower = Math.max(-MAX_ALIGN_POWER, Math.min(MAX_ALIGN_POWER, rotatePower));
                        drivetrain.autoRotatePower = rotatePower;
                    }
                    else{
                        drivetrain.autoRotatePower = 0.0;
                    }
                    // else: tx 在容差内，不转（autoRotatePower 保持 0）
                }
                else {
                    drivetrain.autoRotatePower = 0.0;
                }
                // else: 没看到目标 → autoRotatePower 已为 0，不转
                //autoAlign();
                //drivetrain.autoRotatePower = vision.getAlignPower();
            }
            else{
                drivetrain.autoRotatePower = 0.0;
            }*/

            if (result != null && result.isValid()) {
                double tx = vision.getTxRaw();  // 单位是度

                if (Math.abs(tx) > ALIGN_TOLERANCE) {
                    double error = -tx;           // 注意符号！目标是 tx=0，所以误差取负号让它往tx方向转
                    // （根据你的底盘坐标系，可能要改成 +tx 或 -tx，先测一下）

                    double deltaTime = pidTimer.seconds();   // 这一帧过去了多久
                    pidTimer.reset();                        // 马上重置计时

                    // 积分项（累积误差）
                    integral += error * deltaTime;

                    // 微分项（误差变化率）
                    double derivative = (error - prevError) / deltaTime;

                    // PID 输出
                    double rotatePower = (kP * error) + (kI * integral) + (kD * derivative);

                    // 限幅
                    rotatePower = Math.max(-MAX_POWER, Math.min(MAX_POWER, rotatePower));

                    drivetrain.autoRotatePower = rotatePower;

                    prevError = error;
                } else {
                    drivetrain.autoRotatePower = 0.0;
                    integral = 0;          // 非常重要！进入容差后清积分，防止积分饱和
                    prevError = 0;
                }
            }}
            else {
                drivetrain.autoRotatePower = 0.0;
                integral = 0;
                prevError = 0;
            }

            if (currentRB && !lastRBState/* 防抖 */) {
                long now1 = System.currentTimeMillis();
                if (now1 - lastToggleTime1 >= DEBOUNCE_TIME) {
                    shooterON = !shooterON;
                    lastToggleTime1 = now1;
                }
            }
            lastRBState = currentRB;

            if (currentRB1 && !lastRBState1/* 防抖 */) {
                long now3 = System.currentTimeMillis();
                if (now3 - lastToggleTime3 >= DEBOUNCE_TIME) {
                    shooterON = !shooterON;
                    lastToggleTime3 = now3;
                }
            }
            lastRBState1 = currentRB1;

            if (currentLB && !lastLBState /* 防抖 */) {
                long now2 = System.currentTimeMillis();
                if (now2 - lastToggleTime2 >= DEBOUNCE_TIME) {
                    intakeON = !intakeON;
                    lastToggleTime2 = now2;
                }
            }
            lastLBState = currentLB;

            if(intakeON) {//intake 开关
                if(!gamepad1.left_bumper&&!gamepad2.left_bumper){intake.ballintake();}
                else{intake.ballouttake();}
            } else if(gamepad1.left_bumper||gamepad2.left_bumper){
                intake.ballouttake();
            } else {
                intake.stop();
            }

            if (shooterON) {//shooter 开关
                shooter.openGate();
                remainingShots = 3;//后面可通过transfer赋值
                autoShootBall();
                shooterON = false;
            } else {
                //shooter.stop();
            }
            if (gamepad1.b) drivetrain.resetIMU();

            telemetry.addData("ShootingMode", shooterON);
            telemetry.addData("IntakingMode",intakeON);
            telemetry.addData("TransferAuto",transferAuto);
            telemetry.addData("Tag Visible", vision.isTag22Visible());
            telemetry.addData("Tag Tx", vision.getTxRaw());
            telemetry.addData("AlignPower", vision.getAlignPower());
            telemetry.addData("voltage", voltage);
            telemetry.addData("ShooterVelocity", shooter.getVelocity());
            telemetry.addData("Distance", vision.getDistanceForBlue());
            telemetry.addData("X", vision.getDX());
            telemetry.addData("Y", vision.getDY());
            telemetry.addData("AvgDis", averagedistance);
            telemetry.addData("Error", shooterVelocity - shooter.getVelocity());
            telemetry.addData("TargetVelocity", shooterVelocity);


            telemetry.update();
            sleep(10);
        }
    }
}