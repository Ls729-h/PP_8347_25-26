package teamcode.teleop;
import static pedroPathing.Constants.Tuning.follower;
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

import teamcode.subsystem.Command;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.Shooter;
import teamcode.subsystem.Transfer;
import teamcode.subsystem.Vision;

@TeleOp(name = "Red_Solo")
public class Red_Solo extends LinearOpMode {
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

    private int DEBOUNCE_TIME = 200;
    private long lastToggleTime1 = 0;
    private long lastToggleTime2 = 0;
    private long lastToggleTime3 = 0;
    public int remainingShots = 0;
    //public double shooterPower = 0;
    public double shooterVelocity = 500;
    private int intertime = 10;
    private double LL = 50;
    private double hoodangle =1.0;
    private double Velocity1 = 0;
    private double Velocity2 = 0;
    private double voltage = 0;
    private double averageDistance = 0;
    private final double ALIGN_TOLERANCE = 0.3;    // tx 容差（度），对齐后停止旋转
    private final double MAX_ALIGN_POWER = 1.0;    // 自动对齐时的最大旋转功率（可调）

    public void autoShootBall(){
        shooter.setVelocity(Math.max(shooterVelocity,500));
        shooter.openGate();
        intake.stop();
        drivetrain.autoRotatePower = 0.0;
        double Vel1 = Velocity1;
        double Vel2 = Velocity2;
        sleep(300);
        //autoAlign()

        while(remainingShots > 0){
            transfer.pushOnce();
            //transfer.update();
            if(!transfer.isRunning()){
                remainingShots--;
                sleep(intertime);
            }

            if (remainingShots==2){
                shooter.setVelocity(shooterVelocity+Vel1);}
            if (remainingShots==1){
                shooter.setVelocity(shooterVelocity+Vel2);}
            if (remainingShots==0){
                shooter.setVelocity(shooterVelocity+Vel2+Vel1);}
        }
        sleep(400);
        intakeON = true;
        shooter.closeGate();
        shooter.setVelocity(500);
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
        limelight.pipelineSwitch(2);  // 切换到pipeline（0 为 AprilTag 或 neural detector）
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

            // X 切换射击模式
            if(transfer.ballcontain == 2){
                shooter.setVelocity(900);
                shooter.switchBaffle(hoodangle);
                waitForBeep();
            }
            if(transfer.ballcontain >= 3){
                shooter.setVelocity(shooterVelocity);
                shooter.switchBaffle(hoodangle);
                intakeON = false;
                waitForBeep();
            }
            boolean currentRB = gamepad1.right_bumper;
            boolean currentRB1 = gamepad2.right_bumper;
            boolean currentLB = gamepad1.left_bumper;

            averageDistance = vision.getSmoothedDistanceforRed();
            if (averageDistance <= 1.7){
                shooterVelocity = 1335;//0.505;
                intertime = 20;
                hoodangle = 0;
                Velocity1 = 50;
                Velocity2 = 800;
                LL = 120;
                //shooter.setVelocity(shooterVelocity);
            }
            if (averageDistance <= 2.1){
                shooterVelocity = 1300;//0.505;
                intertime = 20;
                hoodangle = 0.05;
                Velocity1 = 50;
                Velocity2 = 1000;
                LL = 120;
                //shooter.setVelocity(shooterVelocity);
            }else if (averageDistance > 2.1 && averageDistance <= 2.65){
                shooterVelocity = 1480;//0.45;
                intertime = 20;
                hoodangle = 0.5;
                Velocity1 = 100;
                Velocity2 = 1000;
                LL = 100;
                //shooter.setVelocity(shooterVelocity);
                //800
            }else if (averageDistance > 2.65 && averageDistance <= 3.1){//gamepad1.a  || gamepad2.a
                shooterVelocity = 1580;
                intertime = 20;//0.40;
                hoodangle = 0.5;
                Velocity1 = 300;
                Velocity2 = 1000;
                LL = 80;
                //shooter.setVelocity(shooterVelocity);
                //intakeON = false;
            }else if (averageDistance > 3.1 && averageDistance <= 3.85){
                shooterVelocity = 1980;
                intertime = 300;//0.40;
                hoodangle = 0.85;
                Velocity1 = 200;
                Velocity2 = 300;
                LL = 40;
            }else{
                shooterVelocity = 1950;
                intertime = 300;//0.40;
                hoodangle = 0.7;
                Velocity1 = 200;
                Velocity2 = 300;
                LL = 40;
            }

            if (gamepad1.right_trigger >= 0.5 || gamepad2.right_trigger >= 0.5 || transfer.ballcontain >= 3){
                if (result != null && result.isValid()) {
                    double tx = result.getTx();  // 水平偏移角度（负=目标在左，正=目标在右）

                    if (Math.abs(tx) > ALIGN_TOLERANCE) {
                        // 简单比例控制：tx 越大，转得越快
                        // 注意负号方向：tx > 0 时目标在右，需要向右转（取决于你的坐标系）
                        double rotatePower = - tx / LL;  // 30 是经验值，可在 FTC Dashboard 调小变快、调大变慢
                        rotatePower = Math.max(-MAX_ALIGN_POWER, Math.min(MAX_ALIGN_POWER, rotatePower));
                        if(rotatePower <= 0.05 && rotatePower > 0.02){
                            rotatePower = 0.05;
                        }else if(rotatePower >= -0.05 && rotatePower < -0.02){
                            rotatePower = -0.05;
                        }else if(rotatePower<0.02 && rotatePower > -0.02){
                            rotatePower = 0;
                        }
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
            telemetry.addData("AvgDis", averageDistance);
            telemetry.update();
            sleep(10);
        }
    }
}