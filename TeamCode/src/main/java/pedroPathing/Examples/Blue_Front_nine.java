package pedroPathing.Examples;

import static android.os.SystemClock.sleep;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import pedroPathing.Constants.Constants;
import teamcode.subsystem.AutoVision;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.Shooter;
import teamcode.subsystem.Transfer;

/// 加结束
@Autonomous
public class Blue_Front_nine extends OpMode {
    ///加
    private int tagID = 3;
    private int RID = 3;
    private boolean transfer1 = false;
    private Drivetrain drivetrain;
    private Intake intake;
    private Shooter shooter;
    private Transfer transfer;
    private AutoVision autovision;
    private boolean lastRBState = false;
    private boolean lastLBState = false;
    private boolean shooterON = true;
    private boolean intakeON = false;
    private boolean transferAuto = true;
    private int DEBOUNCE_TIME = 200;
    private boolean isStopRequested =false;
    public int remainingShots = 0;
    public int remainingTurns = 0;
    public double shooterPower = 0;

    private boolean readyToGo = false;
    ///加结束
    private Follower follower;
    private Timer pathTimer, actionTimer, OpmodeTimer;
    private int pathState;

    public PathChain Path1;//扫tag
    public PathChain Path2;//发射
    public PathChain Path3;//到一号位
    public PathChain Path4;//吸一号球
    public PathChain Path5;//回发射位置，发射
    public PathChain Path6;//到二号位
    public PathChain Path7;//吸二号球
    public PathChain Path8;//吸二号球
    public PathChain Path9;//结束
    public PathChain Path10;//吸一号球继续
    public PathChain Path11;//吸二号球继续
    public PathChain Path12;//到发射位，发射
    public PathChain Path13;//到发射位，发射



    private void autoShootBall(){
        shooter.setPower(Math.max(shooterPower,0.40));
        shooter.openGate();
        intake.stop();
        sleep(300);
        //autoAlign()
        while(remainingShots > 0){
            transfer.pushOnce();
            //transfer.update();
            if(!transfer.isRunning()){
                remainingShots--;
                sleep(1000);
            }
        }
        sleep(400);
        intakeON = true;
        shooter.closeGate();
        shooter.setPower(0.20);
        shooterON = false;
    }
    private void autoTransfer(int position){
        shooter.setPower(shooterPower-0.30);
        if(tagID <= 3){
            if(tagID == 0){RID = 2;}
            else if(tagID == 1){RID = 1;}
            else if(tagID == 2){RID = 0;}
            remainingTurns = RID - position;
            if(remainingTurns<0){remainingTurns+=3;}
            if(remainingTurns>=3){remainingTurns-=3;}

            while(remainingTurns > 0){
                transfer.pushOnce();
                //transfer.update();
                if(!transfer.isRunning()){
                    remainingTurns--;
                    sleep(10);
                }
            }
            shooter.setPower(shooterPower+0.02);
        }
    }


    private void buildPath() {
        Path1 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(144-115.239, 129.620),
                                new Pose(144-95.934, 120.164),
                                new Pose(144-87.267, 105.981)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180-217+360), Math.toRadians(180-53.5+4))
                .build();

        Path2 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(144-87.267, 105.981),
                                new Pose(144-87.267, 91.995),
                                new Pose(144-95.343, 85.000)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180-53.5+4), Math.toRadians(180))
                .build();

        Path3 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-95.343, 85.000), new Pose(144-107.951, 85.000))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        Path4 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-107.951, 85.000), new Pose(144-115.239, 85.000))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        Path5 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-115.239, 85.000), new Pose(144-122.331, 85.000))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        Path6 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(144-122.331, 85.000),
                                new Pose(144-91.995, 90.813),
                                new Pose(144-85.691, 104.011)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(140))
                .build();

        Path7 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(144-85.691, 104.011),
                                new Pose(144-82.539, 75.841),
                                new Pose(144-89.040, 66.386)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(140), Math.toRadians(180))
                .build();

        Path8 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-89.040, 66.386), new Pose(144-97.116, 62.052))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        Path9 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-97.116, 62.052), new Pose(144-105.193, 62.052))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        Path10 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-105.193, 62.052), new Pose(144-124.498-3, 62.052))
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(180))
                .build();

        Path11 = follower
                .pathBuilder()
                .addPath(
                        new BezierCurve(
                                new Pose(144-124.498-3, 62.052),
                                new Pose(144-94.161, 63.825),
                                new Pose(144-83.918, 102.041)
                        )
                )
                .setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(150))
                .build();

        Path12 = follower
                .pathBuilder()
                .addPath(
                        new BezierLine(new Pose(144-83.918, 102.041), new Pose(144-111.866, 77.977))
                )
                .setLinearHeadingInterpolation(Math.toRadians(140), Math.toRadians(180))
                .build();
    }



    public void autonomousPathUpdate(){
        switch (pathState){
            /*
            case 0:
                shooterPower = 0.43;
                shooter.setPower(shooterPower);
                follower.followPath(Path1);
                setPathState(1);
                break;

            case 1:
                if(!follower.isBusy()){
                    follower.followPath(Path2);
                    setPathState(2);
                }
                break;
            case 2:
                if(!follower.isBusy()){
                    follower.followPath(Path3);
                    setPathState(3);
                }
                break;
            case 3:
                if(!follower.isBusy()){
                    follower.followPath(Path4);
                    setPathState(4);
                }
                break;
            case 4:
                if(!follower.isBusy()){
                    follower.followPath(Path5);
                    setPathState(5);
                }
                break;
            case 5:
                if(!follower.isBusy()){
                    follower.followPath(Path6);
                    setPathState(6);
                }
                break;
            case 6:
                if(!follower.isBusy()){
                    follower.followPath(Path7);
                    setPathState(7);
                }
                break;
            case 7:
                if(!follower.isBusy()){
                    follower.followPath(Path8);
                    setPathState(8);
                }
                break;
            case 8:
                if(!follower.isBusy()){
                    follower.followPath(Path9);
                    setPathState(9);
                }
                break;
            case 9:
                if(!follower.isBusy()){
                    follower.followPath(Path10);
                    setPathState(10);
                }
                break;
            case 10:
                if(!follower.isBusy()){
                    follower.followPath(Path11);
                    setPathState(11);
                }
                break;
            case 11:
                if(!follower.isBusy()){
                    follower.followPath(Path12);
                    setPathState(-1);
                }
                break;
            */


            case 0 :
                follower.followPath(Path1);
                /// 准备
                shooterPower = 0.45;
                shooter.setPower(shooterPower);
                intake.stop();
                setPathState(2);
                break;

            case 2 ://第一次发射
                shooterON = true;
                if(!follower.isBusy() ){
                    autoTransfer(0);
                    shooter.setPower(shooterPower+0.05);
                    sleep(2000);
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(3);
                    break;
                }

            case 3:
                if(!shooterON) {
                    follower.followPath(Path2);
                    setPathState(4);
                }
                break;


            case 4 :
                if(!follower.isBusy()){
                    follower.followPath(Path3);
                    setPathState(5);
                }
                break;


            case 5 :
                if(!follower.isBusy()){
                    follower.followPath(Path4);
                    setPathState(6);
                }
                break;

            case 6 :
                if(!follower.isBusy()){
                    follower.followPath(Path5);
                    setPathState(7);
                }
                break;

            case 7 :
                if(!follower.isBusy()){
                    /// 准备
                    shooterPower = 0.45;
                    shooter.setPower(shooterPower);
                    ///
                    follower.followPath(Path6);
                    setPathState(9);
                }
                break;

            case 9://第二次发射
                intake.stop();
                shooterON = true;
                if(!follower.isBusy() ){
                    autoTransfer(0);
                    shooter.setPower(shooterPower+0.05);
                    sleep(2000);
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(10);
                    break;
                }

            case 10:
                if(!shooterON){
                    follower.followPath(Path7);
                    setPathState(11);
                }
                break;

            case 11 :
                if(!follower.isBusy()) {
                    follower.followPath(Path8);
                    setPathState(12);
                }
                break;

            case 12 :
                if(!follower.isBusy()) {
                    follower.followPath(Path9);
                    setPathState(13);
                }
                break;

            case 13 :
                if(!follower.isBusy()) {
                    follower.followPath(Path10);
                    setPathState(14);
                }
                break;

            case 14 :
                if(!follower.isBusy()) {
                    shooterPower = 0.45;
                    shooter.setPower(shooterPower);

                    follower.followPath(Path11);
                    setPathState(16);
                }
                break;

            case 16 ://第三次发射
                intake.stop();
                shooterON = true;
                if(!follower.isBusy() ){
                    autoTransfer(1);
                    shooter.setPower(shooterPower+0.05);
                    sleep(1950);
                    if (remainingTurns == 0 &&!transfer.isRunning()){
                        remainingShots = 3;
                        autoShootBall();
                    }
                }
                if(!shooterON) {
                    setPathState(17);
                    break;
                }

            case 17 :
                if(!shooterON) {
                    follower.followPath(Path12);
                    setPathState(-1);
                }
                break;

        }
    }

    public void setPathState(int pstate) {
        pathState = pstate;
        pathTimer.resetTimer();
    }

    @Override
    public void loop() {
        follower.update();
        autonomousPathUpdate();
        /// 加
        if(intakeON) {//intake 开关
            if(!gamepad1.left_bumper){intake.autoballintake();}
            else{intake.ballouttake();}
        } else if(gamepad1.left_bumper){
            intake.ballouttake();
        } else {
            intake.stop();
        }

        telemetry.addData("Path State",pathState);
        telemetry.addData("x",follower.getPose().getX());
        telemetry.addData("y",follower.getPose().getY());
        telemetry.addData("Heading",follower.getPose().getHeading());
        telemetry.addData("Tag ID",tagID+21);
        telemetry.update();
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        OpmodeTimer = new Timer();
        OpmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(144-116.81532147742818, 131.98358413132695, Math.toRadians(180-217+360)));
        buildPath();
        drivetrain = new Drivetrain(
                hardwareMap.get(DcMotor.class, "front_left_drive"),
                hardwareMap.get(DcMotor.class, "front_right_drive"),
                hardwareMap.get(DcMotor.class, "back_left_drive"),
                hardwareMap.get(DcMotor.class, "back_right_drive"),
                hardwareMap.get(IMU.class, "imu"));

        intake   = new Intake(hardwareMap.get(DcMotor.class, "intake_motor"),
                hardwareMap.get(Servo.class, "servo1"),
                hardwareMap.get(Servo.class, "servo2"));

        shooter  = new Shooter(hardwareMap.get(DcMotorEx.class, "shooter_motor1"),
                hardwareMap.get(DcMotorEx.class, "shooter_motor2"),
                hardwareMap.get(Servo.class, "gate_servo"),
                hardwareMap.get(Servo.class, "baffle_servo"));

        transfer = new Transfer(hardwareMap.get(DcMotor.class, "transfer_motor"),
                hardwareMap.get(DigitalChannel.class, "switch1"),
                hardwareMap.get(DigitalChannel.class, "switch2"),
                gamepad2.dpad_left);

        autovision   = new AutoVision(hardwareMap.get(Limelight3A.class, "limelight"));
    }

    @Override
    public void start(){

        OpmodeTimer.resetTimer();

        shooter.closeGate();

        setPathState(0);

        new Thread(() -> {
            while (!isStopRequested) {  // 使用 !isStopRequested() 检查 OpMode 是否活跃
                transfer.transferBall1(gamepad2.dpad_right, shooterON);
                sleep(20);  // 每 20ms 休眠一次
            }
        }).start();
        new Thread(() -> {
            while (!isStopRequested) {  // 使用 !isStopRequested() 检查 OpMode 是否活跃
                tagID = Math.min(autovision.getID(),tagID);
                sleep(20);  // 每 20ms 休眠一次
            }
        }).start();
    }
    @Override
    public void stop(){
        isStopRequested = true;
    }
}