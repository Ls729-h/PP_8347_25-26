package pedroPathing.Examples;

import static android.os.SystemClock.sleep;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
///加
import pedroPathing.Constants.Constants;
import teamcode.subsystem.Drivetrain;
import teamcode.subsystem.Intake;
import teamcode.subsystem.Shooter;
import teamcode.subsystem.Transfer;
import teamcode.subsystem.Vision;
import teamcode.subsystem.AutoVision;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import teamcode.subsystem.*;
/// 加结束
@Autonomous
public class RoadTest extends OpMode {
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
    public PathChain Path14;//吸一号球继续
    public PathChain Path15;//吸二号球继续
    public PathChain Path16;//到发射位，发射
    public PathChain Path17;//到发射位，发射
    public PathChain Path18;//到发射位，发射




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
        Path1 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(116.725, 132.418),
                                new Pose(95.791, 120.769),
                                new Pose(90.817, 98.702)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(216.5), Math.toRadians(45))

                .build();

        Path2 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(90.817, 98.702),
                                new Pose(89.164, 85.937),
                                new Pose(97.556, 85.964)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(45), Math.toRadians(0))

                .build();

        Path3 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(97.556, 85.964),

                                new Pose(119.715, 86.117)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                .build();

        Path4 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(119.715, 86.117),
                                new Pose(97.451, 80.544),
                                new Pose(119.407, 73.195)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                .build();

        Path5 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(119.407, 73.195),

                                new Pose(90.763, 98.603)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(45))

                .build();

        Path6 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(90.763, 98.603),
                                new Pose(79.723, 59.624),
                                new Pose(95.240, 62.491)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(45), Math.toRadians(0))

                .build();

        Path7 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(95.240, 62.491),

                                new Pose(124.422, 62.117)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                .build();

        Path8 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(124.422, 62.117),
                                new Pose(97.230, 65.088),
                                new Pose(90.796, 98.505)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(45))

                .build();

        Path9 = follower.pathBuilder().addPath(
                        new BezierCurve(
                                new Pose(90.796, 98.505),
                                new Pose(75.443, 39.317),
                                new Pose(90.094, 38.205)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(45), Math.toRadians(0))

                .build();

        Path10 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(90.094, 38.205),

                                new Pose(122.645, 38.107)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(0))

                .build();

        Path11 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(122.645, 38.107),

                                new Pose(90.667, 98.765)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(0), Math.toRadians(45))

                .build();

        Path12 = follower.pathBuilder().addPath(
                        new BezierLine(
                                new Pose(90.667, 98.765),

                                new Pose(113.758, 70.121)
                        )
                ).setLinearHeadingInterpolation(Math.toRadians(45), Math.toRadians(0))

                .build();
    }



    public void autonomousPathUpdate(){
        switch (pathState){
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
                    setPathState(-1);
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
                    setPathState(12);
                }
                break;
            /*
            case 12:
                if(!follower.isBusy()){
                    follower.followPath(Path13);
                    setPathState(13);
                }
                break;
            case 13:
                if(!follower.isBusy()){
                    follower.followPath(Path14);
                    setPathState(14);
                }
                break;
            case 14:
                if(!follower.isBusy()){
                    follower.followPath(Path15);
                    setPathState(15);
                }
                break;
            case 15:
                if(!follower.isBusy()){
                    follower.followPath(Path16);
                    setPathState(16);
                }
                break;
            case 16:
                if(!follower.isBusy()){
                    follower.followPath(Path17);
                    setPathState(17);
                }
                break;
            case 17:
                if(!follower.isBusy()){
                    follower.followPath(Path18);
                    setPathState(18);
                }
                break;*/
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
        follower.setStartingPose(new Pose(116.72527472527473, 132.41758241758242, Math.toRadians(216.5)));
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