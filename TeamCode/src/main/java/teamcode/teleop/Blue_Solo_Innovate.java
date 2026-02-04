package teamcode.teleop;

import static teamcode.common.panelsConst.BLUE_GOAL;
import static teamcode.common.panelsConst.TELE_START;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

import teamcode.subsystem.Intake;
import teamcode.subsystem.SuperDrivetrain;
import teamcode.subsystem.SuperShooter;
import teamcode.subsystem.Transfer;
@TeleOp(name = "Blue_Solo_Innovate")
public class Blue_Solo_Innovate extends LinearOpMode {
    private final SuperDrivetrain drivetrain = new SuperDrivetrain();
    private Intake intake;
    private SuperShooter shooter;
    private Transfer transfer;
    private JoinedTelemetry joinedTelemetry;

    private boolean aimBlue = true;
    private boolean shooterEnabled = false;
    private boolean firing = false;
    private int queuedShots = 0;
    private int shotsFired = 0;
    private final ElapsedTime shotTimer = new ElapsedTime();

    private double targetX = BLUE_GOAL.getX();
    private double targetY = BLUE_GOAL.getY();
    private double targetHeadingDeg = 90;

    private double shooterVelocity = 0;
    private double hoodAngle = 0.5;
    private double shooterVelTrim = 0;
    private double hoodTrim = 0;
    private double velocityTrim1 = 0;
    private double velocityTrim2 = 0;
    // minimal delay between transfer pushes (ms) to let feeder settle
    private int intertimeMs = 200;

    private double distanceInches = 0;
    private double distanceMeters = 0;
    private static final double FIELD_SIZE = 144.0;

    @Override
    public void runOpMode() {
        drivetrain.init(hardwareMap);

        intake = new Intake(
                hardwareMap.get(DcMotor.class, "intake_motor"),
                hardwareMap.get(Servo.class, "servo1"),
                hardwareMap.get(Servo.class, "servo2"));

        shooter = new SuperShooter(
                hardwareMap.get(DcMotorEx.class, "shooter_motor1"),
                hardwareMap.get(DcMotorEx.class, "shooter_motor2"),
                hardwareMap.get(Servo.class, "gate_servo"),
                hardwareMap.get(Servo.class, "baffle_servo"));

        transfer = new Transfer(
                hardwareMap.get(DcMotor.class, "transfer_motor"),
                hardwareMap.get(DigitalChannel.class, "switch1"),
                hardwareMap.get(DigitalChannel.class, "switch2"),
                gamepad1.dpad_left);

        shooter.closeGate();

        joinedTelemetry = new JoinedTelemetry(telemetry, PanelsTelemetry.INSTANCE.getFtcTelemetry());
        telemetry.addData(">", "INITIALIZED! Press 'Start' button to begin");
        telemetry.update();

        waitForStart();

        drivetrain.pinPoint.setPosition(new Pose2D(
                DistanceUnit.INCH, TELE_START.getX(), TELE_START.getY(), AngleUnit.DEGREES, TELE_START.getHeading()));

        while (opModeIsActive()) {
            Pose2D current = drivetrain.getPosition();
            targetHeadingDeg = Math.toDegrees(Math.atan2(
                    targetY - current.getY(DistanceUnit.INCH),
                    targetX - current.getX(DistanceUnit.INCH)));
            distanceInches = Math.hypot(
                    targetY - current.getY(DistanceUnit.INCH),
                    targetX - current.getX(DistanceUnit.INCH));
            distanceMeters = distanceInches * 0.0254;

            drivetrain.driveFieldOriented(gamepad1, shooterEnabled, targetHeadingDeg);

            maintainShooterAutoByDistance();
            processShotQueue();

            handleAllianceSwap();
            handleResetPose();
            handleShooterToggle();
            handleIntakeControl();
            handleShootQueue();

            transfer.transferBall(gamepad1.dpad_right || gamepad2.dpad_right, firing);
            transfer.update();

            pushTelemetry(current);
            sleep(10);
        }
    }

    private void handleAllianceSwap() {
        if (gamepad1.crossWasPressed()) {
            aimBlue = !aimBlue;
            if (aimBlue) {
                targetX = BLUE_GOAL.getX();
                targetY = BLUE_GOAL.getY();
            } else {
                targetX = FIELD_SIZE - BLUE_GOAL.getX();
                targetY = FIELD_SIZE - BLUE_GOAL.getY();
            }
        }
    }

    private void handleResetPose() {
        if (gamepad1.startWasPressed()) {
            drivetrain.pinPoint.resetPosAndIMU();
            drivetrain.pinPoint.setPosition(new Pose2D(
                    DistanceUnit.INCH, TELE_START.getX(), TELE_START.getY(), AngleUnit.DEGREES, TELE_START.getHeading()));
        }
    }

    private void handleShooterToggle() {
        if (gamepad1.leftBumperWasPressed() || gamepad2.leftBumperWasPressed()) {
            shooterEnabled = !shooterEnabled;
            firing = false;
            queuedShots = 0;
            shotsFired = 0;
            shooter.closeGate();
        }
    }

    private void handleIntakeControl() {
        boolean intakeIn = gamepad1.right_trigger > 0.05 || gamepad2.right_trigger > 0.05;
        boolean intakeOut = gamepad1.left_trigger > 0.05 || gamepad2.left_trigger > 0.05;

        if (intakeIn) {
            intake.ballintake();
        } else if (intakeOut) {
            intake.ballouttake();
        } else if (!firing && queuedShots == 0 && !shooterEnabled) {
            intake.stop();
        }
    }

    private void handleShootQueue() {
        if (shooterEnabled && (gamepad1.rightBumperWasPressed() || gamepad2.rightBumperWasPressed())) {
            queuedShots = Math.min(3, queuedShots + 1);
        }
        // trims
        if (gamepad1.dpad_up) hoodTrim += 0.003;
        if (gamepad1.dpad_down) hoodTrim -= 0.003;
        if (gamepad1.dpadLeftWasPressed()) shooterVelTrim -= 20;
        if (gamepad1.dpadRightWasPressed()) shooterVelTrim += 20;
    }

    private void maintainShooterAutoByDistance() {
        if (shooterEnabled) {
            // Distance-fit shooter & hood, then apply user trims
            double baseVel = SuperShooter.f(0.0365664, -1.25152, 1268.642, distanceInches);
            double baseAng = SuperShooter.f(0, 0.00750010, -0.401965, distanceInches);
            shooterVelocity = Range.clip(baseVel + shooterVelTrim, 750, 1980);
            hoodAngle = Range.clip(baseAng + hoodTrim, 0.05, 0.95);

            shooter.setShooter(shooterVelocity);
            shooter.switchBaffle(hoodAngle);
            shooter.openGate(); // gate stays open while armed
        } else {
            shooter.setShooter(0);
            shooter.closeGate();
            shotsFired = 0;
        }
    }

    private void processShotQueue() {
        if (!shooterEnabled) {
            firing = false;
            queuedShots = 0;
            shotsFired = 0;
            return;
        }

        // Gate stays open while shooter is enabled; we only time the spacing between pushes
        if (firing) {
            if (shotTimer.milliseconds() > intertimeMs) {
                firing = false;
                if (queuedShots == 0) {
                    shotsFired = 0;
                }
            }
            return;
        }

        if (queuedShots <= 0) return;

        double targetVelForShot = shooterVelocity;
        int nextIndex = shotsFired + 1;
        if (nextIndex == 2) targetVelForShot += velocityTrim1;
        if (nextIndex >= 3) targetVelForShot += velocityTrim2;

        // wait until velocity settles near the target before firing
        if (Math.abs(shooter.getAverageVelocity() - targetVelForShot) > 60) {
            shooter.setShooter(targetVelForShot);
            return;
        }

        // First shot of a burst: set hood and open gate BEFORE spinning transfer to avoid jams
        if (shotsFired == 0) {
            shooter.switchBaffle(hoodAngle);
        }

        transfer.pushOnce();
        shotTimer.reset();
        firing = true;
        queuedShots--;
        shotsFired++;
    }

    private void pushTelemetry(Pose2D current) {
        joinedTelemetry.addData("ShooterEnabled", shooterEnabled);
        joinedTelemetry.addData("QueuedShots", queuedShots);
        joinedTelemetry.addData("Firing", firing);
        joinedTelemetry.addData("ShooterVelTarget", shooterVelocity);
        joinedTelemetry.addData("Motor1Velo", shooter.getMotor1Velocity());
        joinedTelemetry.addData("Motor2Velo", shooter.getMotor2Velocity());
        joinedTelemetry.addData("distanceInches", distanceInches);
        joinedTelemetry.addData("distanceMeters", distanceMeters);
        joinedTelemetry.addData("hoodAngle", hoodAngle);
        joinedTelemetry.addData("heading", current.getHeading(AngleUnit.DEGREES));
        joinedTelemetry.addData("targetHeading", targetHeadingDeg);
        joinedTelemetry.addData("headingError", targetHeadingDeg - current.getHeading(AngleUnit.DEGREES));
        joinedTelemetry.update();

        telemetry.addData("BallCount", transfer.ballcontain);
        telemetry.addData("Queue", queuedShots);
        telemetry.addData("Firing", firing);
        telemetry.update();
    }
}
