package teamcode.subsystem;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.gamepad.GamepadManager;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

@Configurable
public class SuperDrivetrain {
    private DcMotorEx leftFront = null;
    private DcMotorEx leftBack = null;
    private DcMotorEx rightFront = null;
    private DcMotorEx rightBack = null;
    public GoBildaPinpointDriver pinPoint;
    private double theta, power, turn, realTheta;
    private double headingError = 0.0, currentHeading = 0.0, lastHeadingError = 0.0, headingCorrection = 0.0;
    public static double KP = 1.3, KD = 0.12;
    private ElapsedTime dt = new ElapsedTime();

    public void init (HardwareMap hardwareMap) {
        pinPoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        leftFront = hardwareMap.get(DcMotorEx.class, "front_left_drive");
        rightFront = hardwareMap.get(DcMotorEx.class, "front_right_drive");
        leftBack = hardwareMap.get(DcMotorEx.class, "back_left_drive");
        rightBack = hardwareMap.get(DcMotorEx.class, "back_right_drive");

        rightFront.setDirection(DcMotorEx.Direction.REVERSE);
        rightBack.setDirection(DcMotorEx.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        pinPoint.setOffsets(94, -90, DistanceUnit.MM);
        pinPoint.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        pinPoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinPoint.resetPosAndIMU();
    }

    public void drive(Gamepad gamepad, double powerScale) {
        double y = -gamepad.left_stick_y, x = gamepad.left_stick_x, rx = gamepad.right_stick_x * 0.85;
        leftFront.setPower((y + x + rx) * powerScale);
        leftBack.setPower((y - x + rx) * powerScale);
        rightFront.setPower((y - x - rx) * powerScale);
        rightBack.setPower((y + x - rx) * powerScale);
    }

    public void drive(GamepadManager gamepad, double powerScale) {
        double y = -gamepad.getLeftStickY(), x = gamepad.getLeftStickX(), rx = gamepad.getRightStickX() * 0.85;
        leftFront.setPower((y + x + rx) * powerScale);
        leftBack.setPower((y - x + rx) * powerScale);
        rightFront.setPower((y - x - rx) * powerScale);
        rightBack.setPower((y + x - rx) * powerScale);
    }

    public double getHeading() {
        return pinPoint.getPosition().getHeading(AngleUnit.DEGREES);
    }

    public void driveFieldOriented(Gamepad gamepad, boolean aim, double target) {
        pinPoint.update();
        currentHeading = (pinPoint.getHeading(AngleUnit.RADIANS) + Math.PI) % (Math.PI * 2) - Math.PI;

        double inputX = gamepad.left_stick_x;
        double inputY = -gamepad.left_stick_y;
        double rx = -gamepad.right_stick_x * 0.9; // invert to fix manual turn direction

        // field-centric: rotate by -heading so sticks are field-fixed
        double cosH = Math.cos(-currentHeading);
        double sinH = Math.sin(-currentHeading);
        double rotX = inputX * cosH - inputY * sinH;
        double rotY = inputX * sinH + inputY * cosH;

        headingError = AngleUnit.normalizeRadians(Math.toRadians(target) - currentHeading);
        double derivative = (headingError - lastHeadingError) / Math.max(dt.seconds(), 0.001);
        headingCorrection = headingError * KP + derivative * KD;
        headingCorrection = Math.max(-0.5, Math.min(0.5, headingCorrection));
        dt.reset();
        lastHeadingError = headingError;

        if (aim && Math.abs(headingError) > Math.toRadians(0.5)) {
            turn = headingCorrection;
        } else {
            turn = rx;
            lastHeadingError = headingError;
            dt.reset();
        }

        double frontLeft  = rotY + rotX + turn;
        double frontRight = rotY - rotX - turn;
        double backLeft   = rotY - rotX + turn;
        double backRight  = rotY + rotX - turn;

        double max = Math.max(1.0, Math.max(Math.abs(frontLeft),
                Math.max(Math.abs(frontRight), Math.max(Math.abs(backLeft), Math.abs(backRight)))));

        leftFront.setPower(frontLeft / max);
        rightFront.setPower(frontRight / max);
        leftBack.setPower(backLeft / max);
        rightBack.setPower(backRight / max);
    }

    public Pose2D getPosition() {
        pinPoint.update();
        return pinPoint.getPosition();
    }
}
