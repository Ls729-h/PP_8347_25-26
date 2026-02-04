package pedroPathing.Constants;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {


    public static FollowerConstants followerConstants = new FollowerConstants()
            .mass(10.7)
            .forwardZeroPowerAcceleration(-29.59133721823157)
            .lateralZeroPowerAcceleration(-60.62460021554874)
            //drive
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.015,0.0,0.0025,0.6,0.0))
            .secondaryDrivePIDFCoefficients(new FilteredPIDFCoefficients(0.007,0.0,0.0,0.6,0.0))
            //trans
            .translationalPIDFCoefficients(new PIDFCoefficients(0.15,0.0,0.025,0.0))
            .secondaryTranslationalPIDFCoefficients(new PIDFCoefficients(0.1,0.0,0.01,0.0))
            //heading
            .headingPIDFCoefficients(new PIDFCoefficients(1.3,0.0,0.1,0.0))
            .secondaryHeadingPIDFCoefficients(new PIDFCoefficients(0.85,0.0,0.075,0.0))
            .centripetalScaling(0.0005)
            ;


    public static PathConstraints pathConstraints = new PathConstraints(
            0.99,
            100,
            2.5,
            0.5);
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .rightFrontMotorName("front_right_drive")
            .rightRearMotorName("back_right_drive")
            .leftRearMotorName("back_left_drive")
            .leftFrontMotorName("front_left_drive")
            .leftFrontMotorDirection(DcMotorEx.Direction.REVERSE)
            .leftRearMotorDirection(DcMotorEx.Direction.REVERSE)
            .rightFrontMotorDirection(DcMotorEx.Direction.FORWARD)
            .rightRearMotorDirection(DcMotorEx.Direction.FORWARD)
            .xVelocity(81.43250617079848)
            .yVelocity(66.63503187284695);


    public static PinpointConstants localizerConstants = new PinpointConstants()
            .forwardPodY(+94)//86.6
            .strafePodX(-90)
            .distanceUnit(DistanceUnit.MM)
            .hardwareMapName("pinpoint")
            //.customEncoderResolution(19)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)//
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);
    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .pathConstraints(pathConstraints)
                .mecanumDrivetrain(driveConstants)
                .pinpointLocalizer(localizerConstants)
                .build();
    }
}

