package teamcode.common;
import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;

//未测试 未使用
@Configurable
public class panelsConst {
    public static double SHOOTER_KS = 0.06;
    public static double SHOOTER_KV = 0.000365;
    public static double SHOOTER_KP = 32;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.95;
    public static double SHOOTER_KF = 12.5;
    public static Pose TELE_START = new Pose(72,72, 180);

    public static Pose BLUE_GOAL = new Pose(8, 138);

}
