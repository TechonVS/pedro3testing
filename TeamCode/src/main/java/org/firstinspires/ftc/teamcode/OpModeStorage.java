package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

@Configurable
public class OpModeStorage {
    boolean isAutoDrive = true;
    public static double kp = 0.0042;
    public static double ks = 0.06;
    public static double kv = 0.0003985;
    //sotm
    public static double kt = 0.5;
    @IgnoreConfigurable
    public static Alliance alliance = Alliance.BLUE;
    @IgnoreConfigurable
    static PoseFactory p = PoseFactory.degrees();
    @IgnoreConfigurable
    public static Pose pose = p.of(56, 8, 90);



    public void setIfAutoDrive(boolean isAutoDrive){
        this.isAutoDrive = isAutoDrive;
    }
    public Alliance getAlliance() {
        return alliance;
    }
    public Pose getPose(){return pose;}

}
