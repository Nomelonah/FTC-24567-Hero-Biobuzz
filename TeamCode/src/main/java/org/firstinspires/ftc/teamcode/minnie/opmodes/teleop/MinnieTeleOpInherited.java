package org.firstinspires.ftc.teamcode.minnie.opmodes.teleop;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp(name = "比赛上场程序", group = "Minnie")
public class MinnieTeleOpInherited extends MinnieTeleOpBase {
    @Override protected boolean inheritAutoPose() {return true;}
    @Override protected boolean defaultAimEnabled() { return true; }
}
