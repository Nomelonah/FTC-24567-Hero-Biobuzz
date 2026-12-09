package org.firstinspires.ftc.teamcode.minnie.opmodes.teleop;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
@TeleOp(name = "不运行自动练习程序", group = "Minnie")
public class MinnieTeleOpPractice extends MinnieTeleOpBase {
    @Override protected boolean inheritAutoPose() {return false;}
    // Both TeleOps share the upper-Hive correction in MinnieTeleOpBase.
    @Override protected boolean defaultAimEnabled() { return true; }
}
