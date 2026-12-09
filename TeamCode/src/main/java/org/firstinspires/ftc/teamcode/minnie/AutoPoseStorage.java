package org.firstinspires.ftc.teamcode.minnie;

import com.pedropathing.math.Pose;

/** 同一RC进程内的Auto→TeleOp位置交接；重启App后自动失效。 */
public final class AutoPoseStorage {
    private static Pose pose;
    private static boolean redAlliance;
    private AutoPoseStorage() { }

    public static synchronized void save(Pose value, boolean red) {
        if (value == null || !Double.isFinite(value.x())
                || !Double.isFinite(value.y()) || !Double.isFinite(value.heading())) {
            clear();
            return;
        }
        pose = new Pose(value.x(), value.y(), value.heading());
        redAlliance = red;
    }

    /** 只允许同联盟读取一次；错误联盟记录也清除，避免下一次误用。 */
    public static synchronized Pose consume(boolean red) {
        Pose result = pose != null && redAlliance == red ? pose : null;
        clear();
        return result;
    }

    public static synchronized void clear() {
        pose = null; // 无有效记录，不把0°当作已校准的角度。
        redAlliance = false;
    }
}
