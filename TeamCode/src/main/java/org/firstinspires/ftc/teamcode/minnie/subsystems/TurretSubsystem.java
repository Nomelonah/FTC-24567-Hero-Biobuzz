package org.firstinspires.ftc.teamcode.minnie.subsystems;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.minnie.RobotConstants;
import org.firstinspires.ftc.teamcode.minnie.hardware.RobotHardware;

/**
 * Minnie turret: servo 0.5 faces rear. Valid relative angle: -90..+90 degrees.
 * Positive angle rotates CCW toward robot right; servo increases from 0.5.
 * Invalid/dead-zone targets HOLD the last safe servo command and light LED red.
 */
public class TurretSubsystem {
    public enum AimStatus { OFF, TRACKING, OUT_OF_RANGE, INVALID_POSE }
    private final RobotHardware robot;
    private double position;
    private double relativeDeg = Double.NaN;
    private AimStatus status = AimStatus.OFF;
    private boolean canAimAtTarget = false;

    public TurretSubsystem(RobotHardware robot) {
        this.robot = robot;
        center();
    }

    private static double clamp(double x, double lo, double hi) {
        return Math.max(lo, Math.min(hi, x));
    }
    private void updateLed() {
        if (robot.led != null) {
            robot.led.setPosition(canAimAtTarget
                    ? RobotConstants.LED_GREEN_POS : RobotConstants.LED_RED_POS);
        }
    }
    private void setStatus(AimStatus newStatus) {
        status = newStatus;
        canAimAtTarget = newStatus == AimStatus.TRACKING;
        updateLed();
    }
    public void center() {
        setPosition(RobotConstants.TURRET_CENTER_POS);
        setStatus(AimStatus.OFF);
    }
    public void setPosition(double requested) {
        if (!Double.isFinite(requested)) return;
        position = clamp(requested, RobotConstants.TURRET_MIN_POS, RobotConstants.TURRET_MAX_POS);
        robot.turret.setPosition(position);
    }
    public void manualStep(double delta) {
        setPosition(position + delta);
        setStatus(AimStatus.OFF); // no validated target, red rather than falsely indicating ready
    }
    /**
     * Unified High/Low Hive aiming used by all Minnie TeleOps and the 4-12 Auto.
     * Uses measured Pose (not a fixed servo position).
     * Each Hive uses its own angular trim.
     * Actual servo reachability and LED status are checked AFTER calibration.
     */
    public void aimHive(Pose pose) {
        if (pose == null || !Double.isFinite(pose.y())) {
            relativeDeg = Double.NaN;
            setStatus(AimStatus.INVALID_POSE);
            return;
        }
        boolean upper = pose.y() >= RobotConstants.FIELD_SPLIT_Y;
        aim(pose,
                upper ? RobotConstants.HIVE2_X : RobotConstants.HIVE1_X,
                upper ? RobotConstants.HIVE2_Y : RobotConstants.HIVE1_Y,
                upper ? RobotConstants.HIVE2_AIM_TRIM_DEG : RobotConstants.HIVE1_AIM_TRIM_DEG);
    }

    /** Original zero-trim aim API: unchanged for Minnie autonomous programs. */
    public void aim(Pose pose, double goalX, double goalY) {
        aim(pose, goalX, goalY, 0.0);
    }

    /**
     * Aim at a field target with an optional angular calibration (degrees).
     * This trims the relative turret angle, NOT servo center position 0.5.
     * Apply calibration before dead-zone checks so LED and feed readiness agree.
     */
    public void aim(Pose pose, double goalX, double goalY, double aimTrimDeg) {
        if (pose == null || !Double.isFinite(pose.x()) || !Double.isFinite(pose.y())
                || !Double.isFinite(pose.heading()) || !Double.isFinite(goalX)
                || !Double.isFinite(goalY) || !Double.isFinite(aimTrimDeg)
                || RobotConstants.TURRET_HALF_RANGE_DEG <= 0) {
            relativeDeg = Double.NaN;
            setStatus(AimStatus.INVALID_POSE);
            return;
        }
        double h = pose.heading();
        double x = pose.x() + RobotConstants.TURRET_FORWARD_IN * Math.cos(h)
                - RobotConstants.TURRET_LEFT_IN * Math.sin(h);
        double y = pose.y() + RobotConstants.TURRET_FORWARD_IN * Math.sin(h)
                + RobotConstants.TURRET_LEFT_IN * Math.cos(h);
        double dx = goalX - x, dy = goalY - y;
        if (Math.hypot(dx, dy) < 0.01) {
            relativeDeg = Double.NaN;
            setStatus(AimStatus.INVALID_POSE);
            return;
        }
        double angle = Math.atan2(dy, dx) - (h + Math.PI);
        // [-180,180], where +180 is the same forward direction as -180.
        double rawRelativeDeg = Math.toDegrees(Math.atan2(Math.sin(angle), Math.cos(angle)));
        // Wrap the calibrated angle to [-180, 180] without losing sign across +/-180.
        double calibratedRad = Math.toRadians(rawRelativeDeg + aimTrimDeg);
        relativeDeg = Math.toDegrees(Math.atan2(Math.sin(calibratedRad), Math.cos(calibratedRad)));
        if (relativeDeg >= 180.0 - 1e-7) relativeDeg = -180.0;

        // Same 90-degree angular range on BOTH sides of servo center.
        // Center=0.5, +90=>1.0, -90=>0.0 when SERVO_SIGN=+1.
        double target = RobotConstants.TURRET_CENTER_POS
                + RobotConstants.TURRET_SERVO_SIGN * relativeDeg
                / (2.0 * RobotConstants.TURRET_HALF_RANGE_DEG);
        if (Math.abs(relativeDeg) > RobotConstants.TURRET_HALF_RANGE_DEG + 1e-7
                || !Double.isFinite(target)
                || target < RobotConstants.TURRET_MIN_POS - 1e-7
                || target > RobotConstants.TURRET_MAX_POS + 1e-7) {
            setStatus(AimStatus.OUT_OF_RANGE);
            return; // hold position; green only when target reachable
        }
        setPosition(target);
        setStatus(AimStatus.TRACKING);
    }
    public void disableAim() { setStatus(AimStatus.OFF); }
    public AimStatus getStatus() { return status; }
    public boolean canAimAtTarget() { return canAimAtTarget; }
    public double getPosition() { return position; }
    public double getRelativeDeg() { return relativeDeg; }
}
