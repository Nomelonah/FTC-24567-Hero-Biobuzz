package org.firstinspires.ftc.teamcode.minnie.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.minnie.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.line;

/**
 * Minnie standalone park, PedroPathing 3.0.
 * Travel: (7.2, 135, 270 deg) -> (7.2, 120, 270 deg).
 * At the end, stop the four drive motors and save the actual Pose for
 * Minnie TeleOp - Auto Pose (red alliance flag = true).
 */
@Config
@Autonomous(name = "等待25秒停靠自动程序", group = "Minnie Auto")
public class MinnieParkAuto extends OpMode {

    public static double START_X = 7.2;
    public static double START_Y = 135.0;
    public static double START_HEADING_DEG = 270.0;

    public static double PARK_X = 7.2;
    public static double PARK_Y = 120.0;
    public static double PARK_HEADING_DEG = 270.0;

    // Change in code, Dashboard, or with gamepad1 D-pad UP/DOWN during INIT.
    public static double WAIT_BEFORE_DRIVE_SEC = 25.0;

    public static double PATH_SPEED_FRACTION = 0.50;
    public static double PATH_TIMEOUT_SEC = 8.0;

    // Stop slightly BEFORE the target Y to avoid overshoot and backing up.
    // For this specific north-to-south path, the target is reached when Y
    // is <= PARK_Y + STOP_EARLY_IN, assuming X is reasonably close.
    public static double STOP_EARLY_IN = 0.75;
    public static double STOP_X_TOLERANCE_IN = 2.0;

    private enum State { WAITING, DRIVING, COMPLETE, ERROR_STOP }
    private State state = State.WAITING;

    private Follower follower;
    private DcMotorEx leftFront, leftBack, rightFront, rightBack;
    private final ElapsedTime waitClock = new ElapsedTime();
    private final ElapsedTime driveClock = new ElapsedTime();
    private Pose lastValidPose;
    private String message = "";
    private double selectedWaitSeconds;
    private boolean previousDpadUp, previousDpadDown;

    private static Pose pose(double x, double y, double deg) {
        return new Pose(x, y, Math.toRadians(deg));
    }

    private static boolean valid(Pose p) {
        return p != null && Double.isFinite(p.x())
                && Double.isFinite(p.y()) && Double.isFinite(p.heading());
    }

    private static double bounded(double value, double lo, double hi) {
        return Math.max(lo, Math.min(hi, value));
    }

    private void configureBrake(DcMotorEx motor) {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
    }

    private void allMotorsZero() {
        if (leftFront != null) leftFront.setPower(0);
        if (leftBack != null) leftBack.setPower(0);
        if (rightFront != null) rightFront.setPower(0);
        if (rightBack != null) rightBack.setPower(0);
    }

    private void stopDrive() {
        if (follower != null) follower.stop();
        // Do not depend only on follower.stop() to release motor power.
        allMotorsZero();
    }

    // Preserve actual Pedro measurements, NOT the requested park coordinate.
    private void saveMeasuredPose() {
        if (follower == null) return;
        Pose p = follower.pose();
        if (!valid(p)) return;
        lastValidPose = new Pose(p.x(), p.y(), p.heading());
        AutoPoseStorage.save(lastValidPose, true);
    }

    private void finish(State outcome, String reason) {
        stopDrive();
        saveMeasuredPose();
        message = reason;
        state = outcome;
        // follower.update() will NOT be called once out of DRIVING.
    }

    @Override
    public void init() {
        AutoPoseStorage.clear();
        follower = Constants.create(hardwareMap);

        leftFront = hardwareMap.get(DcMotorEx.class,
                Constants.drivetrainConfig.frontLeftName.get());
        leftBack = hardwareMap.get(DcMotorEx.class,
                Constants.drivetrainConfig.backLeftName.get());
        rightFront = hardwareMap.get(DcMotorEx.class,
                Constants.drivetrainConfig.frontRightName.get());
        rightBack = hardwareMap.get(DcMotorEx.class,
                Constants.drivetrainConfig.backRightName.get());
        configureBrake(leftFront);
        configureBrake(leftBack);
        configureBrake(rightFront);
        configureBrake(rightBack);
        selectedWaitSeconds = bounded(WAIT_BEFORE_DRIVE_SEC, 0, 28);
        message = "Ready";
        showTelemetry();
    }

    @Override
    public void init_loop() {
        // Gamepad adjustment before START; no Dashboard required.
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;
        if (up && !previousDpadUp && !down) {
            selectedWaitSeconds = bounded(selectedWaitSeconds + 1.0, 0, 28);
        }
        if (down && !previousDpadDown && !up) {
            selectedWaitSeconds = bounded(selectedWaitSeconds - 1.0, 0, 28);
        }
        previousDpadUp = up;
        previousDpadDown = down;
        allMotorsZero();
        showTelemetry();
    }

    @Override
    public void start() {
        Pose start = pose(START_X, START_Y, START_HEADING_DEG);
        follower.setPose(start);
        lastValidPose = start;
        AutoPoseStorage.save(lastValidPose, true);

        waitClock.reset();
        allMotorsZero();
        state = State.WAITING;
        message = "Waiting before driving";
    }

    private void startDrive() {
        Pose from = follower.pose();
        if (!valid(from)) {
            finish(State.ERROR_STOP, "Invalid pose before drive");
            return;
        }
        Pose to = pose(PARK_X, PARK_Y, PARK_HEADING_DEG);
        follower.follow(line(from, to).linear(from, to)
                .with(Constants.foresightConfig.maxPathSpeed.at(
                        bounded(PATH_SPEED_FRACTION, 0.05, 1.0))));
        driveClock.reset();
        state = State.DRIVING;
        message = "Driving toward Y=120";
    }

    @Override
    public void loop() {
        switch (state) {
            case WAITING:
                // Leave motors completely unpowered during the pre-drive wait.
                allMotorsZero();
                if (waitClock.seconds() >= selectedWaitSeconds) startDrive();
                break;

            case DRIVING:
                follower.update();
                Pose now = follower.pose();
                if (!valid(now)) {
                    finish(State.ERROR_STOP, "INVALID_ODOMETRY");
                    break;
                }
                saveMeasuredPose();

                // Unlike the previous version, heading error does not make the
                // robot reverse after passing the parking stop line.
                if (now.y() <= PARK_Y + Math.max(0, STOP_EARLY_IN)
                        && Math.abs(now.x() - PARK_X) <= STOP_X_TOLERANCE_IN) {
                    finish(State.COMPLETE, "Reached parking stop line");
                } else if (now.y() <= PARK_Y) {
                    // Do not reverse to correct lateral error when Y is passed.
                    finish(State.ERROR_STOP, "Passed target Y; X too far from target");
                } else if (driveClock.seconds() >= PATH_TIMEOUT_SEC) {
                    finish(State.ERROR_STOP, "PARK_PATH_TIMEOUT; actual pose saved");
                }
                break;

            case COMPLETE:
            case ERROR_STOP:
                // No follower.update(), and no controller corrections.
                allMotorsZero();
                break;
        }
        showTelemetry();
    }

    private void showTelemetry() {
        telemetry.addData("State", state);
        telemetry.addData("Pre-drive wait (s)", "%.1f", selectedWaitSeconds);
        telemetry.addLine("INIT D-pad UP/DOWN: wait +/-1 second; then START");
        if (state == State.WAITING) {
            telemetry.addData("Waiting elapsed (s)", "%.1f", waitClock.seconds());
        }
        if (state == State.DRIVING) {
            telemetry.addData("Driving elapsed (s)", "%.1f", driveClock.seconds());
        }
        telemetry.addData("Route", "(%.1f, %.1f, %.0f) -> (%.1f, %.1f, %.0f)",
                START_X, START_Y, START_HEADING_DEG,
                PARK_X, PARK_Y, PARK_HEADING_DEG);
        if (valid(lastValidPose)) {
            telemetry.addData("Measured pose", "%.2f, %.2f, %.1f",
                    lastValidPose.x(), lastValidPose.y(),
                    Math.toDegrees(lastValidPose.heading()));
            telemetry.addData("Y distance", "%.2f", lastValidPose.y() - PARK_Y);
        }
        telemetry.addData("Auto Pose saved", valid(lastValidPose) ? "YES" : "NO");
        telemetry.addData("Result", message);
        telemetry.update();
    }

    @Override
    public void stop() {
        // Save the actual pose on completion, timeout, or manual STOP.
        saveMeasuredPose();
        stopDrive();
        // Do not clear AutoPoseStorage; TeleOp inherits this pose once.
    }
}
