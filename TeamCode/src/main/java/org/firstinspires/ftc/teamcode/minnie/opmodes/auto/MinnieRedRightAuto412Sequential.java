package org.firstinspires.ftc.teamcode.minnie.opmodes.auto;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.minnie.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.minnie.RobotConstants;
import org.firstinspires.ftc.teamcode.minnie.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.minnie.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.minnie.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.minnie.subsystems.TurretSubsystem;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

/**
 * Team 24567 Minnie: port of the uploaded VespaRedRightAuto412Sequential.
 * Preserves its route guide handles and sequential pickup/return state machine.
 * Minnie: single shooter, -ballpath feed, combined intake, 180 degree turret and PWM LED.
 * SAFETY: starts with drive and ball motion disabled, errors STOP rather than skip.
 * All coordinates are provisional Vespa measurements, not validated for Minnie footprint.
 */
@Config
@Autonomous(name = "自动两翻得分程序4&12", group = "Minnie Auto")
public class MinnieRedRightAuto412Sequential extends OpMode {
    public static boolean ENABLE_DRIVE = true;
    public static boolean ENABLE_FEED = true;

    // Original Vespa reference field coordinates; adjust on Minnie field.
    public static double START_X = 53.5, START_Y = 7.5, START_HEADING = 180;
    public static double FIRST_GARDEN_ENTRY_X = 9.4, FIRST_GARDEN_ENTRY_Y = 20,
                         FIRST_GARDEN_ENTRY_HEADING = 270;
    public static double FIRST_GARDEN_PICKUP_X = 8.8, FIRST_GARDEN_PICKUP_Y = 10.2,
                         FIRST_GARDEN_PICKUP_HEADING = 270;
    public static double SHARED_UPPER_HIVE_SHOT_X = 31.9, SHARED_UPPER_HIVE_SHOT_Y = 121,
                         SHARED_UPPER_HIVE_SHOT_HEADING = 90;
    public static double LEFT_FLOWER_ENTRY_X = 45.8, LEFT_FLOWER_ENTRY_Y = 121,
                         LEFT_FLOWER_ENTRY_HEADING = 90;
    public static double RIGHT_FLOWER_ENTRY_X = 24, RIGHT_FLOWER_ENTRY_Y = 49,
                         RIGHT_FLOWER_ENTRY_HEADING = 180;
    public static double RIGHT_FLOWER_PICKUP_X = 15.0, RIGHT_FLOWER_PICKUP_Y = 46.8,
                         RIGHT_FLOWER_PICKUP_HEADING = 180;
    public static double PARK_X = 14, PARK_Y = 93, PARK_HEADING = 90;

    // Copy of the exact Vespa Sequential Bezier control points.
    public static double START_TO_GARDEN_C1_X = 39.0, START_TO_GARDEN_C1_Y = 13;
    public static double START_TO_GARDEN_C2_X = 8.4, START_TO_GARDEN_C2_Y = 20.0;
    public static double GARDEN_TO_UPPER_SHOT_C1_X = 20.0, GARDEN_TO_UPPER_SHOT_C1_Y = 49.0;
    public static double GARDEN_TO_UPPER_SHOT_C2_X = 31.0, GARDEN_TO_UPPER_SHOT_C2_Y = 105.0;
    public static double UPPER_SHOT_TO_LEFT_FLOWER_C1_X = 41.0, UPPER_SHOT_TO_LEFT_FLOWER_C1_Y = 120.0;
    public static double UPPER_SHOT_TO_LEFT_FLOWER_C2_X = 44.0, UPPER_SHOT_TO_LEFT_FLOWER_C2_Y = 120.0;
    public static double LEFT_FLOWER_TO_RIGHT_FLOWER_C1_X = 28.5, LEFT_FLOWER_TO_RIGHT_FLOWER_C1_Y = 105.0;
    public static double LEFT_FLOWER_TO_RIGHT_FLOWER_C2_X = 26.0, LEFT_FLOWER_TO_RIGHT_FLOWER_C2_Y = 50.0;
    public static double RIGHT_FLOWER_TO_UPPER_SHOT_C1_X = 16.0, RIGHT_FLOWER_TO_UPPER_SHOT_C1_Y = 68.0;
    public static double RIGHT_FLOWER_TO_UPPER_SHOT_C2_X = 38.0, RIGHT_FLOWER_TO_UPPER_SHOT_C2_Y = 110.0;
    public static double UPPER_SHOT_TO_PARK_C1_X = 40.0, UPPER_SHOT_TO_PARK_C1_Y = 113.0;
    public static double UPPER_SHOT_TO_PARK_C2_X = 19.0, UPPER_SHOT_TO_PARK_C2_Y = 100.0;

    // Minnie hardware parameters (not copied from Vespa's two-wheel shooter).
    public static double ALL_GROUPS_SHOOTER_RPM = RobotConstants.SHOOTER_TARGET_RPM;
    public static double RPM_TOLERANCE = RobotConstants.SHOOTER_RPM_TOLERANCE;
    public static double FIRST_FEED_POWER = -1.0, SECOND_FEED_POWER = -1.0;
    public static double THIRD_FEED_POWER = -1.0, FOURTH_FEED_POWER = -1.0;
    public static double FIRST_FEED_SECONDS = 1.65, SECOND_FEED_SECONDS = 1.65;
    public static double THIRD_FEED_SECONDS = 1.65, FOURTH_FEED_SECONDS = 1.65;
    public static double FIRST_GARDEN_EXTRA_INTAKE_S = 0.5;
    public static double LEFT_FLOWER_EXTRA_INTAKE_S = 1.0;
    public static double RIGHT_FLOWER_EXTRA_INTAKE_S = 1.0;

    // Vespa sweep constraints, copied for reference; test with Minnie.
    public static double LEFT_FLOWER_SWEEP_SECONDS = 3;
    public static double LEFT_FLOWER_SWEEP_MAX_DISTANCE = 7.5;
    public static double LEFT_FLOWER_MAX_Y = 130.0;
    public static double RIGHT_FLOWER_SWEEP_SECONDS = 4.0;
    public static double RIGHT_FLOWER_SWEEP_MAX_DISTANCE = 10.0;
    public static double RIGHT_FLOWER_MIN_X = 11.5;
    public static double SWEEP_MAX_SPEED_FRACTION = 0.40;
    public static double GARDEN_MAX_SPEED_FRACTION = 0.45;

    public static double POSITION_TOLERANCE_IN = 2.0, HEADING_TOLERANCE_DEG = 8.0;
    public static double SHORT_PATH_TIMEOUT_S = 5.0, LONG_PATH_TIMEOUT_S = 9.0;
    // Short pickup leg has its own timing/arrival criteria.
    public static double FIRST_GARDEN_PICKUP_TIMEOUT_S = 8.0;
    public static double FIRST_GARDEN_PICKUP_POSITION_TOLERANCE_IN = 2.5;
    public static double FIRST_GARDEN_PICKUP_HEADING_TOLERANCE_DEG = 12.0;
    public static double SHOT_READY_TIMEOUT_S = 7.0;
    public static double SWEEP_STALL_GRACE_S = 0.20, SWEEP_STALL_TIMEOUT_S = 0.30;
    public static double SWEEP_MIN_PROGRESS_IN = 0.10;
    public static double MAX_AUTO_TIME_S = 29.5;
    public static double FIELD_MIN_CENTER_X = 7.0, FIELD_MIN_CENTER_Y = 7.0;
    public static double FIELD_MAX_CENTER_X = 136.87, FIELD_MAX_CENTER_Y = 136.75;
    // The above center bounds assume axis-aligned robot; check clearance at 90/180 deg.

    private enum Stage {
        WAIT_FIRST_SHOT,
        FEED_FIRST_SHOT,
        DRIVE_TO_FIRST_GARDEN_ENTRY,
        DRIVE_THROUGH_FIRST_GARDEN,
        FINISH_FIRST_GARDEN_INTAKE,
        DRIVE_TO_SECOND_SHOT,
        WAIT_SECOND_SHOT,
        FEED_SECOND_SHOT,
        DRIVE_TO_LEFT_FLOWER_ENTRY,
        SWEEP_LEFT_FLOWER,
        FINISH_LEFT_FLOWER_INTAKE,
        RETURN_TO_LEFT_FLOWER_ENTRY,
        RETURN_TO_THIRD_SHOT,
        WAIT_THIRD_SHOT,
        FEED_THIRD_SHOT,
        DRIVE_TO_RIGHT_FLOWER_ENTRY,
        SWEEP_RIGHT_FLOWER,
        FINISH_RIGHT_FLOWER_INTAKE,
        RETURN_TO_RIGHT_FLOWER_ENTRY,
        RETURN_TO_FOURTH_SHOT,
        WAIT_FOURTH_SHOT,
        FEED_FOURTH_SHOT,
        DRIVE_TO_PARK,
        COMPLETE,
        ERROR_STOP
    }
    private enum Route {
        START_TO_FIRST_GARDEN,
        THROUGH_FIRST_GARDEN,
        FIRST_GARDEN_TO_UPPER_SHOT,
        UPPER_SHOT_TO_LEFT_FLOWER_ENTRY,
        LEFT_FLOWER_PICKUP_TO_ENTRY,
        LEFT_FLOWER_ENTRY_TO_UPPER_SHOT,
        UPPER_SHOT_TO_RIGHT_FLOWER_ENTRY,
        RIGHT_FLOWER_PICKUP_TO_ENTRY,
        RIGHT_FLOWER_ENTRY_TO_UPPER_SHOT,
        UPPER_SHOT_TO_PARK
    }
    private Stage stage = Stage.COMPLETE;
    private final ElapsedTime stageClock = new ElapsedTime();
    private final ElapsedTime sweepClock = new ElapsedTime();
    private final ElapsedTime sweepProgressClock = new ElapsedTime();
    private final ElapsedTime autonomousClock = new ElapsedTime();
    private Follower follower;
    private RobotHardware robot;
    private ShooterSubsystem shooter;
    private TurretSubsystem turret;
    private FlowerSubsystem flower;
    private Pose currentDestination, pickupStartPose, pickupProgressPose;
    private Pose leftPickupMeasuredPose, rightPickupMeasuredPose, lastTrustedPose;
    private boolean sweepRunning = false;
    private String error = "", routeName = "NONE";
    private int completedGroups = 0;

    private static Pose pose(double x, double y, double deg) {
        return new Pose(x, y, Math.toRadians(deg));
    }
    private Pose startPoint() {
        return pose(START_X, START_Y, START_HEADING);
    }
    private Pose gardenEntry() {
        return pose(FIRST_GARDEN_ENTRY_X, FIRST_GARDEN_ENTRY_Y, FIRST_GARDEN_ENTRY_HEADING);
    }
    private Pose gardenPickup() {
        return pose(FIRST_GARDEN_PICKUP_X, FIRST_GARDEN_PICKUP_Y, FIRST_GARDEN_PICKUP_HEADING);
    }
    private Pose upperShot() {
        return pose(SHARED_UPPER_HIVE_SHOT_X, SHARED_UPPER_HIVE_SHOT_Y, SHARED_UPPER_HIVE_SHOT_HEADING);
    }
    private Pose leftEntry() {
        return pose(LEFT_FLOWER_ENTRY_X, LEFT_FLOWER_ENTRY_Y, LEFT_FLOWER_ENTRY_HEADING);
    }
    private Pose rightEntry() {
        return pose(RIGHT_FLOWER_ENTRY_X, RIGHT_FLOWER_ENTRY_Y, RIGHT_FLOWER_ENTRY_HEADING);
    }
    private Pose park() {
        return pose(PARK_X, PARK_Y, PARK_HEADING);
    }
    private static boolean validPose(Pose p) {
        return p != null && Double.isFinite(p.x()) && Double.isFinite(p.y()) && Double.isFinite(p.heading());
    }
    private Pose measuredPose() {
        if (follower == null)
            return null;
        Pose p = follower.pose();
        if (validPose(p)) {
            return new Pose(p.x(), p.y(), p.heading());
        } else {
            return null;
        }
    }

    @Override
    public void init() {
        AutoPoseStorage.clear();
        robot = new RobotHardware();
        robot.initIntake(hardwareMap);
        robot.initBallSensor(hardwareMap);
        robot.initShooter(hardwareMap);
        robot.flower = hardwareMap.get(com.qualcomm.robotcore.hardware.Servo.class, "flower");
        robot.ballStop = hardwareMap.get(com.qualcomm.robotcore.hardware.Servo.class, "ballStop");
        robot.initTurret(hardwareMap);
        robot.initLed(hardwareMap);
        VoltageSensor volts = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            volts = sensor;
            break;
        }
        if (volts == null)
            throw new IllegalStateException("Minnie requires voltage sensor");
        shooter = new ShooterSubsystem(robot, volts);
        turret = new TurretSubsystem(robot);
        flower = new FlowerSubsystem(robot);
        follower = Constants.create(hardwareMap);
        shooter.stop();
        stopBalls();
        flower.up();
        turret.center();
        telemetry.addLine("Minnie sequential 4+12: Vespa curves, Minnie subsystems");
        telemetry.addData("DRIVE / FEED", ENABLE_DRIVE + " / " + ENABLE_FEED);
        telemetry.addLine("CHECK clear field, driver ready to STOP; drive/feed enabled.");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startPoint());
        lastTrustedPose = startPoint();
        AutoPoseStorage.save(lastTrustedPose, true);
        shooter.resetPID();
        shooter.setRpmTolerance(RPM_TOLERANCE);
        shooter.setTargetRPM(ALL_GROUPS_SHOOTER_RPM);
        stopBalls();
        flower.up();
        turret.center();
        currentDestination = null;
        pickupStartPose = null;
        pickupProgressPose = null;
        leftPickupMeasuredPose = null;
        rightPickupMeasuredPose = null;
        sweepRunning = false;
        error = "";
        routeName = "NONE";
        completedGroups = 0;
        autonomousClock.reset();
        transition(Stage.WAIT_FIRST_SHOT);
    }

    private void stopBalls() {
        if (robot != null) {
            robot.intake.setPower(0);
            robot.ballpath.setPower(0);
        }
        if (shooter != null)
            shooter.closeBlock();
    }
    private void stopDrive() {
        if (follower != null)
            follower.stop();
    }
    private void transition(Stage to) {
        stage = to;
        stageClock.reset();

        // 进入发射阶段时，立即打开 Block
        if (to == Stage.FEED_FIRST_SHOT || to == Stage.FEED_SECOND_SHOT || to == Stage.FEED_THIRD_SHOT
            || to == Stage.FEED_FOURTH_SHOT) {
            shooter.openBlock();
        }

        if (to == Stage.COMPLETE || to == Stage.ERROR_STOP) {
            savePose();
            stopDrive();
            stopBalls();
            flower.up();
            shooter.stop();
            turret.disableAim();
        }
    }
    private void fail(String reason) {
        if (stage == Stage.ERROR_STOP || stage == Stage.COMPLETE)
            return;
        error = stage + ": " + reason;
        transition(Stage.ERROR_STOP);
    }
    private void savePose() {
        Pose now = measuredPose();
        if (now == null)
            return;
        // Ignore implausible one-loop odometry jumps, but preserve valid real pose.
        if (lastTrustedPose != null
            && Math.hypot(now.x() - lastTrustedPose.x(), now.y() - lastTrustedPose.y()) > 12)
            return;
        lastTrustedPose = now;
        AutoPoseStorage.save(now, true);
    }
    private void collect() {
        if (!ENABLE_FEED) {
            fail("ENABLE_FEED=false; collection disabled");
            return;
        }
        robot.intake.setPower(RobotConstants.INTAKE_POWER);
        robot.ballpath.setPower(RobotConstants.BALLPATH_INTAKE_POWER);
        shooter.closeBlock();
    }
    private Path travel(Route route, Pose from, Pose to) {
        switch (route) {
            case START_TO_FIRST_GARDEN:
                return curve(from, pose(START_TO_GARDEN_C1_X, START_TO_GARDEN_C1_Y, 0),
                    pose(START_TO_GARDEN_C2_X, START_TO_GARDEN_C2_Y, 0), to)
                    .linear(from, to);
            case FIRST_GARDEN_TO_UPPER_SHOT:
                return curve(from, pose(GARDEN_TO_UPPER_SHOT_C1_X, GARDEN_TO_UPPER_SHOT_C1_Y, 0),
                    pose(GARDEN_TO_UPPER_SHOT_C2_X, GARDEN_TO_UPPER_SHOT_C2_Y, 0), to)
                    .linear(from, to);
            case UPPER_SHOT_TO_LEFT_FLOWER_ENTRY:
                return curve(from, pose(UPPER_SHOT_TO_LEFT_FLOWER_C1_X, UPPER_SHOT_TO_LEFT_FLOWER_C1_Y, 0),
                    pose(UPPER_SHOT_TO_LEFT_FLOWER_C2_X, UPPER_SHOT_TO_LEFT_FLOWER_C2_Y, 0), to)
                    .linear(from, to);
            case UPPER_SHOT_TO_RIGHT_FLOWER_ENTRY:
                return curve(from,
                    pose(LEFT_FLOWER_TO_RIGHT_FLOWER_C1_X, LEFT_FLOWER_TO_RIGHT_FLOWER_C1_Y, 0),
                    pose(LEFT_FLOWER_TO_RIGHT_FLOWER_C2_X, LEFT_FLOWER_TO_RIGHT_FLOWER_C2_Y, 0), to)
                    .linear(from, to);
            case RIGHT_FLOWER_ENTRY_TO_UPPER_SHOT:
                return curve(from, pose(RIGHT_FLOWER_TO_UPPER_SHOT_C1_X, RIGHT_FLOWER_TO_UPPER_SHOT_C1_Y, 0),
                    pose(RIGHT_FLOWER_TO_UPPER_SHOT_C2_X, RIGHT_FLOWER_TO_UPPER_SHOT_C2_Y, 0), to)
                    .linear(from, to);
            case UPPER_SHOT_TO_PARK:
                return curve(from, pose(UPPER_SHOT_TO_PARK_C1_X, UPPER_SHOT_TO_PARK_C1_Y, 0),
                    pose(UPPER_SHOT_TO_PARK_C2_X, UPPER_SHOT_TO_PARK_C2_Y, 0), to)
                    .linear(from, to);
            case THROUGH_FIRST_GARDEN:
                return line(from, to).linear(from, to).with(
                    Constants.foresightConfig.maxPathSpeed.at(GARDEN_MAX_SPEED_FRACTION));
            case LEFT_FLOWER_PICKUP_TO_ENTRY:
            case RIGHT_FLOWER_PICKUP_TO_ENTRY:
            case LEFT_FLOWER_ENTRY_TO_UPPER_SHOT:
            default:
                return line(from, to).linear(from, to);
        }
    }
    private void startDrive(Stage stageToEnter, Route route, Pose target) {
        if (!ENABLE_DRIVE) {
            fail("ENABLE_DRIVE=false: path not started");
            return;
        }
        Pose from = measuredPose();
        if (from == null) {
            fail("No valid Pedro pose");
            return;
        }
        currentDestination = target;
        routeName = route.toString();
        follower.follow(travel(route, from, target));
        transition(stageToEnter);
    }
    private boolean closeEnough(Pose target) {
        Pose now = measuredPose();
        if (now == null || target == null)
            return false;
        double delta = Math.atan2(
            Math.sin(now.heading() - target.heading()), Math.cos(now.heading() - target.heading()));
        return Math.hypot(now.x() - target.x(), now.y() - target.y()) <= POSITION_TOLERANCE_IN
            && Math.abs(Math.toDegrees(delta)) <= HEADING_TOLERANCE_DEG;
    }
    // For the Garden pickup leg Pedro can still report isBusy() after the
    // chassis has physically arrived; do not block the next intake stage on that.
    // Still require BOTH measured position and heading to be close.
    private boolean gardenPickupDone() {
        Pose now = measuredPose();
        if (now == null) {
            fail("GARDEN_PICKUP_POSE_INVALID");
            return false;
        }
        Pose target = gardenPickup();
        double distance = Math.hypot(now.x() - target.x(), now.y() - target.y());
        double headingError = Math.abs(Math.toDegrees(Math.atan2(
            Math.sin(now.heading() - target.heading()), Math.cos(now.heading() - target.heading()))));
        if (distance <= FIRST_GARDEN_PICKUP_POSITION_TOLERANCE_IN
            && headingError <= FIRST_GARDEN_PICKUP_HEADING_TOLERANCE_DEG) {
            stopDrive();
            return true;
        }
        if (stageClock.seconds() > FIRST_GARDEN_PICKUP_TIMEOUT_S) {
            fail(String.format(java.util.Locale.US,
                "GARDEN_PICKUP_TIMEOUT actual=(%.1f,%.1f,%.1f) target=(%.1f,%.1f,%.1f) dist=%.1f "
                + "headingErr=%.1f busy=%s",
                now.x(), now.y(), Math.toDegrees(now.heading()), target.x(), target.y(),
                Math.toDegrees(target.heading()), distance, headingError, follower.isBusy()));
        }
        return false;
    }

    private boolean driveDone(double timeout) {
        if (closeEnough(currentDestination)
            && (!follower.isBusy() || follower.atParametricEnd() || follower.holding())) {
            stopDrive();
            return true;
        }
        if (stageClock.seconds() > timeout) {
            Pose now = measuredPose();
            String actual;
            if (now == null) {
                actual = "unknown";
            } else {
                actual = String.format(java.util.Locale.US, "%.1f,%.1f", now.x(), now.y());
            }
            fail("PATH_TIMEOUT " + routeName + " actual=" + actual);
        }
        return false;
    }
    private String shotBlocker() {
        if (!turret.canAimAtTarget())
            return "TURRET_DEAD_ZONE";
        if (shooter.getCurrentRPM() < Math.max(0, ALL_GROUPS_SHOOTER_RPM - RPM_TOLERANCE))
            return "RPM_LOW";
        if (!shooter.isReady())
            return "RPM_NOT_READY";
        return "READY";
    }
    private void waitForShot(Stage next) {
        stopBalls();
        if ("READY".equals(shotBlocker())) {
            if (!ENABLE_FEED) {
                fail("ENABLE_FEED=false: cannot claim shot succeeded");
                return;
            }
            transition(next);
            return;
        }
        if (stageClock.seconds() > SHOT_READY_TIMEOUT_S)
            fail("SHOT_NOT_READY " + shotBlocker());
    }
    private void feedGroup(double power, double duration, Stage next) {
        if (!turret.canAimAtTarget()) {
            fail("TURRET_DEAD_ZONE during feed");
            return;
        }

        if (!ENABLE_FEED) {
            fail("ENABLE_FEED=false");
            return;
        }

        robot.intake.setPower(0);

        double delay = RobotConstants.BLOCK_TO_FEED_DELAY_SEC;
        double elapsed = stageClock.seconds();

        // Block 已在进入 FEED 阶段时打开
        if (elapsed < delay) {
            robot.ballpath.setPower(0);
        } else {
            robot.ballpath.setPower(Math.max(-1.0, Math.min(0.0, power)));
        }

        // 保证 Feed 仍然完整运行 duration 秒
        if (elapsed >= delay + Math.max(0, duration)) {
            stopBalls();
            completedGroups++;
            transition(next);
        }
    }
    private void aimTurret() {
        Pose p = measuredPose();
        if (p == null) {
            turret.disableAim();
            return;
        }
        // Shared High/Low Hive target and calibration used by both Minnie TeleOps.
        turret.aimHive(p);
    }
    private void startSweep(boolean left) {
        Pose from = measuredPose();
        if (from == null) {
            fail("No valid pickup starting pose");
            return;
        }
        pickupStartPose = from;
        pickupProgressPose = from;
        double x = from.x(), y = from.y();
        if (left)
            y = Math.min(LEFT_FLOWER_MAX_Y, y + LEFT_FLOWER_SWEEP_MAX_DISTANCE);
        else
            x = Math.max(RIGHT_FLOWER_MIN_X, x - RIGHT_FLOWER_SWEEP_MAX_DISTANCE);
        if (Math.hypot(x - from.x(), y - from.y()) < 0.1) {
            stopDrive();
            sweepRunning = false;
            if (left)
                leftPickupMeasuredPose = from;
            else
                rightPickupMeasuredPose = from;
            return;
        }
        Pose destination = new Pose(x, y, from.heading());
        follower.follow(line(from, destination)
                .linear(from, destination)
                .with(Constants.foresightConfig.maxPathSpeed.at(
                    Math.max(0.05, Math.min(1.0, SWEEP_MAX_SPEED_FRACTION)))));
        sweepClock.reset();
        sweepProgressClock.reset();
        sweepRunning = true;
    }
    private boolean sweepDone(boolean left) {
        if (!sweepRunning) {
            startSweep(left);
            if (left) {
                return !sweepRunning && leftPickupMeasuredPose != null;
            } else {
                return !sweepRunning && rightPickupMeasuredPose != null;
            }
        }
        Pose now = measuredPose();
        if (now == null) {
            fail("Lost Pedro pose during sweep");
            return false;
        }
        double maxTime, maxDistance;
        boolean reachedBoundary;
        if (left) {
            maxTime = LEFT_FLOWER_SWEEP_SECONDS;
            maxDistance = LEFT_FLOWER_SWEEP_MAX_DISTANCE;
            reachedBoundary = now.y() >= LEFT_FLOWER_MAX_Y - 0.15;
        } else {
            maxTime = RIGHT_FLOWER_SWEEP_SECONDS;
            maxDistance = RIGHT_FLOWER_SWEEP_MAX_DISTANCE;
            reachedBoundary = now.x() <= RIGHT_FLOWER_MIN_X + 0.15;
        }
        boolean done = sweepClock.seconds() >= maxTime
            || Math.hypot(now.x() - pickupStartPose.x(), now.y() - pickupStartPose.y())
                >= Math.max(0.1, maxDistance - 0.15)
            || reachedBoundary || !follower.isBusy() || follower.atParametricEnd() || follower.holding();
        if (pickupProgressPose != null
            && Math.hypot(now.x() - pickupProgressPose.x(), now.y() - pickupProgressPose.y())
                >= SWEEP_MIN_PROGRESS_IN) {
            pickupProgressPose = now;
            sweepProgressClock.reset();
        }
        if (sweepClock.seconds() > SWEEP_STALL_GRACE_S
            && sweepProgressClock.seconds() > SWEEP_STALL_TIMEOUT_S)
            done = true;
        if (done) {
            stopDrive();
            sweepRunning = false;
            if (left)
                leftPickupMeasuredPose = now;
            else
                rightPickupMeasuredPose = now;
            return true;
        }
        return false;
    }
//这里开始是程序过程，以上为初始化等方法
    @Override
    public void loop() {
        follower.update();
        savePose();
        if (stage != Stage.COMPLETE && stage != Stage.ERROR_STOP) {
            if (autonomousClock.seconds() > MAX_AUTO_TIME_S) {
                fail("AUTO_TIME_LIMIT");
            }
            Pose now = measuredPose();
            if (now == null)
                fail("INVALID_ODOMETRY");
        }
        if (stage != Stage.COMPLETE && stage != Stage.ERROR_STOP) {
            shooter.setRpmTolerance(RPM_TOLERANCE);
            shooter.setTargetRPM(ALL_GROUPS_SHOOTER_RPM);
        }
        shooter.update();
        if (stage != Stage.COMPLETE && stage != Stage.ERROR_STOP)
            aimTurret();
        else
            turret.disableAim();

        switch (stage) {
            // 起点发射
            case WAIT_FIRST_SHOT:
                waitForShot(Stage.FEED_FIRST_SHOT);
                break;
            case FEED_FIRST_SHOT:
                feedGroup(FIRST_FEED_POWER, FIRST_FEED_SECONDS, Stage.DRIVE_TO_FIRST_GARDEN_ENTRY);
                break;

            // Garden 收集并返回第二发射点
            case DRIVE_TO_FIRST_GARDEN_ENTRY:
                if (currentDestination == null)
                    startDrive(Stage.DRIVE_TO_FIRST_GARDEN_ENTRY, Route.START_TO_FIRST_GARDEN, gardenEntry());
                else if (driveDone(SHORT_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    collect();
                    if (stage != Stage.ERROR_STOP)
                        startDrive(
                            Stage.DRIVE_THROUGH_FIRST_GARDEN, Route.THROUGH_FIRST_GARDEN, gardenPickup());
                }
                break;
            case DRIVE_THROUGH_FIRST_GARDEN:
                collect();
                if (stage != Stage.ERROR_STOP && gardenPickupDone()) {
                    currentDestination = null;
                    transition(Stage.FINISH_FIRST_GARDEN_INTAKE);
                }
                break;
            case FINISH_FIRST_GARDEN_INTAKE:
                collect();
                if (stage != Stage.ERROR_STOP && stageClock.seconds() >= FIRST_GARDEN_EXTRA_INTAKE_S) {
                    startDrive(Stage.DRIVE_TO_SECOND_SHOT, Route.FIRST_GARDEN_TO_UPPER_SHOT, upperShot());
                }
                break;
            case DRIVE_TO_SECOND_SHOT:
                collect();
                if (stage != Stage.ERROR_STOP && driveDone(LONG_PATH_TIMEOUT_S)) {
                    stopBalls();
                    currentDestination = null;
                    transition(Stage.WAIT_SECOND_SHOT);
                }
                break;
            case WAIT_SECOND_SHOT:
                waitForShot(Stage.FEED_SECOND_SHOT);
                break;
            case FEED_SECOND_SHOT:
                feedGroup(SECOND_FEED_POWER, SECOND_FEED_SECONDS, Stage.DRIVE_TO_LEFT_FLOWER_ENTRY);
                break;

            // 左侧 Flower 收集和第三轮发射
            case DRIVE_TO_LEFT_FLOWER_ENTRY:
                if (currentDestination == null)
                    startDrive(
                        Stage.DRIVE_TO_LEFT_FLOWER_ENTRY, Route.UPPER_SHOT_TO_LEFT_FLOWER_ENTRY, leftEntry());
                else if (driveDone(SHORT_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    flower.down();
                    collect();
                    if (stage != Stage.ERROR_STOP) {
                        sweepRunning = false;
                        leftPickupMeasuredPose = null;
                        transition(Stage.SWEEP_LEFT_FLOWER);
                    }
                }
                break;
            case SWEEP_LEFT_FLOWER:
                flower.down();
                collect();
                if (stage != Stage.ERROR_STOP && sweepDone(true))
                    transition(Stage.FINISH_LEFT_FLOWER_INTAKE);
                break;
            case FINISH_LEFT_FLOWER_INTAKE:
                flower.down();
                collect();
                if (stage != Stage.ERROR_STOP && stageClock.seconds() >= LEFT_FLOWER_EXTRA_INTAKE_S) {
                    leftPickupMeasuredPose = measuredPose();
                    if (leftPickupMeasuredPose == null) {
                        fail("LEFT_PICKUP_POSE_INVALID");
                        break;
                    }
                    stopBalls();
                    startDrive(
                        Stage.RETURN_TO_LEFT_FLOWER_ENTRY, Route.LEFT_FLOWER_PICKUP_TO_ENTRY, leftEntry());
                }
                break;
            case RETURN_TO_LEFT_FLOWER_ENTRY:
                flower.down();
                if (driveDone(SHORT_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    flower.up();
                    startDrive(
                        Stage.RETURN_TO_THIRD_SHOT, Route.LEFT_FLOWER_ENTRY_TO_UPPER_SHOT, upperShot());
                }
                break;
            case RETURN_TO_THIRD_SHOT:
                if (driveDone(SHORT_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    transition(Stage.WAIT_THIRD_SHOT);
                }
                break;
            case WAIT_THIRD_SHOT:
                waitForShot(Stage.FEED_THIRD_SHOT);
                break;
            case FEED_THIRD_SHOT:
                feedGroup(THIRD_FEED_POWER, THIRD_FEED_SECONDS, Stage.DRIVE_TO_RIGHT_FLOWER_ENTRY);
                break;

            // 右侧 Flower 收集和第四轮发射
            case DRIVE_TO_RIGHT_FLOWER_ENTRY:
                if (currentDestination == null)
                    startDrive(Stage.DRIVE_TO_RIGHT_FLOWER_ENTRY, Route.UPPER_SHOT_TO_RIGHT_FLOWER_ENTRY,
                        rightEntry());
                else if (driveDone(LONG_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    flower.down();
                    collect();
                    if (stage != Stage.ERROR_STOP) {
                        sweepRunning = false;
                        rightPickupMeasuredPose = null;
                        transition(Stage.SWEEP_RIGHT_FLOWER);
                    }
                }
                break;
            case SWEEP_RIGHT_FLOWER:
                flower.down();
                collect();
                if (stage != Stage.ERROR_STOP && sweepDone(false))
                    transition(Stage.FINISH_RIGHT_FLOWER_INTAKE);
                break;
            case FINISH_RIGHT_FLOWER_INTAKE:
                flower.down();
                collect();
                if (stage != Stage.ERROR_STOP && stageClock.seconds() >= RIGHT_FLOWER_EXTRA_INTAKE_S) {
                    rightPickupMeasuredPose = measuredPose();
                    if (rightPickupMeasuredPose == null) {
                        fail("RIGHT_PICKUP_POSE_INVALID");
                        break;
                    }
                    stopBalls();
                    startDrive(
                        Stage.RETURN_TO_RIGHT_FLOWER_ENTRY, Route.RIGHT_FLOWER_PICKUP_TO_ENTRY, rightEntry());
                }
                break;
            case RETURN_TO_RIGHT_FLOWER_ENTRY:
                flower.down();
                if (driveDone(SHORT_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    flower.up();
                    startDrive(
                        Stage.RETURN_TO_FOURTH_SHOT, Route.RIGHT_FLOWER_ENTRY_TO_UPPER_SHOT, upperShot());
                }
                break;
            case RETURN_TO_FOURTH_SHOT:
                if (driveDone(LONG_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    transition(Stage.WAIT_FOURTH_SHOT);
                }
                break;
            case WAIT_FOURTH_SHOT:
                waitForShot(Stage.FEED_FOURTH_SHOT);
                break;
            case FEED_FOURTH_SHOT:
                feedGroup(FOURTH_FEED_POWER, FOURTH_FEED_SECONDS, Stage.DRIVE_TO_PARK);
                break;

            // 停车与结束
            case DRIVE_TO_PARK:
                if (currentDestination == null)
                    startDrive(Stage.DRIVE_TO_PARK, Route.UPPER_SHOT_TO_PARK, park());
                else if (driveDone(LONG_PATH_TIMEOUT_S)) {
                    currentDestination = null;
                    transition(Stage.COMPLETE);
                }
                break;
            case COMPLETE:
            case ERROR_STOP:
                stopBalls();
                break;
        }
        Pose current = measuredPose();
        telemetry.addData("Stage", stage);
        telemetry.addData("Route", routeName);
        if (stage == Stage.DRIVE_THROUGH_FIRST_GARDEN) {
            Pose gp = measuredPose();
            if (gp != null)
                telemetry.addData("Garden pickup error (in)", "%.2f",
                    Math.hypot(gp.x() - FIRST_GARDEN_PICKUP_X, gp.y() - FIRST_GARDEN_PICKUP_Y));
        }
        telemetry.addData("Auto seconds", "%.2f", autonomousClock.seconds());
        telemetry.addData("Stage seconds", "%.2f", stageClock.seconds());
        if (current != null)
            telemetry.addData(
                "Pose", "%.1f %.1f %.1f", current.x(), current.y(), Math.toDegrees(current.heading()));
        telemetry.addData("Groups", completedGroups);
        telemetry.addData(
            "RPM current / target", "%.0f / %.0f", shooter.getCurrentRPM(), shooter.getTargetRPM());
        telemetry.addData("Aim", turret.getStatus());
        telemetry.addData("Turret pos", "%.3f", turret.getPosition());
        telemetry.addData("Shot blocker", shotBlocker());
        telemetry.addData("Turret relative angle", "%.1f", turret.getRelativeDeg());
        telemetry.addData("Shooter power", "%.2f", shooter.getCurrentPower());
        telemetry.addData("Limit min X/Y", "%.2f / %.2f", FIELD_MIN_CENTER_X, FIELD_MIN_CENTER_Y);
        if (leftPickupMeasuredPose == null) {
            telemetry.addData("Left pickup", "none");
        } else {
            telemetry.addData("Left pickup",
                String.format(java.util.Locale.US, "%.1f,%.1f", leftPickupMeasuredPose.x(),
                    leftPickupMeasuredPose.y()));
        }
        if (rightPickupMeasuredPose == null) {
            telemetry.addData("Right pickup", "none");
        } else {
            telemetry.addData("Right pickup",
                String.format(java.util.Locale.US, "%.1f,%.1f", rightPickupMeasuredPose.x(),
                    rightPickupMeasuredPose.y()));
        }
        if (error.isEmpty()) {
            telemetry.addData("ERROR", "none");
        } else {
            telemetry.addData("ERROR", error);
        }
        telemetry.update();
    }
    @Override
    public void stop() {
        savePose();
        stopDrive();
        stopBalls();
        flower.up();
        turret.disableAim();
        shooter.stop();
    }
}
