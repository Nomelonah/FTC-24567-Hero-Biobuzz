package org.firstinspires.ftc.teamcode.minnie.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.minnie.AutoPoseStorage;
import org.firstinspires.ftc.teamcode.minnie.RobotConstants;
import org.firstinspires.ftc.teamcode.minnie.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.minnie.subsystems.*;

/** Shared Minnie driver logic. TeleOp variants only select the Pose source. */
@Config
public abstract class MinnieTeleOpBase extends OpMode {
    protected abstract boolean inheritAutoPose();
    protected boolean defaultAimEnabled() { return false; }
    protected boolean isRedAlliance() { return true; }
    private PinpointLocalizer localizer;
    private DriveSubsystem drive;
    private RobotHardware robot;
    private FlowerSubsystem flower;
    private ShooterSubsystem shooter;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private boolean restored;
    private boolean fieldCentric = true, aimEnabled;
    private boolean lastMode, lastFlower, lastAim, lastReset, last2left, last2right;
    private boolean lastBlockButton;

    private Pose startPose() {
        return new Pose(RobotConstants.TELEOP_START_X, RobotConstants.TELEOP_START_Y,
                Math.toRadians(RobotConstants.TELEOP_START_HEADING_DEG));
    }
    @Override public void init() {
        Pose saved = inheritAutoPose() ? AutoPoseStorage.consume(isRedAlliance()) : null;
        if (!inheritAutoPose()) AutoPoseStorage.clear();
        restored = saved != null;
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        localizer.setPose(restored ? saved : startPose());
        drive = new DriveSubsystem(hardwareMap);
        robot = new RobotHardware();
        robot.initIntake(hardwareMap);
        robot.initBallSensor(hardwareMap);
        robot.initShooter(hardwareMap);
        robot.flower = hardwareMap.get(com.qualcomm.robotcore.hardware.Servo.class, "flower");
        robot.ballStop = hardwareMap.get(com.qualcomm.robotcore.hardware.Servo.class, "ballStop");
        robot.initTurret(hardwareMap);
        robot.initLed(hardwareMap);
        flower = new FlowerSubsystem(robot); flower.up();
        turret = new TurretSubsystem(robot);
        VoltageSensor voltage = null;
        for (VoltageSensor v : hardwareMap.voltageSensor) { voltage = v; break; }
        if (voltage == null) throw new IllegalStateException("No voltage sensor found");
        shooter = new ShooterSubsystem(robot, voltage);
        shooter.stop(); shooter.closeBlock();
        intake = new IntakeSubsystem(robot, shooter);
        telemetry.addData("Minnie Pose", restored ? "Inherited Auto" : "Manual start pose");
        telemetry.addLine("G1 Left stick: move | Right stick: rotate | RB: slow");
        telemetry.addLine("G1 Dpad-right: field/robot toggle | L3: reset pose");
        telemetry.addLine("G1 Y: turret aim | G2 Dpad-left/right: manual turret jog when aim OFF");
        telemetry.addLine("G1 LT: intake | LB: reverse intake | RT: fire | Dpad-up: flower");
        telemetry.addLine("G1 A: open ball lock, reverse ballpath 0.3s, then close");
        telemetry.addLine("Turret: CCW +90 / CW -90 from rear; dead zone = 180deg");
        telemetry.addLine("LED: green = target in turret range; red = dead zone / aim off / invalid");
        telemetry.update();
    }
    @Override public void init_loop() {
        localizer.update();
        telemetry.addData("Pose", "%5.1f %5.1f %5.1f", localizer.state().pose().x(),
                localizer.state().pose().y(), Math.toDegrees(localizer.state().pose().heading()));
        telemetry.update();
    }
    @Override public void start() {
        if (!restored) localizer.setPose(startPose());
        lastMode=gamepad1.dpad_down; lastFlower=gamepad1.dpad_up;
        lastAim=gamepad1.y; lastReset=gamepad1.b;
        lastBlockButton = gamepad1.a;
        last2left=gamepad2.dpad_left; last2right=gamepad2.dpad_right;
        aimEnabled=defaultAimEnabled(); fieldCentric=true;
        shooter.resetPID();
    }
    @Override public void loop() {
        localizer.update();
        if (gamepad1.b && !lastReset) {
            localizer.setPose(startPose()); restored=false;
        }
        lastReset = gamepad1.b;
        Pose pose = localizer.state().pose();
        if (gamepad1.dpad_down && !lastMode) fieldCentric = !fieldCentric;
        lastMode = gamepad1.dpad_down;
        if (gamepad1.y && !lastAim) {
            aimEnabled = !aimEnabled;
            if (!aimEnabled) turret.disableAim();
        }
        lastAim = gamepad1.y;
        if (gamepad1.dpad_up && !lastFlower) {
            if (flower.isUp()) flower.down(); else flower.up();
        }
        lastFlower=gamepad1.dpad_up;
        double speed = gamepad1.right_bumper ? RobotConstants.DRIVE_SLOW_SPEED : RobotConstants.DRIVE_SPEED;
        double f = axis(-gamepad1.left_stick_y) * speed;
        double s = axis(gamepad1.left_stick_x) * speed;
        // Cubic blend reduces sensitivity near center, preserves max speed.
        double raw = axis(gamepad1.right_stick_x);
        double r = (0.8 * raw + 0.2 * raw*raw*raw) * RobotConstants.ROTATE_SCALE * speed;//double r = (0.4 * raw + 0.6 * raw*raw*raw) * RobotConstants.ROTATE_SCALE * speed;
        double h = pose.heading();
        if (!Double.isFinite(h) && fieldCentric) drive.stop();
        else if (fieldCentric) drive.driveFieldCentric(f, s, r,
                h - Math.toRadians(RobotConstants.DRIVER_FORWARD_DEG));
        else drive.driveRobotCentric(f,s,r);

        if (aimEnabled) {
            // One common aiming rule for BOTH TeleOps and the Sequential Auto.
            turret.aimHive(pose);
        } else {
            if (gamepad2.dpad_left && !last2left) turret.manualStep(-RobotConstants.TURRET_MANUAL_STEP);
            if (gamepad2.dpad_right && !last2right) turret.manualStep(+RobotConstants.TURRET_MANUAL_STEP);
        }
        last2left=gamepad2.dpad_left; last2right=gamepad2.dpad_right;
        shooter.update();

        boolean pulseBlock = gamepad1.a && !lastBlockButton;
        lastBlockButton = gamepad1.a;

        intake.update(gamepad1.left_trigger > 0.1, gamepad1.left_bumper,
                gamepad1.right_trigger > 0.1, turret.canAimAtTarget(), pulseBlock, System.nanoTime());
        telemetry.addData("Pose", "x %.1f y %.1f h %.1f",pose.x(),pose.y(),Math.toDegrees(h));
        telemetry.addData("Drive", fieldCentric ? "FIELD" : "ROBOT");
        telemetry.addData("Auto Aim", aimEnabled ? "ON" : "OFF");
        telemetry.addData("Upper Hive aim trim", "+%.2f deg (shared Auto + TeleOp)", RobotConstants.HIVE2_AIM_TRIM_DEG);
        telemetry.addData("Turret", "%.3f / %s / relative %.1f deg", turret.getPosition(), turret.getStatus(), turret.getRelativeDeg());
        telemetry.addData("LED / Aim reachable", turret.canAimAtTarget() ? "GREEN / YES" : "RED / NO");
        telemetry.addData("Shooter RPM", "%.0f / %.0f", robot.getShooterRPM(), shooter.getTargetRPM());
        telemetry.addData("Feed", intake.getMode());
        telemetry.addData("Full sensor", intake.isFull());
        telemetry.update();
    }
    private static double axis(double value) {
        return Math.abs(value) < RobotConstants.JOYSTICK_DEADZONE ? 0 : value;
    }
    @Override public void stop() {
        if (drive != null) drive.stop();
        if (intake != null) intake.stop();
        if (shooter != null) shooter.stop();
        if (turret != null) turret.disableAim();
        // Do not clear stored pose here: future auto decides when to save.
    }
}
