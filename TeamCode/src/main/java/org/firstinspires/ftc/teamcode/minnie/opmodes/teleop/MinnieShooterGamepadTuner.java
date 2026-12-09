package org.firstinspires.ftc.teamcode.minnie.opmodes.teleop;

import android.content.Context;
import android.content.SharedPreferences;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.minnie.RobotConstants;
import org.firstinspires.ftc.teamcode.minnie.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.minnie.subsystems.ShooterSubsystem;

import java.util.Locale;

/**
 * Minnie 24567: tune SINGLE shooter PIDF and ballpath feed entirely by gamepad.
 * No Dashboard, drivetrain, turret, or odometry required.
 *
 * RB/LB       : next/previous parameter
 * DPAD UP/DOWN: increase/decrease selected parameter (hold to repeat)
 * DPAD R/L    : coarse/fine step size (FINE -> MEDIUM -> COARSE)
 * A           : flywheel ON/OFF
 * B           : immediately stop shooter and feed (hold B to keep stopped)
 * Hold LT     : intake + ballpath collect (no shooter readiness required)
 * Hold RT     : feed once flywheel becomes ready; continue until RT released
 *               RT has priority over LT; never collect and feed together.
 * X           : toggle first-shot ready gate (default ON)
 * Y           : reset PID integrator and spin-up state
 * START       : SAVE values for the next tuner session, not to RobotConstants
 *
 * WARNING: this is a tuning tool. Saved preferences do NOT change normal
 * TeleOp / Auto constants. Copy the final values into RobotConstants manually.
 */
@TeleOp(name = "Minnie - Gamepad PID Feed Tuner", group = "Minnie Tuning")
public class MinnieShooterGamepadTuner extends OpMode {

    private enum Setting {
        RPM("RPM"), KF("kF"), KP("kP"), KI("kI"), KD("kD"), FEED("Feed"), READY_RPM("Ready tol");
        final String label;
        Setting(String label) { this.label = label; }
    }

    private static final String PREFS_NAME = "minnie_gamepad_shooter_tuner_v1";
    // Steps: fine, medium, coarse. One complete press changes one step.
    private static final double[] RPM_STEP = {10, 25, 100};
    private static final double[] KF_STEP = {0.000001, 0.000005, 0.000020};
    private static final double[] KP_STEP = {0.000010, 0.000050, 0.000100};
    private static final double[] KI_STEP = {0.0000001, 0.000001, 0.000010};
    private static final double[] KD_STEP = {0.0000001, 0.0000005, 0.000002};
    private static final double[] FEED_STEP = {0.01, 0.05, 0.10};
    private static final double[] READY_STEP = {5, 20, 50};
    private static final String[] STEP_NAMES = {"FINE", "MEDIUM", "COARSE"};

    private RobotHardware robot;
    private ShooterSubsystem shooter;
    private SharedPreferences prefs;

    private double rpm = RobotConstants.SHOOTER_TARGET_RPM;
    private double kF = RobotConstants.SHOOTER_KF;
    private double kP = RobotConstants.SHOOTER_KP;
    private double kI = RobotConstants.SHOOTER_KI;
    private double kD = RobotConstants.SHOOTER_KD;
    // Feed is shown as POSITIVE magnitude, physically applied as NEGATIVE motor power.
    private double feedMagnitude = Math.abs(RobotConstants.AUTO_FEED_POWER);
    private double readyTolerance = RobotConstants.SHOOTER_RPM_TOLERANCE;

    private int settingIndex = 0;
    private int stepIndex = 1; // medium by default

    private boolean flywheelOn = false;
    private boolean feeding = false;
    private boolean collecting = false;
    private boolean feedLatched = false;
    private boolean requireReadyToFeed = true;
    private boolean lastA, lastB, lastX, lastY, lastStart;
    private boolean lastLB, lastRB, lastLeft, lastRight;
    private int lastAdjustDirection = 0;
    private double nextRepeatAt = 0;
    private final ElapsedTime buttonClock = new ElapsedTime();
    private String message = "Not saved yet";

    @Override
    public void init() {
        robot = new RobotHardware();
        robot.initShooter(hardwareMap);
        robot.initIntake(hardwareMap); // initializes ballpath and intake motors
        robot.ballStop = hardwareMap.get(Servo.class, "ballStop");

        VoltageSensor voltage = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            voltage = sensor;
            break;
        }
        if (voltage == null) {
            throw new IllegalStateException("Minnie tuner needs a voltage sensor");
        }
        shooter = new ShooterSubsystem(robot, voltage);
        prefs = hardwareMap.appContext.getSharedPreferences(PREFS_NAME, Context.MODE_PRIVATE);
        loadSavedSettings();
        applyGains();
        safeStop();
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Minnie GAMEPAD PIDF + FEED tuner");
        telemetry.addLine("A flywheel; B stop; hold LT collect; RT fire");
        telemetry.addLine("LB/RB select; DPAD up/down +/-; L/R step");
        telemetry.addLine("START save values for next tuning session");
        telemetry.update();
    }

    @Override
    public void start() {
        safeStop();
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;
        lastStart = gamepad1.start;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastAdjustDirection = 0;
        buttonClock.reset();
    }

    @Override
    public void loop() {
        // Immediate, persistent while B is held. No buttons can restart it
        // within the same loop, even if A and B are both held.
        if (gamepad1.b) {
            safeStop();
            message = "STOPPED by B";
        }

        // Parameter selection and numeric adjustment are allowed with shooter OFF.
        if (gamepad1.left_bumper && !lastLB)
            settingIndex = (settingIndex + Setting.values().length - 1) % Setting.values().length;
        if (gamepad1.right_bumper && !lastRB)
            settingIndex = (settingIndex + 1) % Setting.values().length;
        lastLB = gamepad1.left_bumper;
        lastRB = gamepad1.right_bumper;

        if (gamepad1.dpad_left && !lastLeft) stepIndex = Math.max(0, stepIndex - 1);
        if (gamepad1.dpad_right && !lastRight) stepIndex = Math.min(2, stepIndex + 1);
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;

        int direction = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
        if (direction == 0) {
            lastAdjustDirection = 0;
        } else if (direction != lastAdjustDirection) {
            adjustSelected(direction);
            lastAdjustDirection = direction;
            nextRepeatAt = buttonClock.seconds() + 0.40;
        } else if (buttonClock.seconds() >= nextRepeatAt) {
            adjustSelected(direction);
            nextRepeatAt = buttonClock.seconds() + 0.12;
        }

        if (gamepad1.start && !lastStart) {
            saveSettings();
            message = "SAVED for next tuner session (not TeleOp/Auto)";
        }
        lastStart = gamepad1.start;

        if (!gamepad1.b) {
            if (gamepad1.a && !lastA) {
                flywheelOn = !flywheelOn;
                feedLatched = false;
                if (flywheelOn) {
                    shooter.resetPID();
                    message = "Flywheel ON";
                } else {
                    safeStop();
                    message = "Flywheel OFF";
                }
            }
            if (gamepad1.x && !lastX) {
                requireReadyToFeed = !requireReadyToFeed;
                feedLatched = false;
                message = requireReadyToFeed ? "Ready gate ON" : "Ready gate OFF (CAUTION)";
            }
            if (gamepad1.y && !lastY) {
                shooter.resetPID();
                feedLatched = false;
                message = "PID state reset";
            }
        }
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        applyGains();
        if (flywheelOn && !gamepad1.b) {
            shooter.update();
        } else {
            // Explicitly stop rather than updating the PID and re-starting it.
            shooter.stop();
        }

        boolean triggerHeld = gamepad1.right_trigger > 0.25;
        if (!triggerHeld || !flywheelOn || gamepad1.b) {
            feedLatched = false;
        } else if (!requireReadyToFeed || shooter.isReady()) {
            // First-shot gating only: once ready, keep feed running while RT
            // remains held even if RPM momentarily dips during successive balls.
            feedLatched = true;
        }
        feeding = triggerHeld && flywheelOn && feedLatched && !gamepad1.b;

        // The right trigger always owns ballpath when held, even while waiting
        // for RPM; this prevents accidental intake and feed fighting each other.
        // Left trigger also works with flywheel OFF, to load test balls.
        boolean collectHeld = gamepad1.left_trigger > 0.25;
        collecting = collectHeld && !triggerHeld && !gamepad1.b;
        if (feeding) {
            robot.ballpath.setPower(-feedMagnitude);
            robot.intake.setPower(0.0);
            shooter.openBlock();
        } else if (collecting) {
            robot.intake.setPower(RobotConstants.INTAKE_POWER);
            robot.ballpath.setPower(RobotConstants.BALLPATH_INTAKE_POWER);
            shooter.closeBlock();
        } else {
            robot.intake.setPower(0.0);
            robot.ballpath.setPower(0.0);
            shooter.closeBlock();
        }

        showTelemetry(triggerHeld);
    }

    private void adjustSelected(int direction) {
        double delta;
        switch (Setting.values()[settingIndex]) {
            case RPM:
                delta = RPM_STEP[stepIndex];
                rpm = clamp(rpm + direction * delta, 0, RobotConstants.SHOOTER_MAX_RPM);
                break;
            case KF:
                delta = KF_STEP[stepIndex];
                kF = clamp(kF + direction * delta, 0, 0.002);
                break;
            case KP:
                delta = KP_STEP[stepIndex];
                kP = clamp(kP + direction * delta, 0, 0.02);
                break;
            case KI:
                delta = KI_STEP[stepIndex];
                kI = clamp(kI + direction * delta, 0, 0.01);
                break;
            case KD:
                delta = KD_STEP[stepIndex];
                kD = clamp(kD + direction * delta, 0, 0.001);
                break;
            case FEED:
                delta = FEED_STEP[stepIndex];
                feedMagnitude = clamp(feedMagnitude + direction * delta, 0, 1);
                break;
            case READY_RPM:
                delta = READY_STEP[stepIndex];
                readyTolerance = clamp(readyTolerance + direction * delta, 5, 300);
                break;
        }
        message = "Changed " + Setting.values()[settingIndex].label;
    }

    private void applyGains() {
        shooter.setTargetRPM(rpm);
        shooter.setkF(kF);
        shooter.setkP(kP);
        shooter.setkI(kI);
        shooter.setkD(kD);
        shooter.setRpmTolerance(readyTolerance);
        shooter.setNominalVoltage(RobotConstants.NOMINAL_VOLTAGE);
    }

    private void showTelemetry(boolean triggerHeld) {
        Setting selected = Setting.values()[settingIndex];
        telemetry.addData("EDIT / STEP", "%s  /  %s", selected.label, STEP_NAMES[stepIndex]);
        telemetry.addData("Shooter / Ready", "%s  /  %s", flywheelOn ? "ON" : "OFF",
                flywheelOn && shooter.isReady() ? "YES" : "NO");
        telemetry.addData("RPM target / actual", "%.0f / %.0f", rpm, shooter.getCurrentRPM());
        telemetry.addData("RPM error", "%+.0f", rpm - shooter.getCurrentRPM());
        telemetry.addData("kF / kP", "%.8f / %.8f", kF, kP);
        telemetry.addData("kI / kD", "%.9f / %.9f", kI, kD);
        telemetry.addData("Feed set / motor", "%.2f / %.2f", -feedMagnitude,
                feeding ? -feedMagnitude : 0.0);
        telemetry.addData("Feed status", feeding ? "RUNNING" :
                (triggerHeld && flywheelOn ? "WAITING FOR READY" : "OFF"));
        telemetry.addData("Intake", collecting ? "COLLECTING" :
                (gamepad1.left_trigger > 0.25 && gamepad1.right_trigger > 0.25 ? "RT PRIORITY" : "OFF"));
        telemetry.addData("Intake / path motor", "%.2f / %.2f",
                collecting ? RobotConstants.INTAKE_POWER : 0.0,
                feeding ? -feedMagnitude : (collecting ? RobotConstants.BALLPATH_INTAKE_POWER : 0.0));
        telemetry.addData("Feed ready gate", requireReadyToFeed ? "ON" : "OFF (CAUTION)");
        telemetry.addData("Tolerance / voltage", "%.0f rpm / %.2f V", readyTolerance,
                shooter.getBatteryVoltage());
        telemetry.addData("Shooter output", "%.3f", flywheelOn ? shooter.getCurrentPower() : 0.0);
        telemetry.addData("F / P / I / D power", "%.3f / %.3f / %.3f / %.3f",
                shooter.getfOutput(), shooter.getpOutput(), shooter.getiOutput(), shooter.getdOutput());
        telemetry.addLine("LB/RB choose | UP/DOWN +/- | LEFT/RIGHT step");
        telemetry.addLine("A flywheel | B STOP | HOLD LT intake | HOLD RT feed");
        telemetry.addLine("X ready gate | Y PID reset | START save");
        telemetry.addData("Message", message);
        telemetry.update();
    }

    private void safeStop() {
        flywheelOn = false;
        feeding = false;
        collecting = false;
        feedLatched = false;
        if (robot != null) {
            if (robot.intake != null) robot.intake.setPower(0.0);
            if (robot.ballpath != null) robot.ballpath.setPower(0.0);
        }
        if (shooter != null) {
            shooter.stop();
            shooter.closeBlock();
        }
    }

    private void loadSavedSettings() {
        rpm = readDouble("rpm", RobotConstants.SHOOTER_TARGET_RPM, 0, RobotConstants.SHOOTER_MAX_RPM);
        kF = readDouble("kf", RobotConstants.SHOOTER_KF, 0, 0.002);
        kP = readDouble("kp", RobotConstants.SHOOTER_KP, 0, 0.02);
        kI = readDouble("ki", RobotConstants.SHOOTER_KI, 0, 0.01);
        kD = readDouble("kd", RobotConstants.SHOOTER_KD, 0, 0.001);
        feedMagnitude = readDouble("feed", Math.abs(RobotConstants.AUTO_FEED_POWER), 0, 1);
        readyTolerance = readDouble("tol", RobotConstants.SHOOTER_RPM_TOLERANCE, 5, 300);
        if (prefs.contains("rpm")) message = "Loaded saved tuner values";
        else message = "Loaded RobotConstants defaults";
    }

    private double readDouble(String key, double fallback, double low, double high) {
        try {
            double value = Double.parseDouble(prefs.getString(key, Double.toString(fallback)));
            return Double.isFinite(value) ? clamp(value, low, high) : fallback;
        } catch (RuntimeException ex) {
            return fallback;
        }
    }

    private void saveSettings() {
        prefs.edit()
                .putString("rpm", Double.toString(rpm))
                .putString("kf", Double.toString(kF))
                .putString("kp", Double.toString(kP))
                .putString("ki", Double.toString(kI))
                .putString("kd", Double.toString(kD))
                .putString("feed", Double.toString(feedMagnitude))
                .putString("tol", Double.toString(readyTolerance))
                .apply();
    }

    private static double clamp(double v, double low, double high) {
        return Math.max(low, Math.min(high, v));
    }

    @Override
    public void stop() {
        safeStop();
    }
}
