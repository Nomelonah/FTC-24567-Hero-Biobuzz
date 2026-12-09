package org.firstinspires.ftc.teamcode.minnie.opmodes.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.minnie.RobotConstants;
import org.firstinspires.ftc.teamcode.minnie.hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.minnie.subsystems.ShooterSubsystem;

/**
 * Minnie independent shooter PIDF + feed tuning.
 * A: toggle flywheel; B: stop flywheel; hold RT: feed (only when ready).
 * Change @Config fields live on FTC Dashboard. No drivetrain/turret initialized.
 */
@Config
@TeleOp(name = "Minnie - Shooter PID + Feed Tuner", group = "Minnie Tuning")
public class MinnieShooterPIDTuner extends OpMode {
    // These initial values match the uploaded Minnie V1.3 RobotConstants.
    public static double TARGET_RPM = RobotConstants.SHOOTER_TARGET_RPM;
    public static double KP = RobotConstants.SHOOTER_KP;
    public static double KI = RobotConstants.SHOOTER_KI;
    public static double KD = RobotConstants.SHOOTER_KD;
    public static double KF = RobotConstants.SHOOTER_KF;
    public static double NOMINAL_VOLTAGE = RobotConstants.NOMINAL_VOLTAGE;
    public static double READY_TOLERANCE_RPM = RobotConstants.SHOOTER_RPM_TOLERANCE;
    // Negative power moves ballpath toward shooter in the supplied program.
    public static double FEED_POWER = RobotConstants.AUTO_FEED_POWER;
    public static boolean REQUIRE_READY_TO_FEED = true;
    // Set false to compare response without the full-power spin-up override.
    // This field is informational only; the supplied ShooterSubsystem always uses
    // RobotConstants.SHOOTER_SPINUP_HANDOFF_RATIO internally.

    private RobotHardware robot;
    private ShooterSubsystem shooter;
    private boolean enabled;
    private boolean lastA;
    private boolean lastB;
    private boolean feeding;

    @Override public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        robot = new RobotHardware();
        robot.initShooter(hardwareMap);
        robot.initIntake(hardwareMap);
        robot.ballStop = hardwareMap.get(Servo.class, "ballStop");
        VoltageSensor voltage = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            voltage = sensor;
            break;
        }
        if (voltage == null) throw new IllegalStateException("Minnie: voltage sensor not found");
        shooter = new ShooterSubsystem(robot, voltage);
        safeStop();
        telemetry.addLine("A: Shooter ON/OFF | B: emergency motor stop");
        telemetry.addLine("Hold RT to feed (ready gate configurable on Dashboard)");
        telemetry.addLine("FTC Dashboard: adjust RPM, PIDF and FEED_POWER");
        telemetry.update();
    }

    @Override public void start() {
        safeStop();
        lastA = gamepad1.a;
        lastB = gamepad1.b;
    }

    @Override public void loop() {
        if (gamepad1.b && !lastB) safeStop();
        lastB = gamepad1.b;
        if (gamepad1.a && !lastA) {
            enabled = !enabled;
            shooter.resetPID();
            if (!enabled) safeStop();
        }
        lastA = gamepad1.a;

        shooter.setTargetRPM(Math.max(0.0, Math.min(RobotConstants.SHOOTER_MAX_RPM, TARGET_RPM)));
        shooter.setkP(KP);
        shooter.setkI(KI);
        shooter.setkD(KD);
        shooter.setkF(KF);
        shooter.setNominalVoltage(Math.max(1.0, NOMINAL_VOLTAGE));
        shooter.setRpmTolerance(Math.max(0.0, READY_TOLERANCE_RPM));

        if (enabled) {
            shooter.update();
        } else {
            // Do not call update() while disabled: that could restart the motor.
            shooter.stop();
        }

        feeding = enabled && gamepad1.right_trigger > 0.25
                && (!REQUIRE_READY_TO_FEED || shooter.isReady());
        double feedPower = Math.max(-1.0, Math.min(1.0, FEED_POWER));
        robot.ballpath.setPower(feeding ? feedPower : 0.0);
        if (feeding) shooter.openBlock(); else shooter.closeBlock();
        robot.intake.setPower(0.0);

        double measuredRPM = robot.getShooterRPM();
        telemetry.addData("Shooter enabled", enabled);
        telemetry.addData("Target RPM", "%.1f", shooter.getTargetRPM());
        telemetry.addData("Actual RPM", "%.1f", measuredRPM);
        telemetry.addData("RPM error", "%.1f", shooter.getTargetRPM() - measuredRPM);
        telemetry.addData("Ready", enabled && shooter.isReady());
        telemetry.addData("Motor power", "%.4f", enabled ? shooter.getCurrentPower() : 0.0);
        telemetry.addData("Battery voltage", "%.2f", shooter.getBatteryVoltage());
        telemetry.addData("Feed active", feeding);
        telemetry.addData("Feed power", "%.3f", feeding ? feedPower : 0.0);
        telemetry.addData("F term", "%.5f", shooter.getfOutput());
        telemetry.addData("P term", "%.5f", shooter.getpOutput());
        telemetry.addData("I term", "%.5f", shooter.getiOutput());
        telemetry.addData("D term", "%.5f", shooter.getdOutput());
        telemetry.addLine("A toggle shooter | B STOP | Hold RT to feed");
        telemetry.update();
    }

    private void safeStop() {
        enabled = false;
        feeding = false;
        if (robot != null) {
            if (robot.ballpath != null) robot.ballpath.setPower(0.0);
            if (robot.intake != null) robot.intake.setPower(0.0);
        }
        if (shooter != null) {
            shooter.stop();
            shooter.closeBlock();
        }
    }

    @Override public void stop() { safeStop(); }
}
