package org.firstinspires.ftc.teamcode.minnie.subsystems;

import org.firstinspires.ftc.teamcode.minnie.RobotConstants;
import org.firstinspires.ftc.teamcode.minnie.hardware.RobotHardware;

/**
 * Minnie unified ball handling: intake, ballpath, full-ball detection,
 * release-triggered 0.5s reverse, shooter feed interlock and blocker.
 * Single owner of intake/ballpath commands in TeleOp.
 */
public class IntakeSubsystem {
    /** Original uploaded code treated sensor.getState()==true as detected. */
    public static boolean SENSOR_ACTIVE_LOW = false;
    public static long SENSOR_DEBOUNCE_NS = 100_000_000L;
    public static long RELEASE_REVERSE_NS = 500_000_000L;

    private final RobotHardware hardware;
    private final ShooterSubsystem shooter;
    private long detectedSince, readySince, reverseStarted;
    // Timestamp when block opening command was first issued (during current RT hold).
    private long blockOpenedSinceNs = 0;
    private boolean full, sawFullWhileHeld, reversing, feedUnlocked;
    private String mode = "IDLE";

    public IntakeSubsystem(RobotHardware hardware, ShooterSubsystem shooter) {
        this.hardware = hardware;
        this.shooter = shooter;
    }

    private void readFullSensor(long nowNs) {
        boolean detected = SENSOR_ACTIVE_LOW ?
                !hardware.sensor.getState() : hardware.sensor.getState();
        if (!detected) {
            detectedSince = 0;
            full = false;
        } else {
            if (detectedSince == 0) detectedSince = nowNs;
            full = nowNs - detectedSince >= SENSOR_DEBOUNCE_NS;
        }
    }

    /** Call once per loop, after shooter.update(). Priority: reverse > fire > collect. */
    public void update(boolean collect, boolean reverse, boolean shoot, long nowNs) {
        update(collect, reverse, shoot, true, false, nowNs);
    }

    private static final long MANUAL_BALLPATH_REVERSE_NS = 200_000_000L;
    private long manualBlockOpenedAtNs;

    private static long blockTravelTimeNs() {
        return (long) (Math.max(0.0, RobotConstants.BLOCK_TO_FEED_DELAY_SEC) * 1_000_000_000L);
    }

    private void updateManualBlockCycle(boolean requested, boolean interrupted, long nowNs) {
        if (interrupted) {
            manualBlockOpenedAtNs = 0;
            return;
        }
        if (manualBlockOpenedAtNs == 0) {
            if (requested) manualBlockOpenedAtNs = nowNs;
        } else if (nowNs - manualBlockOpenedAtNs >= blockTravelTimeNs() + MANUAL_BALLPATH_REVERSE_NS) {
            manualBlockOpenedAtNs = 0;
        }
    }

    public void update(boolean collect, boolean reverse, boolean shoot, boolean aimAllowed, boolean pulseBlock, long nowNs) {
        readFullSensor(nowNs);
        boolean requestFire = shoot && aimAllowed && !reverse;
        if (!requestFire) {
            feedUnlocked = false;
            readySince = 0;
            blockOpenedSinceNs = 0;
        } else if (shooter.isReady()) {
            if (readySince == 0) readySince = nowNs;
            if ((nowNs - readySince) / 1e9 >= RobotConstants.SHOOTER_READY_CONFIRM_SEC) {
                feedUnlocked = true;
            }
        } else if (!feedUnlocked) {
            readySince = 0;
        }

        updateManualBlockCycle(pulseBlock, collect || reverse || shoot, nowNs);

        double intakePower = 0;
        double pathPower = 0;
        boolean openBlock = false;
        if (reverse) {
            resetCollectionCycle();
            intakePower = RobotConstants.OUTTAKE_POWER;
            pathPower = RobotConstants.BALLPATH_OUTTAKE_POWER;
            mode = "REVERSE_INTAKE";
        } else if (shoot) {
            resetCollectionCycle();
            if (feedUnlocked) {
                openBlock = true;
                if (blockOpenedSinceNs == 0) {
                    blockOpenedSinceNs = nowNs;
                }
                if (nowNs - blockOpenedSinceNs >= blockTravelTimeNs()) {
                    pathPower = RobotConstants.AUTO_FEED_POWER;
                    mode = "FIRING";
                } else {
                    pathPower = 0;
                    mode = "WAIT_BLOCK";
                }
            } else {
                blockOpenedSinceNs = 0;
                mode = aimAllowed ? "WAIT_RPM" : "WAIT_AIM";
            }
        } else if (manualBlockOpenedAtNs != 0) {
            resetCollectionCycle();
            openBlock = true;
            if (nowNs - manualBlockOpenedAtNs >= blockTravelTimeNs()) {
                pathPower = RobotConstants.BALLPATH_OUTTAKE_POWER;
                mode = "MANUAL_BLOCK_REVERSE";
            } else {
                mode = "MANUAL_BLOCK_OPENING";
            }
        } else if (collect) {
            // LT held: keep collecting even when full, as in V1.
            reversing = false;
            if (full) sawFullWhileHeld = true;
            intakePower = RobotConstants.INTAKE_POWER;
            pathPower = RobotConstants.BALLPATH_INTAKE_POWER;
            mode = "COLLECT";
        } else {
            if (sawFullWhileHeld) {
                sawFullWhileHeld = false;
                reversing = true;
                reverseStarted = nowNs;
            }
            if (reversing && nowNs - reverseStarted < RELEASE_REVERSE_NS) {
                intakePower = RobotConstants.OUTTAKE_POWER;
                mode = "REVERSE_INTAKE";
            } else {
                reversing = false;
                mode = "STOP";
            }
        }
        // Issue the block command before any ballpath motor command.
        if (openBlock) shooter.openBlock(); else shooter.closeBlock();
        hardware.intake.setPower(intakePower);
        hardware.ballpath.setPower(pathPower);
    }

    private void resetCollectionCycle() {
        sawFullWhileHeld = false;
        reversing = false;
        reverseStarted = 0;
    }

    public boolean isFull() { return full; }
    public boolean isFeedUnlocked() { return feedUnlocked; }
    public String getMode() { return mode; }

    public void stop() {
        manualBlockOpenedAtNs = 0;
        resetCollectionCycle();
        feedUnlocked = false;
        blockOpenedSinceNs = 0;
        readySince = detectedSince = 0;
        full = false;
        mode = "STOP";
        hardware.intake.setPower(0);
        hardware.ballpath.setPower(0);
        shooter.closeBlock();
    }
}
