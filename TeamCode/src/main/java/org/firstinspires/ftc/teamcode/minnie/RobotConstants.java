package org.firstinspires.ftc.teamcode.minnie;

/**
 * 米妮Minnie 机器人统一常量配置
 * 包含：
 * - Shooter PID 参数
 * - Servo 位置常量
 * - LED 颜色常量
 * - 传感器阈值
 * - 电压补偿参数
 */
public class RobotConstants {

    // Physical robot envelope (inches). Do NOT substitute for turret pivot offset.
    public static final double ROBOT_LENGTH_IN = 14.50;
    public static final double ROBOT_WIDTH_IN = 14.25;

    // Turret: 180-degree usable sweep, centered at servo 0.5 facing robot rear.
    // Positive position (0.5 -> 1.0) = CCW toward robot right.
    // Both sides have a 90-degree limit; remaining 180 degrees are unreachable.
    // Verify mechanical limits before running.
    public static double TURRET_CENTER_POS = 0.500;
    public static double TURRET_MIN_POS = 0.000;
    public static double TURRET_MAX_POS = 1.000;
    public static double TURRET_HALF_RANGE_DEG = 90.0;
    public static double TURRET_SERVO_SIGN = 1.0;
    // Offsets are measured from robot position origin: +forward, +left (inches).
    public static double TURRET_FORWARD_IN = 0.0;
    public static double TURRET_LEFT_IN = 0.0;

    // Default non-inherited practice Pose; adjust after confirming Minnie start location.
    public static double TELEOP_START_X = 7.50;
    public static double TELEOP_START_Y = 7.50;
    public static double RDFSTART_X=9;
    public static double RDFSTART_Y=88.6;
    public static double RDFSTART_HEADING=0;



    public static double TELEOP_START_HEADING_DEG = 90.0;

    // Existing Hive target values from the uploaded TeleOp, NOT re-measured.
    public static double HIVE1_X = 55, HIVE1_Y = 56.8;//HIVE1_X = 58.0, HIVE1_Y = 61.0;
    public static double HIVE2_X = 55, HIVE2_Y = 84.0;//HIVE2_X = 53.0, HIVE2_Y = 81.0;
    public static double FIELD_SPLIT_Y = 70.0;
    // Shared high-Hive aiming correction (degrees). Applies in BOTH Auto and TeleOp.
    // At (58.9,129.9,90 deg), Hive2=(53,81) -> servo 0.5 after this trim.
    // This is a one-point calibration; verify on other shooting locations.


    //todo:hive角度调试
    //hive1 4度左右

    //这里根据车辆自行调整
    public static double HIVE2_AIM_TRIM_DEG = 7.21;;//init:6.8797324654/6.47
    public static double HIVE1_AIM_TRIM_DEG=-0.9;//-0.9




    // Driver controls.
    public static double DRIVE_SPEED = 0.95;
    public static double DRIVE_SLOW_SPEED = 0.20;
    public static double ROTATE_SCALE = 0.65;//7.5
    public static double JOYSTICK_DEADZONE = 0.05;
    public static double DRIVER_FORWARD_DEG = 0.0;
    public static double TURRET_MANUAL_STEP = 0.0025;

    // =========================================================
    // Shooter 参数
    // =========================================================

    /** Shooter 默认目标转速 (RPM) */
    public static final double SHOOTER_TARGET_RPM = 3475.0;

    public static final double SHOOTER_AUTO_TARGET_RPM=3475.0;
    /** 自动发射间隔期间的低转速待机。 */
    public static final double SHOOTER_IDLE_RPM = 2000.0;
    /** 自动路线速度参数；沿用twoFlipWithFull当前的0.75。 */
    public static final double AUTO_TRAVEL_SPEED = 0.9;
    /** 等待路径到点的最大秒数；超时后停当前路径并进入下一case。 */
    public static final double AUTO_PATH_TIMEOUT_SEC = 3.0;
    /** 发射阶段最大秒数；超时关锁停送料并跳过本轮。 */
    public static final double AUTO_FIRE_TIMEOUT_SEC = 8.0;
    public static final double AUTO_FIRE_DURATION_SEC = 1.5;
    public static final double AUTO_FEED_POWER = -0.65;
    /** 放铲并向前到点后，原地吸球800ms。 */
    public static final double AUTO_FLOWER_INTAKE_SEC = 0.8;


    /** Shooter RPM 允许误差（第一球发射条件） */
    public static final double SHOOTER_RPM_TOLERANCE = 42;

    /** 第一球转速连续合格确认时间（秒）；后续按住RT连续送料。 */
    public static final double SHOOTER_READY_CONFIRM_SEC = 0.1;

    /** 每次RT起速先满功率，达到目标的95%后切回PIDF；需实机确认超调。 */
    public static final double SHOOTER_SPINUP_HANDOFF_RATIO = 0.99;

    /** Shooter 电机编码器分辨率 (ticks/转) */
    public static final double SHOOTER_TICKS_PER_REV = 28.0;

    /** Shooter 电机最大转速 (RPM) */
    public static final double SHOOTER_MAX_RPM = 3550.0;//3560
    /** Block 发出打开指令后，延迟多久启动 Feed */
    public static final double BLOCK_TO_FEED_DELAY_SEC = 0.15;


    // =========================================================
    // Shooter PIDF 参数
    // =========================================================

    /** Feed Forward 系数 */
    public static final double SHOOTER_KF = 0.000186; //该参数不用调，学生不可私自改动
    /** 比例系数 */
    public static final double SHOOTER_KP = 0.000550; //

    /** 积分系数 */
    public static final double SHOOTER_KI = 0.0; // 该参数基本不用动

    /** 微分系数 */
    public static final double SHOOTER_KD = 0.0000010; //

    /** I 项最大允许贡献的 motor power */
    public static final double SHOOTER_MAX_INTEGRAL_OUTPUT = 0.20;


    // =========================================================
    // 电压补偿
    // =========================================================

    /** 标准电压 (V) */
    public static final double NOMINAL_VOLTAGE = 13;


    // =========================================================
    // Intake / Feed 参数
    // =========================================================

    /** Intake 吸球功率 */
    public static final double INTAKE_POWER = 1.0;

    /** Intake 吐球功率 */
    public static final double OUTTAKE_POWER = -1.0;

    /** 独立球路向内输送/向外退出功率 */
    public static final double BALLPATH_INTAKE_POWER = -0.45;
    public static final double BALLPATH_OUTTAKE_POWER = 0.45;

    /** 发射时 Feed 速度 */
    public static final double FEED_POWER = 0.45;


    // =========================================================
    // Servo 位置常量
    // =================== hnbhb======================================

    /** Block 舵机 - 关闭位置 */
    public static final double BLOCK_CLOSE = 0.45; //0.6

    /** Block 舵机 - 打开位置 */
    public static final double BLOCK_OPEN = 0.25;  //0.8

    /** Intake 舵机 - 抬起位置 */
    public static final double INTAKE_UP = 0.6;

    /** Intake 舵机 - 放下位置 */
    public static final double INTAKE_DOWN = 0.5;

    /** Flower 舵机 - 放下位置 */
    public static final double FLOWER_DOWN = 0.2; //0.24

    /** Flower 舵机 - 抬起位置 */
    public static final double FLOWER_UP = 0.51; //0.57


    // =========================================================
    // LED 颜色常量
    // =========================================================

    // PWM-servo-position color values for goBILDA-style PWM LED modules.
    // Adjust to your specific LED module if its color table differs.
    public static double LED_RED_POS = 0.280;
    public static double LED_GREEN_POS = 0.500;

    /** LED 深蓝色（满球提示） */
    public static final double LED_DEEP_BLUE = 0.615;

    /** LED 关闭 */
    public static final double LED_OFF = 0.0;

    /** LED 默认颜色 */
    public static final double LED_DEFAULT = 0.48;


    // =========================================================
    // 传感器
    // =========================================================

    /**
     * 满球判断：
     * disF && disM && disB
     *
     * 三个数字传感器：
     * disF = 最外侧
     * disM = 中间
     * disB = 最内侧（靠近 Shooter）
     */
}
