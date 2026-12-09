package org.firstinspires.ftc.teamcode.minnie.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.minnie.subsystems.FlowerSubsystem;
import org.firstinspires.ftc.teamcode.minnie.RobotConstants;

public class RobotHardware {
    // goBILDA Pinpoint 里程计
    public GoBildaPinpointDriver odo;

    // 吸取系统
    public DcMotorEx intake;  //吸取电机
    public DcMotorEx ballpath; //独立球路输送电机，配置名称小写ballpath
    public DigitalChannel sensor;

    //shooter initial
    public DcMotorEx shoot;
//TODO:这些之后加上，以下注释皆为未完成
    // 发射系统
//    public DcMotorEx shooter1;
//    public DcMotorEx shooter2;

//    // 距离传感器（球路检测，数字信号）
//    public DigitalChannel disF;  // 最外侧
//    public DigitalChannel disM;  // 中间
//    public DigitalChannel disB;  // 最里面（靠近shooter）

//    // LED灯（PWM信号控制）
//    public Servo ledL;
//    public Servo ledR;

    // LED control by PWM servo output, Hardware Configuration name: led
    public Servo led;

    // 舵机

    public Servo flower;  //花铲舵机
    public Servo ballStop;  //球路挡板舵机
    public Servo turret;  //炮台舵机

    private HardwareMap hwMap;

    public void init(HardwareMap ahwMap) {
        hwMap = ahwMap;

        // 初始化Pinpoint里程计
        odo = hwMap.get(GoBildaPinpointDriver.class, "odo");
        //odo.setOffsets(-84.0, -168.0, );
//        odo.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        odo.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        odo.resetPosAndIMU();

        // 初始化吸取系统
        initIntake(hwMap);

//        // 初始化发射系统
//        shooter1 = hwMap.get(DcMotorEx.class, "shooter1");
//        shooter2 = hwMap.get(DcMotorEx.class, "shooter2");
//        block = hwMap.get(Servo.class, "block");
//        shooter1.setDirection(DcMotor.Direction.REVERSE);
//        shooter2.setDirection(DcMotor.Direction.REVERSE);
//        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//        // shooter1/shooter2由同步带刚性连接，转速由shooter1的码盘统一测量、
//        // 由外部PID统一计算功率后镜像给两个电机，因此两者都用RUN_WITHOUT_ENCODER，
//        // 避免电机内部再叠加一层基于编码器的闭环（shooter2甚至没有码盘接线）
//        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
//
//        // 初始化距离传感器
//        disF = hwMap.get(DigitalChannel.class, "disF");
//        disM = hwMap.get(DigitalChannel.class, "disM");
//        disB = hwMap.get(DigitalChannel.class, "disB");
//        disF.setMode(DigitalChannel.Mode.INPUT);
//        disM.setMode(DigitalChannel.Mode.INPUT);
//        disB.setMode(DigitalChannel.Mode.INPUT);

//        // 初始化LED灯
//        ledL = hwMap.get(Servo.class, "ledL");
//        ledR = hwMap.get(Servo.class, "ledR");

        initLed(hwMap);

        // 初始化舵机
        flower = hwMap.get(Servo.class, "flower");
        ballStop = hwMap.get(Servo.class, "ballStop");
        initTurret(hwMap);
    }

    /** Connect a servo-style PWM LED driver as "led" in Hardware Configuration. */
    public void initLed(HardwareMap hardwareMap) {
        led = hardwareMap.get(Servo.class, "led");
        led.setDirection(Servo.Direction.FORWARD);
        if (led instanceof ServoImplEx) {
            ((ServoImplEx) led).setPwmEnable();
        }
        led.setPosition(RobotConstants.LED_RED_POS); // not yet aimed
    }

    /** 只初始化吸球与球路，供Basic手动和自动共同使用。 */
    public void initIntake(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setPower(0);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        ballpath = hardwareMap.get(DcMotorEx.class, "ballpath");
        ballpath.setPower(0);

        // TODO: 实测正功率是否向内输送；相反时只将此处改为REVERSE。(我似乎改完了)
        ballpath.setDirection(DcMotorSimple.Direction.FORWARD);
        ballpath.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        ballpath.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** 普通位置舵机，与flower/ballStop一样使用setPosition。 */
    public void initTurret(HardwareMap hardwareMap) {
        turret = hardwareMap.get(Servo.class, "turret");
        turret.setDirection(Servo.Direction.FORWARD);
        turret.scaleRange(0.0, 1.0);
        // 恢复该端口PWM，避免上一次测试禁用输出后仍保持禁用。
        // 不修改脉宽规格，不把普通舵机当连续旋转舵机使用。
        if (turret instanceof ServoImplEx) {
            ((ServoImplEx) turret).setPwmEnable();
        }
    }

    public void updateOdo() { odo.update(); }

    public void resetHeading() { odo.resetPosAndIMU(); }

    public double getHeading() { return odo.getHeading(AngleUnit.RADIANS); }
    public void initShooter(HardwareMap hardwareMap) {
        shoot = hardwareMap.get(DcMotorEx.class, "shoot");
        shoot.setPower(0);
        shoot.setDirection(DcMotor.Direction.REVERSE);
        shoot.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shoot.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
    public void initBallSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.get(DigitalChannel.class, "sensor");
        sensor.setMode(DigitalChannel.Mode.INPUT);
    }

    // 读取shoot电机编码器，换算RPM
    public double getShooterRPM() {
        double ticksPerSecond = shoot.getVelocity();
        return ticksPerSecond / RobotConstants.SHOOTER_TICKS_PER_REV * 60.0;
    }

    public double getShooterMaxRPM() {
        return RobotConstants.SHOOTER_MAX_RPM;
    }
}