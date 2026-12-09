# FTC-24567-Hero-Biobuzz

FTC 24567 队的 BIOBUZZ 机器人 Android Studio 工程。比赛程序位于 [TeamCode 的 minnie 包](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/minnie)。
本程序基于场地坐标制作AutoAim，无视觉识别

| 目录 | 内容 |
| --- | --- |
| [opmodes/auto](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/minnie/opmodes/auto) | 自动路线，包括 MinnieParkAuto 和 MinnieRedRightAuto412Sequential |
| [opmodes/teleop](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/minnie/opmodes/teleop) | 手动驾驶、吸球、花铲和发射控制 |
| [subsystems](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/minnie/subsystems) | 底盘、花铲、球路、飞轮和炮台 |
| [hardware](TeamCode/src/main/java/org/firstinspires/ftc/teamcode/minnie/hardware) | 机器人硬件映射 |

在 Android Studio 中打开仓库根目录并同步 Gradle。使用项目自带的 Gradle Wrapper 构建调试版：

```sh
./gradlew :TeamCode:assembleDebug
```

FTC SDK 的环境要求和版本说明见 [SDK README](doc/FTC-SDK-README.md)。仓库许可证见 [LICENSE](LICENSE)，工程保留了 [FIRST 的原始许可证](LICENSE-FIRST)。
