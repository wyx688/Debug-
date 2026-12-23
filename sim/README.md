# M1.0 电脑仿真

`sim.c` 默认运行速度测试控制器，使用差速车运动学、模拟编码器与 yaw。指定最后一个参数 `line` 可运行本轮修改后的定圈控制器。参数、真实 I²C 和实车安装误差另行验证。

在安装 MinGW GCC 的终端，从本目录编译：

```powershell
gcc -std=gnu99 -O2 -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -I ../Hardware -I ../Start -I ../Library -I ../User -I ../System sim.c ../Hardware/LapTrack.c ../Hardware/MotionControl.c ../Hardware/TrackSensors.c ../Hardware/TrackProfile.c ../Hardware/StableTrack.c -lm -o sim.exe
gcc -std=gnu99 -O2 -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -I ../Hardware -I ../Start -I ../Library -I ../User -I ../System sim2.c ../Hardware/LapTrack.c ../Hardware/TrackSensors.c ../Hardware/TrackProfile.c ../Hardware/StableTrack.c -lm -o seq.exe
```

```powershell
./sim.exe straight 12000 0
./sim.exe straight 12000 0 15 70 0 1 line
./sim.exe hex 30000 1
./seq.exe cross
```

`sim2.c` 用固定图样序列隔离检查速度测试状态机。`validation/run.ps1` 包含两套模式的实际入口与参数隔离对照，是本轮主要的专项检查入口。仿真抓地力、探头几何和电机动态属于模型设定，实车需单独验证。
