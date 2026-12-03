# sim —— 电脑上的循迹仿真（可选工具，不影响编译烧写）

把真实的 `Hardware/Track_Control.c` 直接 `#include` 进来，配一个 5 探头 + 差速运动学的赛道模型，
不开车就能看控制逻辑会不会抖、会不会进环、会不会卡在缺口。

## 编译（MinGW / gcc）

```bash
cd MAX-MPU1.3/sim
gcc -std=gnu99 -O2 -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -I ../Hardware -I ../Start -I ../Library -I ../User -I ../System sim.c ../Hardware/LapTrack.c -lm -o sim.exe
gcc -std=gnu99 -O2 -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -I ../Hardware -I ../Start -I ../Library -I ../User -I ../System sim2.c ../Hardware/LapTrack.c -lm -o seq.exe
```

## 用法

```bash
./sim.exe straight 12000 0        # 直道
./sim.exe gap      12000 0        # 120mm 缺口
./sim.exe hex      30000 1        # 边长 440 的六边形环岛（trace=1 每 360ms 打一行）
```

参数：`<straight|gap|hex|cross> <毫秒> <trace 0/1> [探头间距] [探头前伸] [探头横向偏置] [左电机增益]`

`seq.exe` 是序列仿真：直接喂 bits 序列，看状态机怎么响应（`vertex`/`cross`/`elbow`/`wide` 四个场景写死在 sim2.c 里）。

仿真只用来验证控制逻辑，**参数（探头高度、线宽、电机差速）和实车不一样，结果只能参考**。
