# sim/ 主机仿真（可选，验证控制逻辑用）

不用 Keil、不用上车，就能在电脑上跑 Hardware/Track_Control.c。做法是把这个 .c 直接 #include 进来，再自己实现电机/编码器/探头这几个外部接口，所以能看到固件里的 static 变量。

## 需要什么

- MinGW-w64 的 gcc（任意 64 位版本都行）
- 别的都不用装

## 编译

在 sim/ 目录里：

    gcc -std=gnu99 -O2 -I inc -I ../Hardware sim.c -lm -o sim3.exe

sim.c 默认用 ../Hardware/Track_Control.c（见文件开头的 TRACK_SRC），要测别的版本就加 -DTRACK_SRC=\"路径\"。

## 用法

    sim3.exe <场景> <毫秒> <trace> [pitch] [baroff] [barlat] [gainL]

| 参数 | 含义 | 默认 |
|---|---|---|
| 场景 | straight / gap / seek / deadend / hex / cross / box / corner / step | - |
| 毫秒 | 仿真时长 | - |
| trace | 1 每 360ms 打一行（含 x,y,th,bits,cmd,状态机），0 只打摘要 | - |
| pitch | 探头间距 mm | 15 |
| baroff | 探头排离车轴多远 mm | 70 |
| barlat | 探头排横向偏移 mm（模拟装歪了） | 0 |
| gainL | 左电机增益（0.93 = 左边弱 7%） | 1.0 |

## 场景

- **straight** 1600mm 直道
- **gap** 直道 + 120mm 缺口（断路算法该过的那个）
- **seek** 直道 + 250mm 大缺口（故意超预算，看防丢线搜索能不能救回来）
- **deadend** 线在 x=1200 处直接断掉（看搜索失败后能不能停车锁死）
- **hex** 六边形环岛（第三个参数之后可以带边长，默认 440）
- **cross** 纯十字、**box** 400 方框、**corner** 90° 直角（看会不会误进环 / 误搜索）
- **step** 起始横向偏差 8mm（看回正速度，摘要里的 settle / tail）

## 注意

仿真里的物理是一阶模型（v=0.95*pwm、60ms 滞后、差速转弯），**只能验证控制逻辑对不对，不能代替实车**。实车打滑、电池电压、地面反光都会让结果差很多。
