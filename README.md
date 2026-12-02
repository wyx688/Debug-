# Pro5.0 —— 按 LINE8.0 的思路重做驱动（要它的稳）

Pro4.0 的环岛和停车是好的，但驱动那一层为了“快”加了一堆东西（直道提速到 390、速度削减、
位置滤波、转向限幅、24 ms 控制周期）。在实车上这些叠加起来就是你说的“乱晃”：
车头一直在小幅修、修过头再拉回来，进环岛的接点一晃就扫不到，扫到了也已经偏出 60° 的分叉。

LINE8.0 是一套非常朴素的驱动：**一个基准速度 + 一个 PID + 一个死区，别的都没有**。
你反馈它稳，是因为它没有可以互相打架的环节。Pro5.0 就是把驱动换回这套，
环岛（Ring_Mission）和里程停车（LAP_STOP_MODE）原样保留。

---

## 一、改了什么

全部在 `Hardware/Track_Control.c` 的宏上，一行代码逻辑都没动（环岛/断路/摆头代码完全没碰）：

| 宏 | Pro4.0 | Pro5.0 | 作用 |
|---|---|---|---|
| `TRACK_STRAIGHT_OUTPUT_PWM` | 230 | **260** | 直道不再单独给一个速度，跟基准速度一样 → 彻底没有“直道/非直道”切换 |
| `TRACK_MAX_SPEED_CUT` | 32 | **0** | 关掉直道“跑快了就减油门”的机制 |
| `TRACK_BASE_SLEW` | 9 | **4000** | 基准速度不再逐周期爬坡（现在它本来就是常数，等于无效） |
| `TRACK_CORR_SLEW` | 60 | **4000** | 转向量不再限幅，PID 说给多少就给多少 |
| `TRACK_POS_FILTER_DIV` | 2 | **1** | 关掉位置 EMA 滤波（除以 1 = 原值直通） |
| `TRACK_CENTER_DEADBAND` | 10 | **15** | 回到 LINE8.0 的死区：偏差 ≤15 就不修，省掉一堆无意义的小抖动 |
| `LINE_PERIOD_MS`（CarMenu.c） | 24 | **36** | 控制周期回到 36 ms，跟 LINE8.0 一样 |

结果：主循环回到 LINE8.0 的形态 ——

```
position = 加权平均(-2 -1 0 +1 +2)，黑点数>0 才有效
base     = 260 - |position| * 35 / 200   （下限 180）
corr     = PID(Kp 1300, Ki 2, Kd 200) / 1000
left     = base + corr,  right = base - corr
```

对比的是 Pro4.0 的那条链：`base 260↔230 切换 → 减 speedCut → 位置 EMA → PID → 限幅 ±60 → 24 ms`。
每一环单独看都合理，串起来就会互相追着跑。

## 二、保留没动的部分

- **环岛 Ring_Mission**（Pro4.0 的计划式状态机）：入环 → 沿边 → 顶点转角 → 出环滑行 300 计数。
  参数（`RING_EDGE_MM` / `RING_ENTRY_LEAD` / `RING_ENTER_ANGLE` / `RING_CORNERS` …）没改。
- **停车**：`LAP_STOP_MODE 2`（里程 14000 mm ±5% + 横线确认）。
- **防丢线摆头 Track_LostSeek**：全白时左右摆头找线，按编码器轮差算角度。
- **断路 Gap / 强制回中 / 支路修正**：一律没动。

## 三、仿真结果（D:/AI files/sim/sim.c，物理模型 pitch 12 / baroff 70 / barlat 2 / gainL 0.93）

| 场景 | 结果 |
|---|---|
| 直道 6 s | 稳态摆动 0.37 mm（Pro4.0 是 0.48 mm），全程 260/260 不再有速度跳变 |
| 六边形环岛（边长 440，扰动车况） | 绕满一圈回到主线，`x=3596 y=0.7 θ=360.4°` |
| 六边形环岛（理想车况） | `x=3977 y=3.6 θ=359.8°` |
| 120 mm 断路 | 正常穿过，`x=1806 y=0.8` |
| 90° 直角弯 | 正常拐弯，`x=1499 y=972 θ=89.9°`，不误入环岛 |
| 250 mm 大断口 | 摆头找到线继续走，`x=3350` |
| 断头路 | 12 s 后停车锁死 |

编译：`Program Size: Code=36888 RO-data=8876 RW-data=180 ZI-data=4556`，**0 Error(s), 0 Warning(s)**。

## 四、实车怎么微调

只有三个数值得动，全在 `Hardware/Track_Control.c` 顶上：

1. **整体偏慢** → `TRACK_BASE_PWM` 260 → 280/300（一次加 20，别一次跳太多）。
2. **直道上还是有点左右蹭** → `TRACK_CENTER_DEADBAND` 15 → 18；再不行 `TRACK_PID_KD` 200 → 260（加阻尼）。
3. **弯道太冲、甩出去** → `TRACK_TURN_SLOWDOWN` 35 → 45（弯里降速更多），或 `TRACK_TURN_BASE_MIN` 180 → 160。

**不要**再把 `TRACK_CORR_SLEW` / `TRACK_POS_FILTER_DIV` / `LINE_PERIOD_MS` 改回 Pro4.0 的值，
那正是这次要拿掉的东西；如果改回去，现象会回到“乱晃、进不去环岛”。

## 五、验证程度（说实话）

- 仿真已验证：直道、120 mm 断口、250 mm 大断口、90° 直角、400 mm 方框、六边形环岛（两种车况）、断头路。
- **实车必须自己跑**。仿真的电机滞后是一阶 60 ms，真实小车还有轮胎打滑、摩擦、电池压降。
- 已知没解决的：400 mm 方框的左侧竖边（T 形口）有机会被当成环岛入口拐进去 —— Pro4.0 也有，
  这是老问题；真赛道上如果那个方框要直行通过，跑的时候留意一下。

## 六、文件

| 文件 | 说明 |
|---|---|
| `Project.uvprojx` | Keil 工程（STM32F103C8） |
| `Hardware/Track_Control.c` | 循迹 + 环岛 + 断路 + 摆头（本次改的就是它顶上的宏） |
| `Hardware/CarMenu.c` | 主循环（`LINE_PERIOD_MS 36U`） |
| `Hardware/LapTrack.c` | 记圈 + 里程停车 |
| `Hardware/App_Config.h` | 引脚、环岛参数（中文注释） |
| `build/Target 1/Project.hex` | 直接烧这个 |
| `sim/` | 主机仿真（gcc 编，不用改工程） |

烧写：Keil 打开 `Project.uvprojx` → `Project.hex` 已经生成 → 用 ST-Link Utility / Keil 下载即可。