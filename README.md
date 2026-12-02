# Pro1.0 —— LINE10.7 的三个毛病修好了

这一版是在 `LINE10.7` 的基础上改的，工程的目录结构、引脚、按键、状态机全部沿用，只动了循迹控制里的三处逻辑。Keil 打开 `Project.uvprojx` 直接编译就是 0 错误 0 警告，`build/Target 1/Project.hex` 可以直接烧。

---

## 一、直道一顿一顿

**原因**：直道判断原来是"中间探头是黑就 390、稍微偏一点就 260"的硬切换（`Track_FollowBase`），
只要最外侧探头闪一下、或者位置值从 0 跳到 50，命令 PWM 就在 260↔390 之间来回跳 130，
同时 PID 的修正量还会在 ×1 和 ×2/3 之间跳。车就一冲一顿。

**改法**：
 | 宏 / 变量 | 原来是 | 现在是 | 作用 |
|---|---|---|---|
 | `TRACK_STRAIGHT_OUTPUT_PWM` | 260 | 230 | 直道基准速度降一点，留出调节余量 |
 | `TRACK_STRAIGHT_CONFIRM` | 无 | 3 | 连续 3 个周期都在直道才算进直道（滞回） |
 | `TRACK_BASE_SLEW` | 无 | 9 | 基准 PWM 每个周期最多变 9，不再瞬跳 |
 | `TRACK_CORR_SLEW` | 无 | 12 | 修正量每周期最多变 12 |
 | `posFiltered` | 无 | 新加 | 位置值一阶滤波（EMA 1/4），压掉 0↔50 的量化跳变 |
 | `TRACK_CUT_DECAY` | 无 | 4 | 直道限速量缓降，不再一下清零 |

文件：`Hardware/Track_Control.c`（`Track_UpdateBase()` / `Track_OnStraight()` / `Track_FollowBase()` / `RunMask()`）

---

## 二、六边形环岛进不去

**原因有两层**：

1. **顶点被当成十字**。两个六边形都是"一个顶点切在主线上"，过顶点时五个探头会同时压黑（`bits==0x1F`）。
   原来的 `Ring_Observe()` 里 `fullCross` 分支把"满黑"一律当作十字路口 → 置 `route.crossing` → `RunJunction` 里
   `if (route.crossing && bits) { Track_SetPwm(205,205); return 1; }` 直接加速直行穿过，**永远进不了环**。
2. **转角目标只有 30°**。六边形的切线是 60°（`RING_HALF_ANGLE` 写的是 30°），就算进了也会贴着内侧蹭出去。

**改法**：

- 新增"对称 V 形"检测：在 `FIND_ENTRY` 且已 armed 时，先看到 `14/15/30/7/28`（中间+两侧同时变宽）并累计一小段行程，
  紧接着 200ms 内出现满黑 `31`，就判定为**六边形顶点**：`route.vertex = 1`、`route.confirmed = RING_ENTRY_SIDE`，
  并且**不再**走 fullCross 直行分支。
- 顶点的确认窗口放宽到 120ms（普通枝还是 40ms），elbow 误判阈值从 480 提到 800，转角目标用 `RING_VERTEX_ANGLE = 523`（60°）。
- 环内交接到 `ON_HEXAGON` 的 yaw 门限，顶点入口时用 400–700（原 166–365）。
- 进环方向由 `App_Config.h` 的 `RING_ENTRY_SIDE` 决定，默认 `-1`（右转 = 顺时针绕一圈）。**如果实车是逆时针跑的，把它改成 `+1`。**

---

## 三、断路走不了

**原因有三层，都是"车停在缺口前不动"的元凶**：

1. **触发条件太苛刻**。断路检测要求 `route.leftSign && route.rightSign`，而这两个值只在
   "环岛入口 + 窄线 + 左右目标都 >0" 时才标定。没标定过 → 断路分支永不触发 →
   `Track_CheckGap()` 直接 `Track_Stop()` + LOST，车就死在缺口前。
2. **失败后不恢复**。`Ring_Fail()` 进入 `JUNCTION_LOST` 后，`Track_Control_Observe()` 第一行就 `return`，
   之后只能按 K1 重新开始。
3. **满黑 240ms 就判整圈结束**。`LapTrack.c` 的 `LINE_BLACK_HOLD_MS=240`：过环岛顶点/宽横线时全黑超过 240ms，
   `stop(LAP_BLACK)` → `Motor_Stop()`，而且主循环只在 `LAP_RUNNING` 时才调用 `RunMask`，
   于是电机停住、永远不会再动（**这就是"车走过去就停在那"的直接原因**）。

**改法**：

- 断路触发去掉左右标定依赖：只要"之前看到过线 + 现在全白"就进入 `GAP_CROSS`；
  若没有编码器标定（`noHeading`），无条件按原方向直行，靠 2200ms 超时收尾。
- 重新咬线的判定增加 `bits==2 / bits==8`（中间只剩一个内探头也算咬上了）。
- `JUNCTION_LOST` 自动恢复：500ms 后若中间探头压线，就 `Track_Control_Reset()` 重新巡线。
- `LapTrack.c`：满黑要持续 **2600ms** 且当前不在环岛/路口流程里才判结束（`LINE_BLACK_STOP_MS`）；
  新增 `tryResume()` —— 如果是 `LAP_BLACK/LAP_LOST/LAP_ENCODER` 停下的，只要中线重新出现 400ms 就自动恢复运行，
  不用再按 K1。

---

## 四、怎么用

1. Keil 打开 `Project.uvprojx`（设备 STM32F103C8），`F7` 编译。
2. 下载 `build/Target 1/Project.hex`（或直接 `F8` 下载）。
3. 上车：主菜单选 **LINE**，按 K1 开始。

## 五、实车调参速查

| 现象 | 改哪里 |
|---|---|
| 直道还是有点抖 | 把 `TRACK_BASE_SLEW` 调小（9→6），或 `posFiltered` 的 1/4 改成 1/8 |
| 直道太慢 | `TRACK_STRAIGHT_OUTPUT_PWM` 230 → 245（先别超过 260） |
| 环岛方向反了 | `App_Config.h` 的 `RING_ENTRY_SIDE` 改 `+1` |
| 环岛转弯不够（出线） | `RING_VERTEX_ANGLE` 523 调大一点（560~600） |
| 过缺口后不咬线 | 把 `GAP_CROSS` 的超时从 2200 调大，或检查电池电压（速度掉太多会冲过头） |
| 进环后一直转圈出不来 | 检查 `Ring_Stripe()` 用的 24/3 外侧探头是不是装反了（左右） |

## 六、验证到什么程度了

代码在电脑上用**纯软件仿真**跑过（`D:\AI files\sim\`，把 `Track_Control.c` 直接编译进一个 5 探头 + 差速运动学的赛道模型）：

- 直道 6s：命令 PWM 稳定在 221–233（改之前是 241↔265 来回跳 24 级），横向偏差 <3mm。
- 六边形（边长 440）：能进 `SELECT_ENTRY` → `ON_HEXAGON`，绕一圈后回到主线。
- 120mm 缺口：正常穿过去并重新咬线。
- 十字、直角 elbow：不会被误判成环岛入口。

**但仿真替代不了实车**：探头高度、线宽、电池电压、电机左右差、地面反光都会影响结果，
一定要上车先低速跑两圈看日志/看车，再按上表微调。

## 七、已知限制

- 环岛仍然是"固定 60° 转向 + 等宽线"的开环时序，没有用陀螺仪/编码器闭环修正角度；车速变化大时需要重调 `RING_VERTEX_ANGLE`。
- 连续折线区（右下角 240/220 连续弯）还是靠 `TRACK_TURN_SLOWDOWN` 减速通过，没有做前瞻。
- `LapTrack.c` 的整圈计圈逻辑没动，只是不再因为满黑轻易停车。

---

改动文件：`Hardware/Track_Control.c`、`Hardware/LapTrack.c`、`Hardware/App_Config.h`
