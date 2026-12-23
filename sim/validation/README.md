# M1.0 直线纠偏试验版验证

工程根目录运行：

```powershell
.\sim\validation\run.ps1
```

优先使用 `D:\mingw64\bin\gcc.exe`，否则使用 PATH 中的 GCC。共 21 个程序，失败立即停止。它们不编入 MCU。

本次新增：

- `test_sensor_turn.c`：SPEED TEST 和随机普通跟线不受旧航向/角速度/积分干扰；中心清转向，真实左右探头保留纠偏；地图窗口短闪白不预判转弯；满圈无分叉不选出口，急停保持。
- `test_sensor_turn_stable.c`：同样验证 LINE，直接使用实际定圈控制器。
- `test_random_sensor_guidance.c`：随机模式的中心及左右内侧探头命令，在不同历史航向和角速度下具有相同差速。

其余 18 个程序包括 M1.0 的双向折角、两尺寸环岛、中心闪白、出口图样、yaw 门槛、动态恢复、模式隔离、真实菜单、Flash 参数迁移、速度过渡与 MPU 闭环。

`results.txt` 为最终全部通过输出，`keil-build.log` 为最终全量构建记录，`build-verification.json` 为生成时的容量和参数页边界检查。交付只保留工程、源码和文字记录，没有 HEX/ZIP/EXE/AXF。

`baseline-X1.8-dynamics.txt` 及其他 baseline/reference 文件属于历史对照。实车尚未测试。
