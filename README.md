# 24电赛车自动行驶小车（立创·地猛星 + 双 DRV8870 无编码器普通 PD 版）

适配 `24电赛车.epro2` 底板：采用双 DRV8870 中心对齐慢衰减 PWM 驱动、8 路灰度循迹（底板 `H1` 加开发板 `H3` 的两根信号线）、MPU6050 航向 PD（`U7`）、OLED（`H2`）、三独立按键、共阳 RGB 指示灯与有源蜂鸣器。

## 先看这三个文件

- `empty.c`：每 10ms 读取 8 路灰度与陀螺仪、扫描三路按键、调用路线状态机，直接把算出的左右轮 PWM 交给双 DRV8870。
- `car.c` 从 `car_tick()` 读起。`run_straight()` 负责直行、确认终点线和前移，`run_arc()` 负责半圆循迹、出口判点和丢线保护。
- `app_config.h` 集中放基础 PWM、两组 PD 参数、判线和转向的时间与角度门槛。

## 怎么用

1. 上电后保持小车静止约 3 秒，等待陀螺仪零偏校准完成（显示 `M1 IDLE OK`）。
2. 待机时按 **SW2（KEY2）** 选择 M1～M4，按 **SW1（KEY1）** 启动。
3. 行驶中按 **SW2（KEY2）** 或 **SW3（KEY3）** 停车。停车自动短路制动约 300ms 后进入 DRV8870 断电滑行休眠。

| 项目 | 路线 |
| --- | --- |
| M1 | A → B |
| M2 | A → B → C → D → A |
| M3 | A → C → B → D → A |
| M4 | M3 连续四圈 |

场地按 AB=1000mm、AD=800mm、半圆半径=400mm 设置，黑线只有 B-C、D-A 两段半圆。M1/M2 出发车头朝 B，M3/M4 出发车头朝 C。出发及每到顶点，蜂鸣器和 RGB 红灯声光提示 200ms（行驶中亮绿灯，完赛亮蓝灯）。

## 怎么定位问题和调参

先用 M1 看直线，再用 M2 看两个半圆。OLED 第三行的 8 位二进制掩码从左到右对应 OUT1～OUT8，`1` 表示该路读到黑线；`Y` 是航向角（度），`P` 是上一个已确认的点，`T` 是任务累计秒数。串口每约 500 ms 打印一次状态、故障、左右轮 `pwm`、`gray` 和 `yaw10`。`yaw10` 的单位是 0.1 度，代码里带 `_rad` 的角度用弧度。

| 实车现象 | 先看哪里 | 参数或代码入口 |
| --- | --- | --- |
| 直线还没扫到 B 就报 `FAULT LINE` | 先确认车头朝向，再量从 A 到探头扫线的时间。白底应读到 `00000000` | 直线慢查 `CAR_STRAIGHT_PWM`。整段允许的时间看 `CAR_STRAIGHT_MAX_MS`，其中包含确认黑线后的前移 |
| 扫过 B 还是报 `FAULT LINE` | 在 CCS 看 `input.line.valid`、`car.saw_white_this_segment`、`car.end_line_confirmed`。默认要连续两帧有效读数才会确认 | 看 `run_straight()` 和 `CAR_STRAIGHT_CONFIRM_MS`。只让中间两路压黑应读到 `00011000` |
| 已到点，轮轴停早或停过 | M1 显示 `DONE OK`、`PB` 时，量轮轴离 B 多远 | 调 `CAR_STRAIGHT_HIT_COAST_MS`。同一速度下，值越大，确认终点线后前移越久 |
| 半圆报 `FAULT LINE` | 看 `car.line_seen` 和 `car.lost_line_ms`。前者表示本段是否曾读到有效黑线，后者遇到有效黑线就清零 | 入弯还没找到线看 `CAR_ARC_FIND_LINE_MS`，跟到线后又丢线看 `CAR_ARC_LOST_LINE_MS` |
| 半圆到点太早或太晚 | 在 `run_arc()` 的两个到点出口看走的是全白累计，还是转角接近 180 度 | 全白出口看 `CAR_ARC_EXIT_MIN_ANGLE_RAD` 和 `CAR_ARC_WHITE_EXIT_MS`，转角出口看 `CAR_ARC_ARRIVAL_MARGIN_RAD` |
| 转向没完成就报 `FAULT TIME` | 在超时判断处看 `car.elapsed_ms`、`car.segment_ms` 和 `car.state`，区分整项超时和单次转向超时 | 看 `car_tick()` 里的 `task_timeout_ms` 和 `CAR_TURN_TIMEOUT_MS` |

故障停车后状态会显示 `FAULT`。可以回看故障前的串口状态，或用 CCS 的 `car.segment` 确认段号。`0`、`2` 为直线，`1`、`3` 为半圆。换段转向时，段号指即将进入的路段。需要打断点时先把驱动轮架空，断点可放在 `car_fail()` 看传入的故障码和调用位置。调参时每次改一项，记录到点状态和轮轴停车位置。

## 底板（`24电赛车`）完整引脚对应表

按 PCB 布局（`U7` MPU6050 朝前为车头，`U5` XT60 电池口在车尾）：

| 底板模块与位号 | 底板网络名 | MSPM0G3507 引脚 | 外设与电平说明 |
| --- | --- | --- | --- |
| **左轮电机** `U3 / CN3` | `BIN1 / BIN2` | `PB2 / PB3` | `TIMA1` 10kHz 中心对齐慢衰减 PWM |
| **右轮电机** `U2 / CN1` | `AIN1 / AIN2` | `PA28 / PA31` | `TIMG7` 10kHz 中心对齐慢衰减 PWM |
| **灰度 OUT1～OUT6**（底板 `H1`） | `OUT1～OUT6` | `PA12 / PA13 / PA25 / PA26 / PA27 / PB9` | 按从左到右的顺序接入 |
| **灰度 OUT7、OUT8**（地猛星排针 `H3`） | `OUT7 / OUT8` | `PB18 / PA7` | 分别接 `H3-10`、`H3-11`，灰度模块与开发板共地 |
| **MPU6050** `U7` | `SDA / SCL / INT` | `PA0 / PA1`（`PB24` 预留） | `I2C0` 400kHz，地址 `0x68`（板载 4.7kΩ 上拉） |
| **OLED 屏幕** `H2` | `OLED_SCL / OLED_SDA` | `PA15 / PA16` | `I2C1` 100kHz，地址 `0x3C` |
| **按键** `SW1 / SW2 / SW3` | `KEY1 / KEY2 / KEY3` | `PB20 / PB19 / PA8` | 底板 10kΩ 上拉，**按下接地（低电平有效）** |
| **有源蜂鸣器** `BUZZER1` | `PA9` (`Q1` S8050) | `PA9` | 5V 有源电磁蜂鸣器，**高电平发声** |
| **共阳 RGB 灯** `LED1` | `RED / GREEN / BLUE` | `PA14 / PA17 / PB8` | 共阳接 3.3V，**低电平点亮** |
| **预留编码器** `CN3(左) / CN1(右)` | `EA2,EB2 / EA1,EB1` | `PB6,PB7 / PA21,PA22` | 当前普通 PD 模式未调用，引脚已预留无冲突 |
| **调试串口**（地猛星 Type-C） | `UART0` | `PA10 (TX) / PA11 (RX)` | 115200 8N1，插地猛星 Type-C 直连电脑 |

## 上车前必做核对与硬件注意

1. **电机方向**：架空测试时左右轮都应向前转，哪侧反了就改 `app_config.h` 中的 `MOTOR_LEFT_FORWARD_SIGN` 或 `MOTOR_RIGHT_FORWARD_SIGN`（`1` 或 `-1`）。
2. **陀螺仪方向**：手拿小车原地逆时针（左转）90°，OLED 上的 `Y` 应变为约 `+90`；若为负则把 `IMU_YAW_SIGN` 改为 `-1.0f`。
3. **8 路灰度顺序与电平**：从车头朝前看，`OUT1` 在最左边、`OUT8` 在最右边。白底显示 `00000000`，仅中间两路压黑时显示 `00011000`（`OUT4 + OUT5`；串口 `gray` 仍是十六进制 `00` / `18`）。
   - 底板 `H1` 第 1 脚提供 `+5V`。`OUT1～OUT8` 接进 MCU 的信号高电平应在 `3.3V` 范围内。若模块为 `5V` 推挽输出，需做电平转换后再接入。
4. **底板电源提醒**：`U5(XT60)` 需接 **2S/3S 锂电池（≥7.4V）** 以满足 DRV8870 的 `VM ≥ 6.5V` 要求；底板总输入串有 `F1`（`SMD2920-500-24` 自恢复保险丝），测试时避免长时间堵转以防保险丝保护动作。

## 编译和检查

在 CCS 中先 **Clean Project** 再 **Build**，或在命令行执行：

```powershell
./tools/build.ps1
./tools/test.ps1
```

固件输出为 `.build/basic_car.out` 和 `.build/basic_car.bin`。

当前默认参数下，电脑仿真在 M1 的 **9 秒**处报 `FAULT LINE`，仿真中的探头此时还没扫到 B 点。实车出现同样的提示时，先量探头到线的时间，再用上面的调试表检查灰度和直线限时。
