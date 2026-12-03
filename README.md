# nailong_stm32_hal（电控固件）

正点原子 F407ZGT6。**工程结构由 STM32CubeMX 拥有**：外设配置在 `nailong_stm32_hal.ioc`，
`Core/`、`Drivers/`、`cmake/`、启动文件、链接脚本、`CMakeLists.txt`、`CMakePresets.json`
全部由 CubeMX 生成，构建用 CMake + arm-none-eabi-gcc + Ninja（无 Keil）。

业务代码在 `App/`

## 编译 / 烧录

```bash
cmake --preset Debug
cmake --build build/Debug                    # build/Debug/nailong_stm32_hal.{elf,hex,bin}
cmake --build build/Debug --target flash     # 接 ST-Link 时直接烧
```

- CubeMX 生成的 `Core/Src/main.c` 只在 `USER CODE BEGIN 2` 里有一行 `app_run();`
- F407ZG，HSE 8 MHz → 168 MHz；Debug `-O0`、Release `-Os`
- 当前 Debug 镜像 FLASH 59424 B ≈ 58.0 KB / RAM 4656 B ≈ 4.5 KB；Release 43232 B ≈ 42.2 KB

## 目录

| 目录 | 谁生成 | 内容 |
|---|---|---|
| `nailong_stm32_hal.ioc` | 手写/CubeMX | 引脚、时钟、外设参数（唯一配置源） |
| `Core/`、`Drivers/`、`cmake/` | CubeMX | 生成代码 + HAL 1.7.13 + 工具链 |
| `App/` | 我们 | `app.c`（比赛流程 `app_run()`）、`app_irq.c`（HAL 回调里挂业务）、`Serial.c`（USART1 帧收发）、`can_ZDT/`（Emm_V5 步进电机）、`Hardware/`（PID/舵机/开关）、`imu/`（USART2 陀螺仪）、`disp/`（OLED）、`board_hal.h`（`u8/u16` 别名） |

## 执行器分配

| 执行器 | 总线 / 通道 | 编号 | 驱动代码 |
|---|---|---|---|
| 四个麦轮 | CAN | 电机 1~4 | `can_ZDT/nailong_move.c` |
| 升降 | CAN | 电机 5 | `lift_control()` |
| 平推（前后伸缩） | CAN | 电机 6 | `push_control()` |
| 夹爪 | TIM2_CH2 / PA1 | 270° 舵机 | `Servo_SetAngle_Gripper()` |
| 物块平台 | TIM2_CH3 / PA2 | 270° 舵机 | `Servo_SetAngle_BlockPlatform()` |
| 圆台 | TIM2_CH4 / PA3 | 360° 舵机 | `Servo_SetAngle_Turntable()` |

舵机角度 → 脉宽：270° 舵机 `Angle/270*2000+500`（us），360° 舵机 `Angle/360*2000+500`。
定时器 TIM2 = 1 MHz 计数、周期 20 ms。插值更新在 `PWM_PeriodElapsed()`（每 20 ms 一次）。

**上电时 `current_pos` / `current_pos1` 恒为 0**，也就是把"臂在顶、推杆在里"当成初始位，
不会自动回零，必须人工把臂摆到位再上电。

## 车运动

全部在 `App/can_ZDT/nailong_move.c`，四轮麦克纳姆解算：
`M2=+vx+vy-w`、`M1=-vx+vy+w`、`M3=-vx+vy-w`、`M4=+vx+vy+w`。

| 函数 | 参数 | 行为 |
|---|---|---|
| `car_move(int v_x, int v_y, int w)` | vx 横移、vy 前后、w 自转（都是速度，不是距离） | 速度模式，发完即返回，不等走完。加速度用全局 `a`（默认 230，`set_accel()` 改） |
| `car_move_distance_x(float x)` | x：要走的距离(mm)，正负定方向 | 位置模式，脉冲数 `|x|×10.5`，速度 `car_move_speed`(默认 50)、加速度 `a1`(默认 70)。四条位置指令发完发同步启动，**不等走完** |
| `car_move_distance_y(float y)` | y：距离(mm) | 同上，脉冲数 `|y|×10.3` |
| `car_move1(float x, float y, int a_in, int car_speed)` | 只用到 y | 走 y 方向并补等待时间。**y>0 = 左移**（内部先取 -y） |
| `car_move2(float x, float y, int a_in, int car_speed)` | 只用到 x | 走 x 方向并补等待时间。**x>0 = 左移** |
| `car_move3(float x, float y, int a_in, int car_speed)` | y | 同 car_move1，**不补等待** |
| `car_move4(float x, float y, int a_in, int car_speed)` | x | 同 car_move2，**不补等待** |
| `car_move_delay(float distance, uint16_t a, uint16_t speed, uint8_t direct)` | direct 0=x 轴(10.5)、1=y 轴(10.3) | 只估算时间并 delay，返回 ms。加速度传 0 会按 256 处理 |
| `set_accel(int a_in)` | — | 改 `car_move()` 用的加速度 |
| `set_speed_accel(int a, int speed)` | — | 改 `car_move_distance_*` 用的加速度 `a1` 和速度 `car_move_speed` |

为什么不直接等：Emm_V5 位置模式要发四条 CAN 指令再发同步启动，指令之间有 5 ms 间隔防覆盖，
所以时间得自己算。`car_move_delay` 就是这套估算，用梯形/三角形速度曲线分两段算。

## 臂（平推 + 升降 + 圆台）

`move_all` / `move_all1` 在 `App/Hardware/PWM.c`，`push_control` / `lift_control` 在 `nailong_move.c`。

```
move_all(target_pos, speed, accel, target_pos1, speed1, accel1, target, turntable_speed)
           ↑平推mm    ↑无效  ↑被改成230  ↑升降mm    ↑被改成2000 ↑被改成240  ↑圆台角度  ↑完全没用
```

| 参数 | 单位 / 范围 | 实际生效的值 |
|---|---|---|
| 1 `target_pos` | 平推 mm，**-122 ~ 65** | 原样传给 `push_control`，越界进 `while(1)` 卡死 |
| 2 `speed` | rpm | 原样用 |
| 3 `accel` | rpm | **函数体改成 230**，传什么都被覆盖 |
| 4 `target_pos1` | 升降 mm，**0 ~ 135** | >135 夹到 135，<0 进 `while(1)` 卡死 |
| 5 `speed1` | rpm | **函数体改成 2000** |
| 6 `accel1` | rpm | **函数体改成 240** |
| 7 `target` | 圆台角度（度，0~360） | 原样用，走 `turntable_set_angle` |
| 8 `turntable_speed` | — | **没用**，圆台时间按角度差分档估（28°以内最慢 120ms/13°，250°以上最快 50ms/13°） |

| 函数 | 区别 |
|---|---|
| `move_all(...)` | 三个动作一起下发，阻塞等 `max(平推时间, 升降时间, 圆台时间)`，返回这个毫秒数 |
| `move_all1(...)` | 一模一样但**不等待**，发完立即返回；返回值同样是估算毫秒数（全工程没人接） |

三条指令都是"发完就走"：`push_control`/`lift_control` 里调 `lift_move_delay()` 只算时间、
内部的 `delay_ms1` 是注释掉的，`turntable_set_angle()` 的 `while(moving_flag)` 也是注释掉的。
所以 `move_all` 末尾那句 `delay_ms1` 是唯一真在等的地方。`move_all1` 后面必须紧跟一个真阻塞的
动作（`gripper_open`、`PID_move`、`car_move*`），否则下一条 `move_all` 会在臂还没到位时把它覆盖掉。
想让它等就是 `delay_ms1(move_all1(...));`。

| 底层函数 | 参数 | 说明 |
|---|---|---|
| `push_control(float target_pos, uint16_t speed, uint8_t accel)` | 目标 mm / 速度 / 加速度 | CAN ID 6。25.465 脉冲/mm，相对 `current_pos`（上电 0）。范围 -122~65，越界 `while(1)`。返回估算 ms |
| `lift_control(int target_pos, uint16_t speed, uint8_t accel)` | 目标 mm / 速度 / 加速度 | CAN ID 5。80 脉冲/mm，相对 `current_pos1`。范围 0~135，<0 `while(1)`。返回估算 ms |
| `push_reset(void)` | — | = `push_control(0.0f, 1000, 200)` |

## 舵机

| 函数 | 参数 | 说明 |
|---|---|---|
| `turntable_set_angle(float target, float time)` | 目标角(度) / 插值时长(ms) | 内部先 `-7.9` 补偿，`<25.8°` 一律夹到 25.8。**不阻塞**，靠 `move_all` 的 delay 兜 |
| `gripper_set_angle(float target_abs, float time)` | 目标角(度) / 插值时长(ms) | 内部先 `-1.0` 补偿。**阻塞**，等 `moving_flag` 清零再返回 |
| `gripper_open(void)` | — | `gripper_set_angle(60, 300)` |
| `gripper_close(void)` | — | `gripper_set_angle(8, 1300)`（2026-12-03 由 5 改成 8）。角度再往小调会顶住，别调 |
| `block_platform_set_angle(float target_abs, float time)` | 目标角(度) / 插值时长(ms) | 270° 舵机，无补偿，不阻塞 |
| `block_platform_set_slot(int pos)` | 1/2/3 | 三个料位：`28.0°` / `147.0°` / `264.0°`（= 28 + 119、再 + 117），时长固定 300ms。2026-12-03 由 20/139/256 整体 +8° |

角度是绝对角，插值走五次平滑曲线（`6t⁵-15t⁴+10t³`），20 ms 一步。
舵机上电初值在 `PWM.c` 第 18~20 行：圆台 60.84°、夹爪 2.7°、平台 20.0°。

## 高层动作（`App/app.c`）

这些函数内部就是几条 `move_all` + 开合爪，参数全部写死在函数体里，改臂姿直接改这里。

| 函数 | 参数 | 行为 |
|---|---|---|
| `turntable_grab(uint8_t task)` | 位置号 1/2/3 | 每个位置一整套动作：张爪 →（p2/p3 先抬到预备位）→ 下探 → 夹 → 抬起搬走 → 松爪。p1 不需要预备位 |
| `place_ring(uint8_t ring_no)` | 靶号 1~3 | 分派到 `place_ring1/2/3`，把夹着的块放到对应色环 |
| `pick_ring(uint8_t ring_no)` | 靶号 1~3 | 分派到 `pick_ring1/2/3`，从色环把块拿起来放到物块平台 |
| `stack_block(uint8_t task)` | 靶号 1~3 | 码垛，叠到那一摞上面（当前规则不用） |
| `arm_to_recog(float tt)` | 圆台角，第一轮 200 / 第二轮 278 | 退回识别位：先 `-50` 缩杆再 `60` 伸到识别位，升降 0。相机装在爪子上，不回位看不到料盘 |
| `arm_home(void)` | — | 上电复位：张爪 + 圆台回 77.4°。升降和推杆不动（要人工摆） |
| `arm_reset(void)` | — | 收尾：等开关 → 张爪 → `move_all(0, ..., 68.4)` → 平台回 28° → 开 IMU 中断 → `while(1)` 停机 |
| `wait_vision_reply(uint8_t message, uint16_t time)` | opcode / 时间（当前没用） | 发单字节 opcode，死等回帧，收到就返回，不判内容 |
| `solve_block_offset(uint8_t task_choose, float distance, uint8_t color)` | 0x01 转盘 / 0x02 码垛；块高 mm；颜色 | 由回帧像素算车要走的位移，写全局 `direct_x` / `direct_y` |
| `solve_ring_offset(uint8_t res_choice)` | 0x01 粗定标 640×480 / 0x02 精定标 1920×1080 | 由环心像素算位移，写 `direct_x` / `direct_y` |
| `ring_of_color(uint8_t color)` | 颜色号 1~6 | 反查它第一轮被放到几号环，返回靶号 1~3 |

圆台抓取只有一个入口：`grab_at_position(pos)` → `turntable_grab(pos)`。
2026-12-03 把原来的 `turntable_pick`（p1 抓取）和 `turntable_align`（p2/p3 预备位）并进了
`turntable_grab`，预备位现在是 p2/p3 分支的第一句 `move_all(..., 0, ..., 180/220)`。
预备位和下探这两句都是完整 `move_all`，会把推杆/升降/圆台三个目标全发一遍 ——
第二句的圆台角必须和第一句相同，不同的话云台会先转到第一个角再转到第二个角。

抓取位标定表在 `app.c` 第 54~55 行：`GRAB_POS_X/Y = {328,124,495} / {100,400,413}`，
容差 `GRAB_POS_TOL`（35 px）。这三个点同时用来推比例尺（三块在 r=100 mm 的圆上），
所以改点必须三点一起重标。

## 串口协议（USART1 → 树莓派）

USART1 = 板载 CH340（Type-C `USB UART`）→ 树莓派 `/dev/ttyUSB0`，**9600 8N1**，无流控。

### 电控 → 视觉：单字节 opcode

| opcode | 语义 |
|---|---|
| `0x31` `'1'` | 要第一局任务码（组1 抓取顺序 + 组2 放置顺序） |
| `0x30` `'0'` | 要第二局任务码（组3 + 组4） |
| `0x41..0x46` | 查颜色 1~6 的物块位置 |
| `0x51..0x53` | 查第 1/2/3 号圆环位置 |
| `0x35` `0x36` `0x62` `0x63` | 就绪 / 停稳确认，回帧内容不看 |
| `0x72` `'r'` | 重启视觉（按键中断里发） |

### 视觉 → 电控：11 字节定长帧

```
0xFF | payload[9] | 0xFE
```

payload 有两种：

**坐标帧**（查物块 / 查圆环的回帧）

```
payload[0..3]  x 坐标，4 位 ASCII 十进制
payload[4..7]  y 坐标，4 位 ASCII 十进制
payload[8]     颜色号 / 环号，'1'..'6'；'0' 表示没看到或还没停稳
```

例：`FF '0''3''4''5' '1''2''3''2' '2' FE` → x=345, y=1232, 标志 2。

**任务码帧**

```
payload[0..2]  组1(或组3) 3 位 ASCII
payload[3]     '+'，电控解析时跳过
payload[4..6]  组2(或组4) 3 位 ASCII
payload[7..8]  填充，不看
```

`app_run()` 只取 `[0][1][2]` 和 `[4][5][6]`，第 3 位必须是 1 个字符，否则错位。

帧长固定 11 字节，9600 下约 11.5 ms；所以问询之间至少留 20 ms 以上，
`wait_block_position()` 里用 120 ms（视觉 25 ms 一帧，问太密没意义）。

### 收发实现

`App/Serial.c`：接收用状态机（等 0xFF → 收 9 字节 → 等 0xFE），收满置 `Serial_RxFlag`，
同时记 `Serial_RxTick` 给 OLED 算链路时延。发送只有 `Serial_SendByte()` 一个字节一个字节发。

`Serial_SendPacket()` 是 7 字节旧格式（`FF + 7 + FE`），**全工程没有调用点**，留着不影响。

## ecbridge（视觉侧桥接进程）

独立 CMake 工程，在 `/mnt/data/NUETIAC2027/ecbridge`，**不在本仓库**。跑在树莓派上，
直接编 `NUETIAC` / `position` / `digitdet` / `qrscan` 四个项目的源码，所以它和这四个目录
必须一起改、一起同步。

```bash
cmake -S . -B build && cmake --build build
./build/ecbridge --serial /dev/ttyUSB0          # 默认 --camera "USB Camera"、--qrcam "nozzle"
```

职责就一个：读一个字节 opcode，决定去哪个相机、查缓存还是跑检测，然后回 11 字节帧。

| opcode | 谁个程序跑 | 回什么 |
|---|---|---|
| `'1'` / `'0'` | qrscan（只开局扫一次，12 位缓存） | 任务码帧 |
| `0x41..0x46` | NUETIAC + tracker | 坐标帧，第 9 字节回颜色号；没停稳回 `000000000` |
| `0x51..0x53` | position + digitdet | 坐标帧，第 9 字节回环号 |
| `0x35/0x36/0x62/0x63` | 不干活 | `FF "987654321" FE` |
| `0x72` | 清缓存、清跟踪 | `FF "987654321" FE` |

颜色编号有两套：**任务码口径** 1红 2黄 3蓝 4绿 5黑 6浅蓝（本固件用这套）；
视觉内部 `$` 帧用 0红 1黄 2绿 3浅蓝 4深蓝 5黑。换算在 `ecbridge/include/colors.hpp`。

两个相机：`nozzle` 专供 qrscan（开局扫一次），`USB Camera` 供 NUETIAC + position。
没码时 `ensureCode` 没有总超时，会在"扫码中"一直卡住，只能用 `0x72` 打断。

## 显示

OLED 接 **PF0/PF1**（H7 指示面板），软 I2C SSD1306，`disp/` 一套：
顶部大字任务码、`CMD x`、`LINK xxms`/`NO VISION`、`ANG x.x`，内容不变不推 I2C。
面板初始化在 `app_run()` 里调 `disp_init()`。

## 已知的坑
- **`move_all` 会覆盖你传进去的第 3、5、6 参**（230 / 2000 / 240），第 8 参完全没用。想改平推加速度只能改 `push_control` 的调用点或者函数体。
- **平推 `-122~65`、升降 `0~135` 越界直接进 `while(1)`**，现象是臂不动、OLED 冻住、串口不再响应，不报错。调臂姿参数前需要先把所有 `move_all` 的第 1、4 参扫一遍。（2026.11.30发现）
- **中断归 Cube**：`Core/Src/stm32f4xx_it.c` 是 Cube 生成的（`USART1_IRQHandler` → `HAL_UART_IRQHandler` 等），业务挂在 `App/app_irq.c` 的 `HAL_TIM_PeriodElapsedCallback` / `HAL_GPIO_EXTI_Callback`，UART 靠在 `HAL_UART_RxCpltCallback` 里重开接收（**不重开就只收一个字节**），`HAL_UART_ErrorCallback` 里清 ORE 再重开。
- **不要在 CubeMX 里 GENERATE 到别的目录**：`App/` 不会被覆盖，但 `Core/Src/main.c` 的 `app_run()` 调用写在 USER CODE 段里，重新生成会保留；如果哪天那行丢了，固件会跑到 `MX_*_Init` 之后空转。
