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
- 当前 Debug 镜像 FLASH ≈ 43.7 KB / RAM ≈ 4.5 KB，Release ≈ 28.8 KB

## 目录

| 目录 | 谁生成 | 内容 |
|---|---|---|
| `nailong_stm32_hal.ioc` | 手写/CubeMX | 引脚、时钟、外设参数（唯一配置源） |
| `Core/`、`Drivers/`、`cmake/` | CubeMX | 生成代码 + HAL 1.7.13 + 工具链 |
| `App/` | 我们 | `app.c`（比赛流程 `app_run()`）、`app_irq.c`（HAL 回调里挂业务）、`Serial.c`（USART1 帧收发）、`can_ZDT/`（Emm_V5 步进电机）、`Hardware/`（PID/舵机/开关）、`imu/`（USART2 陀螺仪）、`disp/`（OLED）、`board_hal.h`（`u8/u16` 别名） |

CubeMX 生成的外设初始化（`MX_*_Init`）负责 GPIO/时钟/波特率/定时器基数，
`App/` 里同名的 `Serial_Init()`、`imu_init()`、`PWM_Init()` 等仍会再跑一遍（参数相同，冗余但无害），
各自只额外做 Cube 不管的事：开接收中断、CAN 滤波器、PWM 通道启动、IMU 波特率扫描。

## 显示

OLED 接 **PF0/PF1**（H7 指示面板），软 I2C SSD1306，`disp/` 一套：
顶部大字任务码、`CMD x`、`LINK xxms`/`NO VISION`、`ANG x.x`，内容不变不推 I2C。
面板初始化在 `app_run()` 里调 `disp_init()`。

## 对外接口（视觉 ←→ 电控）

USART1 = 板载 CH340（Type-C `USB UART`）→ 树莓派 `/dev/ttyUSB0`，**9600 8N1**：

- 电控 → 视觉：单字节 opcode（`'1'`/`'0'` 任务码、`0x41..46` 查颜色、`0x51..56` 查环号、`0x35/36/62/63` 确认、`0x72` 重启）
- 视觉 → 电控：`FF` + 9 字节 ASCII + `FE`（前 4 位 x、5–8 位 y、第 9 位颜色号/环号；就绪 `987654321`；没看到 `000000000`）
- 任务码 12 位 = 4 组 × 3：组1/组3 抓取顺序（颜色 1红 2黄 3蓝 4绿 5黑 6浅蓝），组2/组4 放置顺序（**环号 1~3**）。
  `'1'` 回组1+组2，`'0'` 回组3+组4。
- 圆环靶只有黑色，第几号环靠环内数字（digitdet）识别；放置帧第 9 字节 = 环号。
- **"没看到"用 `0x30`（'0'）**

桥接程序在 `/mnt/data/NUETIAC2027/ecbridge`。

## 已知的坑

- **`App/app.c` 测试段 `while(1){}` 之后的整段比赛流程 GCC 判为不可达、不生成**。现在烧进去只跑到测试段就停；删掉那个 `while(1)` 整段流程才回来（镜像会涨到 ~120 KB）。
- **中断归 Cube**：`Core/Src/stm32f4xx_it.c` 是 Cube 生成的（`USART1_IRQHandler` → `HAL_UART_IRQHandler` 等），业务挂在 `App/app_irq.c` 的 `HAL_TIM_PeriodElapsedCallback` / `HAL_GPIO_EXTI_Callback`，UART 靠在 `HAL_UART_RxCpltCallback` 里重开接收（**不重开就只收一个字节**），`HAL_UART_ErrorCallback` 里清 ORE 再重开。
- **不要在 CubeMX 里 GENERATE 到别的目录**：`App/` 不会被覆盖，但 `Core/Src/main.c` 的 `app_run()` 调用写在 USER CODE 段里，重新生成会保留；如果哪天那行丢了，固件会跑到 `MX_*_Init` 之后空转。
- 串口屏（TJC/USART6/PC6/PC7）已弃用，`ckp/` 已删；PC6/PC7 空着。蓝牙 UART5（PC12/PD2）也不要了，外设已从 `.ioc` 移除。
- **别从 `.ioc` 里删 NVIC 条目**。CubeMX 只给「NVIC 里勾了」的中断生成 ISR；没有条目就不生成 `USART1_IRQHandler`，`HAL_*_IRQHandler` 没人引用，整条中断链被 `--gc-sections` 裁掉——镜像会小 10 KB，看着像瘦身，实际串口/定时器/CAN 全哑。
  自查：`arm-none-eabi-nm build/Debug/nailong_stm32_hal.elf | grep IRQHandler` 里不该出现 ` W `（weak 的默认死循环）。
- 未做上板验证：只确认编译链接通过、向量表在 0x08000000、入口 = Reset_Handler。
