# STM32 两轮平衡车

本项目是基于 STM32F103RCT6、FreeRTOS 和 MPU6050 的两轮平衡车固件。程序读取车体姿态和双轮编码器，通过速度外环与直立内环控制电机；支持蓝牙串口调参、运动控制，以及通过 VOFA+ 观察运行数据。

## 系统工作流程

```text
MPU6050 数据就绪中断 → imuTask → 姿态快照 ─────────────┐
                                                      ↓
蓝牙命令 → bluetoothPid → 目标速度 / 转向 / PID 参数 → balanceTask → PWM → 双电机
                                                      ↑
                                      双轮编码器 → 速度估算
姿态快照 + 平衡快照 → imuLogTask → USART1 → VOFA+
```

上电后，系统初始化外设并创建任务。IMU 校准完成且车体角度满足条件后，平衡控制自动启动；控制任务根据最新姿态更新电机输出，并根据编码器速度调整目标角度。

## FreeRTOS 任务

项目共创建 5 个任务，使用 CMSIS-RTOS v2 接口：

| 任务 | 优先级 | 职责 |
| --- | --- | --- |
| `imuTask` | AboveNormal | 初始化 MPU6050，等待数据就绪中断，读取原始数据、校准陀螺仪并计算姿态。初始化失败、读取失败或中断超时后等待 1 秒并重新初始化。 |
| `balanceTask` | Normal | 使用姿态数据运行直立环，约每 10 ms 读取编码器并更新速度环；驱动双电机，处理运动目标和故障保护。任务循环延时 1 ms，直立环在有新 IMU 样本时更新。 |
| `bluetoothPid` | Low | 从 USART3 接收按行分隔的命令，查询或设置 PID 参数，并设置速度和转向目标。串口接收使用中断和环形缓冲区。 |
| `imuLogTask` | Low | 约每 20 ms 读取 IMU 和控制状态快照，通过 USART1 发送 VOFA+ JustFloat 数据。 |
| `defaultTask` | Normal | 每 500 ms 翻转一次 LED1，作为运行指示。 |

## 已实现的功能

### 姿态采集与估计

- 使用 GPIO 模拟 I²C 读取 MPU6050，通过数据就绪中断通知采集任务。
- 上电后收集 400 个符合静止条件的样本，估计陀螺仪零偏；校准期间请保持车体静止。
- 使用加速度计和陀螺仪数据进行互补滤波，计算 `roll`、`pitch` 和角速度。平衡控制使用 `roll` 和 `gyro_x`。

### 平衡、电机与速度控制

- 直立环根据目标角度与实际 `roll` 的偏差、角速度计算电机控制量；默认 PID 参数为 `100, 0, 2.3`。
- 速度环读取双轮编码器，将轮速换算为前进方向为正的速度，低通滤波后计算目标角度；默认 PID 参数为 `20, 0.2, 0`，目标角度限制在 ±3°。
- TIM3 的四路 PWM 控制两个电机的方向和输出，并对电机死区进行补偿；TIM4 和 TIM8 分别读取两个编码器。
- 上电后电机停止，IMU 校准完成且 `roll` 进入 ±5° 后自动起控。倾角达到 ±20°、IMU 异常、姿态无效或数据超过 50 ms 未更新时，控制进入故障状态并停止电机；需复位或重新上电才能重新起控。
- 控制参数和轮速换算依赖当前车体、传感器安装方向及电机规格，实际使用前需要结合实车验证和调节。

### 蓝牙调参和遥控

蓝牙模块连接 USART3，串口参数为 **9600、8N1**。使用兼容的蓝牙串口工具，以文本模式发送命令，每条命令以 LF 或 CRLF 结束；命令区分大小写。

```text
GET                  查询直立环和速度环参数
UPRIGHT 100 0 2.3    设置直立环 Kp Ki Kd
SPEED 20 0.2 0       设置速度环 Kp Ki Kd
MOVE 0.10 0          设置目标速度（m/s）和转向
STOP                 清除运动目标
```

PID 参数范围为 0～1000，参数只保存在内存中，复位或断电后恢复默认值。`MOVE` 仅在平衡控制运行时接受：速度范围为 -0.2～0.2 m/s，转向范围为 -80～80。持续遥控时建议约每 100 ms 重发 `MOVE`；超过 300 ms 未收到新的有效运动命令，速度和转向目标自动归零。`STOP` 清除运动目标后，电机仍会工作以保持平衡。详细协议和调试说明见 [蓝牙 PID 调参](Doc/蓝牙PID调参.md)。

### 运行数据观察

USART1 以 **115200、8N1** 输出 VOFA+ JustFloat 二进制数据，标称 50 Hz。16 个通道依次为：`roll`、`gyro_x`、直立环输出、A/B 电机命令、A/B 编码器增量、编码器采样间隔、平衡状态、IMU 状态、A/B 轮速、滤波后平均速度、目标速度、目标角度和串口发送失败次数。状态值和通道细节见 [平衡控制](Doc/平衡控制.md)。

## 硬件接口

| 功能 | 外设及引脚 |
| --- | --- |
| MPU6050 软件 I²C / 中断 | PB14 SCL、PB15 SDA、PB9 INT |
| 电机 A（CN3） | TIM3 CH1/CH2：PA6/PA7；TIM4 编码器：PB6/PB7 |
| 电机 B（CN2） | TIM3 CH3/CH4：PB0/PB1；TIM8 编码器：PC6/PC7 |
| VOFA+ 串口 | USART1：PA9 TX、PA10 RX |
| 蓝牙串口 | USART3：PB10 TX、PB11 RX |
| 运行指示灯 | PC2 LED1 |

硬件连接和电源信息请结合 [C10B 主板原理图](Doc/C10B主板原理图.pdf)及 `balance_car.ioc` 核对。

## 构建

需要 CMake 3.22 或更高版本、Ninja 和已加入 `PATH` 的 GNU Arm Embedded Toolchain（`arm-none-eabi-gcc` 等工具）。在项目根目录执行：

```sh
cmake --preset Debug
cmake --build --preset Debug
```

构建文件位于 `build/Debug/`。也可将上述预设替换为 `Release`。使用适合目标板的调试器将构建产物烧录到 STM32；CubeMX 配置保存在 `balance_car.ioc`。

首次上电和调参时应扶稳车体并将车轮悬空：校准完成后电机可能立即转动。确认轮速、前后和转向方向以及保护行为后，再在宽敞环境中低速测试。

## 目录结构

```text
Core/Src/imu/         MPU6050 驱动与姿态滤波
Core/Src/motor/       双电机 PWM 驱动
Core/Src/Controller/  PID 控制器
Core/Src/service/     IMU、平衡、蓝牙和日志任务
Core/Inc/             对应头文件及 MCU 配置
Drivers/              STM32 HAL 和 CMSIS
Middlewares/          FreeRTOS 和 CMSIS-RTOS 适配层
Doc/                  平衡控制、蓝牙协议和主板原理图
cmake/                工具链及 CubeMX 构建配置
```
