# F411 固件

本工程运行在 STM32F411CEUx 上，采用 STM32 HAL 和 FreeRTOS（CMSIS-RTOS2）。固件读取 BMI088 的加速度和角速度，解算姿态，驱动四路舵机 PWM，并通过 USART6 与 SG2002 通信。加速度事件触发后，F411 发送 IMU 和舵机遥测，由 SG2002 中继同步保存视频与采样数据。

## 编译工程

| 环境 | 工程和目标 | 输出 |
| --- | --- | --- |
| Keil µVision | 打开 [F411.uvprojx](MDK-ARM/F411.uvprojx)，选中 `F411` 后执行 Build。工程记录使用 ARM Compiler 5.06 update 7 和 `Keil.STM32F4xx_DFP.2.13.0`。 | `MDK-ARM/F411/F411.axf`、`MDK-ARM/F411/F411.hex` |
| VS Code + EIDE | 打开 [F411.code-workspace](MDK-ARM/F411.code-workspace)，在 EIDE 中选择 `F411` 和 `AC5`，配置本机 ARMCC 后运行 `build`。 | `MDK-ARM/build/F411/F411.axf`、`MDK-ARM/build/F411/F411.hex` |

外设和时钟配置在 [F411.ioc](F411.ioc)。工程使用 `12 MHz` 外部晶振，系统时钟为 `96 MHz`。`main.c` 中包含 CubeMX 生成的外设初始化。应用任务由 `MX_USER_FREERTOS_Init()` 创建。[入口代码](Core/Src/main.c) · [任务创建](Core/Src/freertos.c)

## 硬件接口

| 功能 | F411 外设与引脚 | 说明 |
| --- | --- | --- |
| BMI088 SPI | `SPI1`，`PA5` SCK、`PB4` MISO、`PB5` MOSI | SPI 模式 3，时钟 `6 MHz` |
| BMI088 片选 | `PB2` 加速度计、`PB3` 陀螺仪 | 两个片选均低电平有效 |
| BMI088 数据就绪 | `PC13` 加速度计、`PC14` 陀螺仪 | 上升沿 EXTI。采样任务按周期主动读 SPI |
| SG2002 通信 | `USART6`，`PA11` TX、`PA12` RX | `115200 8N1`，无流控。TX 接对端 RX，RX 接对端 TX，GND 共地 |
| 电压检测 | `ADC1_IN4`，`PA4` | 12 位 ADC，电源电压经 4:1 分压输入 |
| 蜂鸣器 | `TIM4_CH1`，`PB6` | 低压告警输出 `4 kHz` PWM |

引脚以 HAL MSP 和 BMI088 驱动为准。[外设引脚配置](Core/Src/stm32f4xx_hal_msp.c) · [BMI088 驱动](Core/Src/bmi088.c)

### 舵机编号与角度

原装配记录使用 PTK7350 舵机。以下方位从尾翼向镖头看，正反为原装配的物理混控标记。尾翼向下时作用力向上。

| 编号 | 方位 | 定时器 | 引脚 | 装配标记 |
| --- | --- | --- | --- | --- |
| 1 | 右上 | `TIM2_CH1` | `PA0` | 正 |
| 2 | 左上 | `TIM2_CH2` | `PA1` | 反 |
| 3 | 右下 | `TIM3_CH1` | `PA6` | 反 |
| 4 | 左下 | `TIM3_CH2` | `PA7` | 正 |

四路 PWM 周期为 `20 ms`（`50 Hz`）。代码按 `500–2500 μs` 对应 `0–180°` 换算指令角。`1500 μs` 对应指令角 `90°`、相对中位偏转 `0°`。Keil Watch 和串口中的舵机角度均来自这个换算。[PWM 输出与换算](User/APP/control_task.c)

## 任务与运行状态

| 任务 | 运行方式 | 职责 |
| --- | --- | --- |
| `sensorTask` | 正常循环末尾等待 `5 ms` | 读取 BMI088、发布姿态和采样状态、检测录像触发并提交遥测 |
| `controlTask` | 正常循环末尾等待 `5 ms`，优先级最高 | 检查 IMU 样本和串口状态，更新四路 PWM，发布舵机指令角与诊断数据 |
| `commTask` | 正常循环末尾等待 `1 ms` | 处理 USART6 RX 循环 DMA、发送遥测，并约每 `20 ms` 采一次电压 |

BMI088 默认量程为加速度 `±6 g`、角速度 `±2000 °/s`。上电初始化期间保持板子静止，陀螺仪零偏标定窗口为 `500 ms`。`roll` 和 `pitch` 使用互补滤波，`yaw` 由陀螺仪积分得到，会随时间漂移。按原装配约定，`roll` 从尾翼向镖头看顺时针为正，`pitch` 向下为正，`yaw` 向左为正。[采样任务](User/APP/ins_task.c) · [姿态解算](Core/Src/imu_solver.c)

控制任务启动时将四路舵机置于中位。姿态样本有效且年龄不超过 `30 ms` 时，控制任务使用该样本更新 PWM。IMU 初始化失败、数据无效或超时后，四路回到中位。[控制任务](User/APP/control_task.c)

电池电压以 `3.3 V` 为 ADC 参考值计算，换算式为 `raw × 3300 × 4 ÷ 4095`（mV），随后进行低通滤波。滤波值低于 `3700 mV` 时报警，高于 `3700 mV` 时解除，等于门限时保持当前状态。`BUZZER_ENABLE` 控制是否输出蜂鸣音。[通信任务](User/APP/comm_task.c)

## Keil Watch 与台架检查

| 观察项 | 含义 |
| --- | --- |
| `bmi088_status`、`imu_status`、`bmi088_sample_count` | 两个状态均为 `0` 表示初始化完成。正常采样时计数持续增加 |
| `bmi088_accel_ms2`、`bmi088_gyro_rads` | BMI088 三轴加速度（m/s²）和角速度（rad/s） |
| `imu_roll_deg`、`imu_pitch_deg`、`imu_yaw_deg` | 姿态解算的角度值（°） |
| `g_bench_diag.servo_us`、`g_bench_diag.fin_angle_deg`、`g_bench_diag.fin_deflection_deg` | 各路 PWM 脉宽、指令角和相对中位偏转，数组下标 `0–3` 对应舵机 `1–4` |
| `g_target_debug.pkt_ok`、`g_target_debug.pkt_checksum_error`、`g_target_debug.timeout_count` | USART6 收到的有效目标帧、校验错误和超时次数 |
| `g_record_accel_ms2`、`g_record_accel_triggered`、`g_record_accel_events` | 三轴合加速度、触发锁存状态和累计录像事件数。触发锁存在重新允许触发时清除 |
| `g_record_uart_tx_count`、`g_record_uart_tx_errors` | 遥测发送成功次数，以及发送失败或队列满造成的丢帧次数 |
| `g_battery_monitor.voltage_mv`、`g_battery_monitor.adc_valid`、`g_battery_monitor.low_voltage` | 滤波电压、ADC 读数有效标志和低压状态 |

在 Watch 中给 `g_battery_test_voltage_mv` 写入非零的毫伏值可测试报警判定，设回 `0` 后使用 ADC 电压。验证录像链路时，先启动 SG2002 的相机取流程序 `trackview`，再启动支持 v2 的 `track-relay`，然后核对事件计数、发送计数和中继输出。MP4 生成依赖板端 `PATH` 中可用的 `ffmpeg`。

## USART6 接收

SG2002 到 F411 的目标帧固定 9 字节，格式为 `AA 01 dxH dxL dyH dyL rollH rollL checksum`。`dx`、`dy`、`roll` 为有符号大端 `int16`，允许范围 `[-1000, 1000]`，固件接收后乘 `0.001` 归一化。`checksum` 是前 8 字节求和的低 8 位。距上次有效帧超过 `150 ms` 后，接收状态标记为无效。[接收实现](User/APP/protocol.c)

## 串口录像协议 v2

### 录像帧格式

F411 通过 USART6 TX（PA11）向 SG2002 UART1 RX（`/dev/ttyS1`）发送原始二进制帧。串口使用 `115200 8N1`、无流控，两端共地。下表偏移从 0 开始，多字节字段均为小端。

| 字节偏移 | 字段 | 类型与含义 |
| --- | --- | --- |
| 0–1 | 帧头 | 固定 `A5 5A` |
| 2 | `version` | `uint8`，v2 为 `0x02` |
| 3 | `type` | `uint8`，`0x10` 为 `START`，`0x11` 为 `GYRO` |
| 4 | `payload_len` | `uint8`，v2 为 `0x24`（36 字节，偏移 5–40） |
| 5–8 | `event_id` | `uint32`，每开始一个新录像事件递增 |
| 9–12 | `sample_seq` | `uint32`，同一事件从 0 递增。`START` 为 0，`GYRO` 大于 0 |
| 13–16 | `elapsed_ms` | `uint32`，采样时刻距触发的毫秒数，范围 `0–3999`。`START` 为 0 |
| 17–18 | `gx` | `int16`，BMI088 X 轴角速度，整数 × `0.1 °/s` |
| 19–20 | `gy` | `int16`，BMI088 Y 轴角速度，整数 × `0.1 °/s` |
| 21–22 | `gz` | `int16`，BMI088 Z 轴角速度，整数 × `0.1 °/s` |
| 23–24 | `accel_norm` | `uint16`，三轴合加速度（含重力），整数 × `0.01 m/s²` |
| 25–26 | `duration_ms` | `uint16`，固定 `4000`，线上字节为 `A0 0F` |
| 27–28 | `pitch` | `int16`，俯仰角，整数 × `0.1°` |
| 29–30 | `yaw` | `int16`，偏航角，整数 × `0.1°` |
| 31–32 | `roll` | `int16`，横滚角，整数 × `0.1°` |
| 33–34 | `servo1` | `int16`，TIM2_CH1 指令角，整数 × `0.1°` |
| 35–36 | `servo2` | `int16`，TIM2_CH2 指令角，整数 × `0.1°` |
| 37–38 | `servo3` | `int16`，TIM3_CH1 指令角，整数 × `0.1°` |
| 39–40 | `servo4` | `int16`，TIM3_CH2 指令角，整数 × `0.1°` |
| 41–42 | `crc16` | `uint16`，CRC-16/CCITT-FALSE，覆盖字节 2–40 |

v2 帧共 43 字节。CRC 多项式为 `0x1021`，初值为 `0xFFFF`，输入和输出均不反射，最终异或为 `0x0000`，低字节在前。

中继也支持 `version=0x01`、`payload_len=0x16` 的 29 字节 v1 帧。前 27 字节按上表解码，CRC 位于字节 27–28，覆盖字节 2–26。串口接收端应从 `A5 5A` 同步，按版本和负载长度取完整帧，再验证 CRC、类型、`duration_ms` 和采样时间。

### 触发和时间对齐

- 当前固件在三轴合加速度严格大于 `25 m/s²` 时触发。低于 `12 m/s²` 且持续 `200 ms` 后重新允许触发。同一 4 秒窗口内超阈值仍归入当前事件，截止时间固定。
- `START` 携带触发当轮的 BMI088 三轴角速度，后续 `GYRO` 约每 `10 ms` 发送一个实际采样。姿态取最近完成的 IMU 解算结果，舵机指令角取最近的 PWM 输出标定值，`1500 μs` 对应 `90.0°`。
- 相机预先取流。中继收到有效 `START` 后启动录像，把该帧写为 CSV 第一条数据记录。若首包为 `GYRO`，中继也启动记录，并在 TXT 标记 `start_missing=1`。用 `event_id` 和 `sample_seq` 去重，CSV 的 `missing_before` 记录当前样本之前的序号缺口。
- 上位机以「首个有效包的单调时钟接收时间 − 该包的 `elapsed_ms`」估算触发时刻，以估算时刻加 `4000 ms` 为采集截止时间。TXT 的 `first_video_offset_ms` 记录首帧视频的接收时刻相对估算触发时刻的偏移。对齐精度受串口和相机延迟影响。

### 输出文件与校验样例

中继在 `/mnt/data/videos/` 写入 CSV、MP4 和 TXT，三者使用同一个包含事件编号的文件名前缀。采集结束后由板端 `ffmpeg` 生成 MP4。CSV 表头如下，v1 帧对应的七个角度列留空。

```text
event_id,sample_seq,elapsed_ms,gx_deg_s,gy_deg_s,gz_deg_s,accel_norm_m_s2,missing_before,pitch_deg,yaw_deg,roll_deg,servo1_deg,servo2_deg,servo3_deg,servo4_deg
```

以下 v2 `START` 帧的 `event_id=1`，`sample_seq=0`，`elapsed_ms=0`。三轴角速度为 `0.5`、`-10.0`、`20.0 °/s`，`pitch=-12.5°`，舵机 2 的指令角为 `90.0°`。CRC 为 `0x7D57`，线上字节为 `57 7D`。

```text
A5 5A 02 10 24 01 00 00 00 00 00 00 00 00 00 00
00 05 00 9C FF C8 00 1C 0C A0 0F 83 FF 07 07 E3
FF C2 01 84 03 46 05 D2 04 57 7D
```
