# STM32G474 + DRV8334 无感 FOC

本工程用三相低侧电阻采样电流，通过龙伯格观测器估算反电动势，再由 PLL 跟踪电角度和转速。电机先定向、V/f 开环启动，达到切换条件后由速度环和 d/q 电流环接管。USB CDC 接收机械转速指令，同时向 VOFA+ 发送六通道波形。

**当前版本 `26_12_23_01`** · [调参指南](docs/tuning.md) · [控制参数](Core/Src/mc_ctrl.c) · [控制算法](Core/Src/mc_math.c) · [旧版视频](https://www.bilibili.com/video/BV1G6sS6xEMS/)

> **从旧版迁移时请先核对分流电阻。** 本版按 **100 mΩ、5 V/V** 换算电流。旧版照片中的 R002 为 2 mΩ，旧固件按 20 V/V 换算。两版的电流反馈比例和过流配置不同。直接混用可能严重低估电流。上电前请核对实物、驱动寄存器和程序参数。

## 实测波形

空载给定 **30 rps（1800 rpm）**，从 V/f 开环启动到闭环稳速。本次共记录 47,850 帧，最后 0.5 s 的 PLL 估算转速均值为 30.000 rps，标准差为 0.028 rps。转速取自无感估算，未使用独立转速计。

![本次启动的 PLL 估算转速、Iq 和接管前后 30 ms 的三相电流](docs/images/startup-261223.png)

### 开闭环切换对比

两次测试都以 V/f 速度停止递增的首帧作为 0 ms，按 10,625 帧/s 对齐。下图青色为本次，橙色为上次。阴影标出接管后的前 2 ms，曲线未额外平滑。

![两次接管时的 PLL 估算转速、Iq 和电流矢量幅值对比](docs/images/handover-261223.png)

| 接管后的峰峰值 | 上次 · 前 2 ms | 本次 · 前 2 ms | 上次 · 前 10 ms | 本次 · 前 10 ms |
|---|---:|---:|---:|---:|
| PLL 估算转速（rps） | 0.452 | 0.186 | 0.691 | 0.696 |
| Iq（mA） | 21.55 | 16.81 | 47.64 | 64.15 |
| 电流矢量幅值（mA） | 24.22 | 12.12 | 40.66 | 50.11 |

**接管后前 2 ms，本次估算转速和电流矢量幅值的峰峰值分别减小约 59% 和 50%。** 将窗口延长至 10 ms，两次转速波动接近，本次 Iq 波动更大。两次各记录一次启动，闭环参考斜率从 10 提高到 40 rps/s，后段电流也包含加速需求。

[下载两次实测数据（CSV 压缩包）](docs/data/handover-261223.zip) · latest.csv 为本次完整记录，previous.csv 为上次接管前后各约 100 ms 的片段。首列为相对接管时间（ms），末列为电流矢量幅值 √[2(Ia² + Ib² + Ic²)/3]（A）。

## 当前配置

| 项目 | 默认值 |
|---|---|
| MCU | STM32G474RBT3，HSE 25 MHz，系统时钟 170 MHz |
| PWM / 电流环 | 42.5 kHz / 42.5 kHz，每 PWM 周期采样一次，HRTIM 死区 300 ns |
| 速度环 | 每 32 次内环更新一次，约 1328 Hz |
| 电机模型 | 相电阻 2.55 Ω，Ld = Lq = 0.9 mH，7 极对 |
| 启动 | 1 V 定向 500 ms，V/f 以 2 rps/s 加速，估速达到 5 rps 时接管 |
| 闭环 | 转速参考斜率 40 rps/s，速度 PI 输出限幅 ±1.8 A |
| 估算 | 龙伯格双极点参数约 5278 rad/s，PLL 自然角频率 800 rad/s |

本版取消了默认上电参数辨识。换电机时先在 `FOC_Para_Calculation()` 填入实测参数。代码保留了参数辨识、I/f、滑模观测器和死区补偿函数，默认控制路径未调用它们。`encoder.c` 和 `encoder.h` 目前为空文件。

## 编译和下载

需要 CMake ≥ 3.22、Ninja 和 Arm GNU 工具链。将 `arm-none-eabi-gcc` 加入 PATH，在仓库根目录执行：

```sh
cmake --preset Release
cmake --build --preset Release
```

输出为 `build/Release/project.elf`。调试构建将两条命令中的 `Release` 都换成 `Debug`。实际运行前确认中断能在 23.53 µs 周期内完成，尤其是关闭优化时。

Windows 用户也可以用 [构建脚本](tools/build_release.ps1)。烧录脚本默认读取 Release ELF，在本机 STM32Cube bundles 下查找 STM32CubeProgrammer CLI。只选一种下载方式：

- [SWD](tools/flash_swd.ps1) — 连接 ST-LINK，执行 `.\tools\flash_swd.ps1`。
- [USB DFU](tools/flash_usb.ps1) — 确认启动配置允许进入系统 Bootloader，拉高 BOOT0 并复位，识别为 DFU 设备后执行 `.\tools\flash_usb.ps1`。完成后恢复 Flash 启动并复位。

## 第一次运行

先读[上电检查](docs/tuning.md#preflight)。固定电机、卸下负载，使用限流电源并准备独立断电手段。固件未实现通信超时停机，拔掉 USB 后电机可能继续运行。定向期间主循环阻塞约 500 ms，软件停机指令可能延迟。

1. 核对板上采样、相序、母线读数和驱动状态。在 VOFA+ 中选择 USB 虚拟串口，接收协议选 **JustFloat**，发送选 ASCII 并附加换行。
2. 每次只发一个有限数值，单位为机械转/秒（rps）。例如 `10` 表示 600 rpm，确认电机允许该速度后再发。接管前观察 CH5 与 CH6 的变化。
3. 发送 `0` 关闭 PWM 并复位控制状态。确认轴已停转后再操作。停机时不再产生新的电流环遥测帧。

| 输入 | 当前固件行为 |
|---|---|
| `0` | 直接停 PWM，跳过速度斜坡，转子可能继续滑行 |
| 任何小于 5 的非零值，含负数 | 统一按正向 5 rps 运行，不支持反转 |
| ≥ 5 | 作为闭环目标值，**没有最高速度指令限幅** |

`max_speed = 40` 用来计算观测器参数。程序没有用它限制用户输入。USB 解析也接受约 20 ms 空闲作为行尾，建议整行发送，避免逐字符输入或批量连发。

### 六通道波形

| VOFA+ 顺序（从 1 计） | 内容 | 单位 |
|---|---|---|
| 1 / 2 / 3 | 去零序后的 Ia / Ib / Ic | A |
| 4 | 估算坐标系中的 Iq 反馈 | A |
| 5 | PLL 估算机械转速 | rps |
| 6 | V/f 开环速度，闭环后保持切换时的值 | rps |

每帧 6 个小端 float32，末尾 `00 00 80 7F`，共 28 字节。`JF_DECIM = 4`，内环运行时约 10,625 帧/s。USB 忙且环形缓冲区满时会丢帧。要看闭环斜坡，可将 `JF_Push()` 最后一项换为 `FOC_CL.Speed_ramp_ref` 再编译。

## 硬件与代码定位

| 功能 | 引脚 / 外设 |
|---|---|
| A 相低侧 / 高侧 | PA8 / PA9，HRTIM TA1 / TA2 |
| B 相低侧 / 高侧 | PC8 / PC9，HRTIM TE1 / TE2 |
| C 相低侧 / 高侧 | PC6 / PC7，HRTIM TF1 / TF2 |
| A / B / C 电流 | PB0 / PB1 / PB2，对应 ADC3 / ADC1 / ADC2 |
| 母线电压 | PC3 → OPAMP5 → ADC5，分压还原系数 8.25 |
| 驱动配置与数学运算 | SPI2 配置 DRV8334，CORDIC 计算正弦和余弦 |

- [主循环](Core/Src/main.c) 处理定向、[USB 指令](Core/Src/usb.c)和[遥测发送](Core/Src/jf.c)。
- [硬件接口](Core/Src/mc_basic.c) 在 HRTIM Master 重复事件中调用 `MC_Main_Callback()`。CMP1～3 控制三相，CMP4 触发 ADC。时序见 [hrtim.c](Core/Src/hrtim.c) 和 [adc.c](Core/Src/adc.c)。
- [控制状态机](Core/Src/mc_ctrl.c) 负责启动与切换、环路调度、矢量限幅和采样点。[数学函数](Core/Src/mc_math.c) 包含坐标变换、观测器、PLL、PID 和 SVPWM。
- [DRV8334 配置](Core/Inc/drv8334.h) 与 [SPI 初始化及回读](Core/Src/drv8334.c) 需要结合实板复核。当前 `MC_Init()` 没有检查 `DRV_Init()` 的返回值，绿灯不能证明驱动配置成功。

## 旧版参考

[旧版工程与说明](https://github.com/lru7935-sketch/FOC-with-Luenberger-observer/tree/b3a7a48) 使用 85 kHz PWM、每两周期一次电流环。下图保留供辨认旧硬件，当前版本的采样参数见上文。

| 正面 | 背面 |
|---|---|
| ![旧版板正面](docs/images/board-front.jpg) | ![旧版板背面](docs/images/board-back.jpg) |

## 许可

应用代码见 [MIT 许可](LICENSE)，第三方组件见 [NOTICE.md](NOTICE.md) 和各文件的原始许可。
