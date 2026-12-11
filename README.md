# STM32G474 无感 FOC —— 线性观测器（龙伯格）方案

在 **STM32G474 + DRV8334** 上从零手写的无感 FOC：
**85 kHz PWM / 42.5 kHz 电流环**、**龙伯格观测器 + PLL** 估转速、**CORDIC** 算 sin/cos，
PI 参数不是试出来的，是按**零极点对消 + 数字延时补偿**算出来的。

> 🎬 **演示视频**（B 站）：启动过程 / 转速阶跃 / 三相电流波形
> https://www.bilibili.com/video/BV1G6sS6xEMS/

> ⚠️ 研究 / 学习用工程，不是量产代码。单电机、单板验证过，参数需要按自己的硬件重标。

---

## 一、这套代码能做什么

| 项目 | 指标 |
|---|---|
| 控制方式 | 无感 FOC（电流环 + 速度环），启动用 V/F 开环 |
| 电流环频率 | **42.5 kHz**（PWM 85 kHz，两个 PWM 周期算一次，ADC 采两次取平均） |
| 速度环频率 | 1.33 kHz（电流环 1/32 分频） |
| PWM | HRTIM，**85 kHz**，边沿对齐、六路互补、死区 **300 ns** |
| 电流采样 | 三电阻 2 mΩ + 驱动内置 CSA（20 V/V）→ **≈20 mA/LSB** |
| 母线采样 | 71.5k/10.2k 分压 → OPAMP5 跟随 → ADC5 |
| 观测器 | 龙伯格（Luenberger）线性观测器，带宽随转速自适应 |
| 位置估计 | 锁相环（PLL），ωn = 1000 rad/s |
| sin/cos | STM32G4 **CORDIC** 硬件外设（q1.31，6 周期） |
| 上位机 | USB CDC：ASCII 命令下发 + JustFloat 波形上传 |
| 实测速度环带宽 | **≈3.6 Hz**（−3 dB，幅频法实测） |
| 过流保护 | 分流电阻 **125 mV** 阈值 → **62.5 A**，10 µs 消隐，故障模式锁存 |

---

## 二、硬件平台

### 2.1 主控与外设

| 外设 | 用途 |
|---|---|
| HRTIM1（Master + Timer A/E/F） | 三相互补 PWM，Master 定时器产生 ADC 触发与中断 |
| ADC1 / ADC2 / ADC3 | 三相电流（B / A / C），HRTIM_TRG1 触发，DMA 循环 |
| ADC5 + OPAMP5 | 母线电压，跟随器隔离分压网络 |
| SPI2 | DRV8334 配置与状态回读（32 位帧 + CRC8） |
| USB（CDC） | 上位机通信 |
| CORDIC | sin/cos |
| TIM17 + DMA | WS2812 状态灯 |

### 2.2 引脚映射

| 信号 | 引脚 | 说明 |
|---|---|---|
| INLA / INHA | PA8 / PA9 | A 相 低侧 / 高侧（HRTIM TA1 / TA2） |
| INLB / INHB | PC8 / PC9 | B 相 低侧 / 高侧（HRTIM TE1 / TE2） |
| INLC / INHC | PC6 / PC7 | C 相 低侧 / 高侧（HRTIM TF1 / TF2） |
| SOA / SOB / SOC | PB0 / PB1 / PB2 | 三相电流运放输出 → ADC3 / ADC1 / ADC2 |
| Vm | PC3 | 母线分压 → OPAMP5 → ADC5 |
| SPI2_NSCS / SCK / MISO / MOSI | — | DRV8334 配置口 |
| nSLEEP / DRVOFF / nFAULT | — | 使能、输出关断、故障中断（EXTI15_10） |

> **注意方向**：`Tx1` 是低侧、`Tx2` 是高侧。搞反会直接炸管，移植时第一件事就是核对这句。

### 2.3 驱动芯片 DRV8334 的关键配置

| 寄存器 | 值 | 含义 |
|---|---|---|
| `IC_CTRL2` | `0x0A06` → `0x8A06` | CSA 使能、GVDD 软启动、`ENABLE_DRV` |
| `GD_CTRL1` | `0x0304` | 6x PWM、`DEADT=70 ns`、**按栅极输出插死区**、死区违例上报 nFAULT |
| `GD_CTRL4` | `0x0200` | `IDRVP_CFG=1`（拉/灌电流分别配置） |
| `GD_CTRL6` | `0x2C2C` | 拉电流 **1015 mA**（最大档） |
| `GD_CTRL7` | `0x2C2C` | 灌电流 **2000 mA**（最大档） |
| `CSA_CTRL` | `0x0444` | 共模 1/2 VREF、增益 **20 V/V** |
| `MON_CTRL3` | `0x005B` | 分流过流 **125 mV（=62.5 A）**、10 µs 消隐、故障模式 |

SPI 帧格式（手册 6.5 节）：

```
SDI: A6..A0 | W0 | D15..D0 | CRC8     （32 位，CRC 覆盖前 3 字节）
SDO: F | A6..A0 | D15..D0 | CRC8      （F 为故障位，地址为回读）
CRC8: init 0xFF, poly 0x2F, MSB first
```

上电时序（`DRV_Init()` 里实现）：

```
nSLEEP 低 → 等 1 ms → nSLEEP 高 → 等 5 ms（内部 LDO/GVDD/VCP 建立）
→ CLR_FLT（最多重试 3 次，每次等 nFAULT 释放 50 ms）
→ 等 2 ms（自举预充电）→ DRVOFF 拉低 → 写寄存器 → 回读校验 → ENABLE_DRV
```

### 2.4 被控电机（验证用）

```
R  = 33 mΩ   （线电阻 60/66/64 mΩ，相电阻约 30/33/32 mΩ；上电辨识实测 0.031~0.036 Ω）
Ld = Lq = 2.5 µH（辨识只能给到 1.6~2.5 µH 的量级，原因见 §4.9）
极对数 = 7
母线 12 V，分流电阻 2 mΩ
```

### 2.5 硬件实物

| 正面 | 背面 |
|---|---|
| ![板子正面](docs/images/board-front.jpg) | ![板子背面](docs/images/board-back.jpg) |

- 主控 **STM32G474RBT3**（LQFP64，170 MHz）
- 驱动 **DRV8334** 三相栅极驱动 + 内置 CSA
- 背面三只 **R002（2 mΩ）** 分流电阻，采样走低侧三电阻
- USB-C 口（USB CDC 调试 / 烧录）、SWD 排针、BOOT0 按钮
- 母线输入与三相输出均为螺钉端子，板载 2 只电解电容做母线缓冲
- 24 MHz 晶振；四角 M3 安装孔

---

## 三、文件架构

```
project/
├── Core/
│   ├── Inc/
│   │   ├── mc_basic.h       HAL 钩子层接口
│   │   ├── mc_ctrl.h        控制层接口 + 数据结构
│   │   ├── mc_math.h        数学层接口 + 数据结构
│   │   ├── drv8334.h        驱动芯片寄存器定义与接口
│   │   ├── jf.h             JustFloat 遥测接口
│   │   ├── usb.h            USB 收发接口
│   │   ├── rgb.h            WS2812 状态灯
│   │   └── adc/hrtim/opamp/spi/dma/tim/cordic/...   CubeMX 生成
│   └── Src/
│       ├── mc_basic.c       ★ 硬件抽象：PWM / ADC / 采样点 / 电流换算 / CORDIC
│       ├── mc_ctrl.c        ★ 控制核心：状态机、V/F 启动、电流环、速度环
│       ├── mc_math.c        ★ 算法：Clark/Park/SVPWM/观测器/PLL/PID
│       ├── drv8334.c        ★ 驱动芯片：SPI 帧、CRC、寄存器、故障
│       ├── jf.c             ★ 遥测：环形缓冲 + USB 搬运
│       ├── usb.c            ★ printf 重定向 + ASCII 命令接收
│       ├── rgb.c            ★ 状态灯
│       ├── main.c           初始化与主循环（只在 USER CODE 区改）
│       ├── stm32g4xx_it.c   中断入口（USER CODE 区）
│       └── adc/hrtim/opamp/spi/dma/tim/cordic/...   CubeMX 生成
├── USB_Device/              CubeMX 生成的 USB 协议栈
├── Drivers/                 HAL + CMSIS
├── Middlewares/             USB Device Library
├── cmake/                   工具链文件（arm-none-eabi-gcc）
├── tools/                   构建 / 烧录脚本（PowerShell）
├── CMakeLists.txt           构建入口（源文件用 GLOB 自动收集）
├── CMakePresets.json        Debug / Release 预设
├── project.ioc              CubeMX 工程（改外设从这里改）
└── STM32G474xx_FLASH.ld     链接脚本
```

**分层原则**：越靠下的层越“认硬件”，越靠上的层越“纯算法”。

```
main.c / USB / 遥测
      ↓
mc_ctrl.c   控制逻辑（不直接碰 HAL 寄存器）
      ↓
mc_math.c   纯数学（不碰任何外设）
      ↑
mc_basic.c  唯一允许直接操作 HRTIM / ADC / OPAMP / CORDIC 的地方
      ↓
HAL / 寄存器
```

移植到新板子时，理论上**只改 `mc_basic.c` + `drv8334.c`**，`mc_math.c` 一行都不用动。

---

## 四、代码思路

### 4.1 时间划分

| 频率 | 在哪 | 干什么 |
|---|---|---|
| 42.5 kHz | `HAL_HRTIM_RepetitionEventCallback` | 采样电流 → 观测器 → PLL → Park → PI → SVPWM → 写比较值 → 重设采样点 |
| 1.33 kHz | 同一个 ISR，32 分频 | 速度环 PI、参考斜坡 |
| 主循环 | `while(1)` | 对齐任务、USB 命令解析、遥测打包上传、状态灯 |

**中断里只做“取数 → 算 → 写寄存器”**，任何阻塞调用（`HAL_Delay`、带 tick 超时的 `HAL_xxx`）都禁止。

### 4.2 启动流程

```
MX_xxx_Init()          CubeMX 外设初始化
  ↓
RGB_Init()             状态灯
  ↓
MC_Init()
  ├─ DRV_Init()        驱动芯片上电时序 + 寄存器配置 + 回读校验
  ├─ MC_Basic_Init()   OPAMP 启动 → ADC 自校准 → 默认采样点
  │                    → ADC DMA 启动 → HRTIM 计数器启动（先不开输出）
  ├─ FOC_Para_Calculation()  按模型算 PI 参数、电压限幅
  └─ FOC_Vari_Reset()  清状态
  ↓
USB_Rx_Init(MC_Set_Speed)    注册“收到数字就设速度”的回调
  ↓
while(1)
```

> HRTIM **计数器一上电就常开**（ADC 触发和 FOC 中断都依赖它），
> 只通过 `OENR/ODISR` 开关六路输出。

### 4.3 状态机

```
                    Speed_ref == 0
        ┌──────────────────────────────┐
        ↓                              │
   [ 停机 ] ── 输出关断，PID/观测器复位 ─┘
        │ Speed_ref ≠ 0
        ↓
   [ 对齐 ]  主循环：矢量固定在 270°，0.6 V，200 ms
        │
        ↓
   [ V/F 开环 ]  电压 0.3 V + 0.03 V/rps，加速度 2 rps/s，角度积分
        │ PLL 估计转速 ≥ 20 rps
        ↓
   [ 闭环 FOC ]  Id*=0，Iq* 来自速度环；角度来自 PLL
```

* **对齐**放在主循环里做（要 `HAL_Delay(200)`），期间 ISR 不跑控制。
* **V/F 开环**是为了在反电动势还很小的时候先把转子拖起来；
  电压给“底部 + 斜率”而不是纯比例，否则 0 速时没有力矩。
* 切闭环判据用 **PLL 估计转速**（不是开环给定），保证切换时观测器已经收敛。

### 4.4 一次电流环都算了什么

```
MC_Get_Current()      三相电流（(2a-b-c)/3 重构，消共模偏置）
   ↓
Clark()               αβ
   ↓
LBG()                 龙伯格观测器 → 反电动势 Eαβ
   ↓
PLL()                 Eαβ → 角度 θ、电角速度 ωe
   ↓
CORDIC sin/cos(θ)     →  sinθ, cosθ
   ↓
Park()                Id, Iq
   ↓
PID(Id), PID(Iq)      →  Ud, Uq（带电压圆限幅）
   ↓
CORDIC sin/cos(θ+1.5T)   角度补偿（一拍半延时）
   ↓
Arc_Park()            Uαβ
   ↓
SVPWM()               中点钳位 → 三相占空比
   ↓
MC_Set_CMP()          写 HRTIM MASTER CMP1/2/3
   ↓
MC_Set_Sample_Point() 采样点挪到零矢量中点（跟随占空比）
```

### 4.5 电流环 PI 是怎么算出来的

对象（dq 单轴）：

```
G(s) = 1 / (L·s + R)
```

PI 写成零点形式 `C(s) = Kp·(s + Ki/Kp)/s`，令 **`Ki/Kp = R/L`** 把电机极点抵消：

```
C·G = Kp/(L·s)   →   穿越频率 ωc = Kp/L
Kp = L·ωc
Ki = R·ωc
```

`ωc` 不是直接取期望带宽，而是先扣掉数字延时的相位损失。
延时取 `Td = 1.5·Ts`（1 拍计算 + 半拍零阶保持），环路里是 `e^(−sTd)`，
在带宽频率处产生 `ψ = ω_BW·Td` 的相位滞后。按闭环 −3 dB 定义解出：

```
|T(jω)|² = 1 / [cos²ψ + (ω/ωc − sinψ)²] = 1/2
→  ωc = ω_BW · ( √(1 + sin²ψ) − sinψ )
```

本项目取 `ω_BW = 2π·f_sw/20`（经验值，一般取 f_sw/20 ~ f_sw/30）。

**代入 42.5 kHz / 2.5 µH / 33 mΩ**：

```
ψ = 0.377 rad (21.6°) → ωc ≈ 0.6975·ω_BW ≈ 9312 rad/s → f_c ≈ 1.48 kHz
Kp = 2.5e-6 × 9312 ≈ 0.0233 V/A
Ki = 33e-3  × 9312 ≈ 0.307 V/(A·s)
```

### 4.6 观测器与 PLL

龙伯格观测器（αβ 两轴各一套）：

```
dÎ/dt = (U − R·Î − E)/L + k1·(I − Î)
dE/dt = k2·(I − Î)
k1 = 2·BW − R/L
k2 = −L·BW²
```

`BW` 按转速自适应：`BW = clamp(10·ωe, 1000, 80000)` rad/s。
转速越低，观测器越慢（避免把电流噪声当成反电动势）。

PLL（误差用反电动势归一化，避免幅值影响带宽）：

```
ε = (Eβ·cosθ − Eα·sinθ) / |E|
kp = 2·0.95·ωn,  ki = ωn²,  ωn = 1000 rad/s
ωe = ki·∫ε dt (+ kp·ε),  θ = ∫ωe dt
```

### 4.7 采样点为什么要跟着占空比走

PWM 是“计数器到 CMP 置位、到周期复位”，所以**零矢量（三相下管全通）区间是 `[max(CMP), ARR]`**。
电流在这个区间里是三角波，只有**中点**才是平均电流：

```
采样点 = (max(duty) + 1) / 2        （标幺，最后钳到 0.9375）
```

固定采样点（比如放在周期末尾）会采到纹波峰值，表现为“注入 Id 时 Iq 虚高”这类假象。

### 4.8 关键参数一览（改电机时只看这张表）

| 位置 | 参数 | 当前值 | 说明 |
|---|---|---|---|
| `mc_ctrl.c` | `FOC_Motor.R` | 33 mΩ | 相电阻 |
| `mc_ctrl.c` | `FOC_Motor.Ld/Lq` | 2.5 µH | 相电感 |
| `mc_ctrl.c` | `Pole_Pairs` | 7 | 极对数 |
| `mc_ctrl.c` | `In_fre` / `In_ex_div` | 42.5 kHz / 32 | 电流环 / 外环分频 |
| `mc_ctrl.c` | `Dead_time` | **300 ns** | 必须与 HRTIM 实际死区一致 |
| `mc_ctrl.c` | `PWM_fre` | **85 kHz** | PWM 载波（控制环仍 42.5 kHz） |
| `mc_ctrl.c` | 带宽系数 | `/20` | 电流环目标带宽 |
| `mc_ctrl.c` | `Speed_threshood` | 30 rps | 切闭环阈值 |
| `mc_ctrl.c` | `VF.Acceleration` | 10 rps/s | 开环加速度 |
| `mc_ctrl.c` | 速度环 PI | 0.1 / 0.8 | 限幅 ±35 A |
| `mc_basic.c` | `SAMPLE_RES` / `AMP_GAIN` | 2 mΩ / 20 | 电流换算 |
| `mc_basic.c` | `VBUS_DIV` | 8.25 | 实测标定后的分压比 |
| `hrtim.c` | 死区 | **408 计数 = 300 ns** | 死区时钟 1.36 GHz |

### 4.9 参数辨识（可选，默认启用）

上电时 `FOC_Para_Recognition()` 会用直流注入法估一次 R 和 L：

```
1. 只开 A、B 两相，C 相关断
2. 施加固定差压（A=0.5, B=0.3），等电流稳定
3. 在两个采样点各取 100 次电流平均 → i1、i2
4. R = (V_line / i - 2·Rds(on) - 2·R_shunt) / 2
   L = (V_line · dt / di) / 2
```

**必须说清楚的两件事**：

1. **精度完全取决于电流采样**。分流电阻 2 mΩ + CSA 20 V/V → 40 mV/A，换算约 20 mA/LSB；
   死区电压（300 ns × 2 边 = 约 0.6 V）在低压调制时与信号同量级，会直接把 R 拉偏数倍。
2. **L 只能给量级**。85 kHz 下 2.5 µH 电机的电流纹波只有 0.03 A（约 1.5 个 LSB），
   零矢量里的电流衰减更难分辨，所以 L 的误差通常在 30% 以上。

当前实现带了三重保护：电流太小（<1 A）不采信、两点差太小（<0.05 A）不采信、
结果越界（R 不在 1 mΩ~10 Ω、L 不在 10 nH~100 mH）自动退回标称值。

**结论**：辨识结果当作初值，不要当标定值。真正可靠的验证方式是给电流环一个阶跃，
看超调和上升时间——那才反映真实的 L 和 R。

---

## 五、上位机通信（USB CDC）

### 5.1 下发命令（ASCII）

一行一个数（`\r`/`\n` 结尾，或者空闲 20 ms 自动断帧），单位 **rps（机械转/秒）**：

```
50        → 速度给定 50 rps（= 3000 rpm，7 极对 → 350 Hz 电频率）
0         → 停机（关输出、复位 FOC 状态）
```

非零给定会被自动抬到 `Speed_threshood`（20 rps）以上，因为低于这个转速无法无感闭环。

### 5.2 上传波形（JustFloat）

每帧 **28 字节**：6 个 float（小端）+ 帧尾 `00 00 80 7F`。VOFA+ 选 **JustFloat**、6 通道。

| 通道 | 内容 | 单位 |
|---|---|---|
| 0 | Ia | A |
| 1 | Ib | A |
| 2 | Ic | A |
| 3 | Vbus | V |
| 4 | V/F 开环给定速度 | rps |
| 5 | PLL 估计速度 | rps |

> `JF_Push()` 只写环形缓冲（255 帧），`JF_Task()` 在主循环里搬 USB；
> 缓冲满就丢新帧，不会阻塞控制。

---

## 六、编译与烧录

### 6.1 工具链

```
arm-none-eabi-gcc 14.3.1（ST 官方 bundle）
CMake ≥ 3.22 + Ninja
```

### 6.2 命令行

```bash
cmake --preset Release
cmake --build --preset Release
```

产物：`build/Release/project.elf`

### 6.3 脚本 / VS Code

```
tools/build_release.ps1     编译
tools/flash_usb.ps1         USB DFU 烧录（需要 BOOT0 拉高后复位）
tools/flash_swd.ps1         ST-Link 烧录
```

VS Code 里 `Ctrl+Shift+B` 直接调 `build_release.ps1`。

---

## 七、移植到新硬件

按这个顺序做，每一步都能单独验证，出问题容易定位。

### 第 1 步：CubeMX 外设

1. **HRTIM**：Master 定时器做时基（周期 32000、预分频 MUL8、重复计数 0），
   Timer A/E/F 产生三对互补输出，`SET` 源接 `MASTER CMP1/2/3`，`RESET` 接周期；
   Master `CMP4` 作为 ADC 触发；打开 Master 重复中断。
2. **ADC1/2/3**：外部触发选 `HRTIM_TRG1`，采样时间 ≥ 47.5 周期，循环 DMA，溢出覆盖。
3. **ADC5 + OPAMP5**：跟随器模式，输出接 ADC 内部通道。
4. **SPI2**：主模式、16 位、CPOL=0 / CPHA=2Edge、约 10 MHz。
5. **USB**：CDC，接收回调里 `USB_Rx_Handle()`。
6. **死区**：直接在 CubeMX 里填，值 = 死区时间 × 死区时钟频率（本项目 100 ns × 1.36 GHz ≈ 136）。

> CubeMX 里配了死区后，`hrtim.c` 里会有 `DTLOCK`，**运行期再改死区是改不动的**，必须从 .ioc 改。

### 第 2 步：改 `mc_basic.c`

```c
#define ADC_HANDLE_A/B/C    电流对应的 ADC 句柄
#define PWM_TIMER_A/B/C     三相用哪几个 HRTIM 定时器
#define PWM_CHANNEL_HA/LA … 高/低侧分别是哪个输出（最容易搞反！）
#define SAMPLE_RES / AMP_GAIN   分流电阻与运放增益
#define VBUS_DIV            母线分压比（先填标称，再用万用表标定）
```

### 第 3 步：换驱动芯片（如果不是 DRV8334）

重写 `drv8334.c/h` 即可，接口保持：

```c
bool DRV_Init(void);
bool DRV_ClearFault(void);
HAL_StatusTypeDef DRV_WriteReg(uint8_t reg, uint16_t data);
HAL_StatusTypeDef DRV_ReadReg(uint8_t reg, uint16_t *data);
```

要点：上电时序、`ENABLE_DRV` 之前必须先释放 `DRVOFF`、故障是**锁存**的（`CLR_FLT` + 重新使能两步）。

### 第 4 步：改电机参数

`mc_ctrl.c` 的 `FOC_Para_Calculation()` 里填 `R / Ld / Lq / Pole_Pairs`，
PI 参数会自动按 4.5 节的公式重算，不需要手调 Kp/Ki。

### 第 5 步：按这个顺序验证

```
① SPI 回读通过      → 读 IC_STAT1，DRV_STAT=1、FAULT=0
② 静态矢量          → 手动给一个固定角度 + 小电压，确认有吸力、电流和理论值一致
③ 电流采样           → 三相电流之和 ≈ 0；给已知电流看读数对不对
④ 母线采样           → 和万用表对比，标定 VBUS_DIV
⑤ 对齐              → 0.6 V / 200 ms，转子被吸住
⑥ V/F 开环          → 慢慢加速，看 PLL 估计速度是否跟随
⑦ 切闭环            → 到阈值后闭环，速度能稳在给定值
```

---

## 八、几个容易踩的坑

| 坑 | 现象 | 原因 |
|---|---|---|
| 比较值写错定时器 | 电机没反应、电流很小 | `__HAL_HRTIM_SETCOMPARE` 要传 `HRTIM_TIMERINDEX_MASTER`（0x06），传 `HRTIM_TIMERID_MASTER`（0x01）会写进 Timer B |
| 计数器被停掉 | 停机后再也无法启动 | 停机只关输出（`ODISR`），不要停计数器——ADC 触发和 FOC 中断都靠它 |
| 母线读不到 | 速度为 0、PI 限幅为 0 | ADC5 是 HRTIM 触发的，计数器不跑就永远采不到 |
| 采样点固定 | 电流读数虚高、纹波大 | 采样点必须跟随占空比到零矢量中点 |
| 中断里调 HAL | 偶发卡死 / 输出不更新 | `HAL_HRTIM_*` 内部有锁，中断里抢不到会静默返回 `BUSY`；关键路径直接写寄存器 |
| 切闭环不 bumpless | 切换瞬间失控、PLL 跑飞 | PI 从 0 输出起步 → 电压塌陷 → 反电动势消失 → PLL 积分跑飞 |
| 驱动死区模式 | 电机不转 | `DEADT_MODE=1`（监测栅极）在某些栅极参数下会一直判违例 |

---

## 九、已知限制

1. **切闭环是硬切换**：PI 积分器没有预置成 V/F 的稳态电压，偶发切换瞬间 PLL 失锁。当前用“慢一点的开环加速度 + 较低阈值”规避，正确做法是 bumpless 预置。
2. **速度环阻尼偏轻**：实测幅频在 0.5~1 Hz 有 1.1~1.17 倍的小峰，带宽 ≈3.6 Hz。
3. **没有死区补偿**：300 ns 死区在 85 kHz 下占 2.5% 占空比；实测在 20% 差压的辨识工况里，约 30% 的调制电压被死区吃掉。
4. **没有弱磁**：转速上限由母线电压和反电动势决定。
5. **观测器带宽上限 80 krad/s** 对 23.5 µs 的采样周期偏大，高速时可能数值振荡。
6. 只在**一台电机、一块板**上验证过。
7. **参数辨识只作初值参考**：辨识结果的可信度完全取决于电流采样精度（分流电阻容差、CSA 增益、ADC 标定）。死区占比大或电流小时，R 的误差会被放大数倍，L 只能给出量级。对控制而言，最终应以标称值 + **电流环阶跃响应**为准。

---

## 十、许可

MIT，见 [LICENSE](LICENSE)。
第三方组件（HAL、CMSIS、USB Device Library）版权归 STMicroelectronics，见 [NOTICE.md](NOTICE.md)。
