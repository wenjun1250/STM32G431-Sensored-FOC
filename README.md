# STM32G431-Sensored-FOC

[![MCU](https://img.shields.io/badge/MCU-STM32G431RBT6%20%40%20170MHz-2563EB?style=flat-square)](https://www.st.com/)
[![Control](https://img.shields.io/badge/FOC-20kHz%20SVPWM%20%7C%203--Loop-059669?style=flat-square)](#)
[![Host](https://img.shields.io/badge/VOFA%2B-JustFloat%201Mbps-7C3AED?style=flat-square)](#vofa-上位机配置与控制指令)
[![License](https://img.shields.io/badge/License-MIT-F59E0B?style=flat-square)](LICENSE)
[![Sister Repo](https://img.shields.io/badge/进阶无感篇-STM32G431--Sensorless--FOC-0891B2?style=flat-square)](https://github.com/wenjun1250/STM32G431-Sensorless-FOC)

基于 **STM32G431RBT6（170 MHz Cortex-M4F + 硬件 CORDIC）** 实现的模块化**有感 FOC 三闭环控制系统**（电流力矩环 / 速度双闭环 / 位置三闭环），支持上电自动极性辨识与双向零偏对齐校准、20 kHz 波谷零矢量同步电流采样、1 Mbps VOFA+ 实时双向交互控制。

> 姊妹进阶仓库（离线参数辨识 + 20 kHz 四阶 EKF + 零速 I/F 自启 + 堵转自恢复）：[**STM32G431-Sensorless-FOC**](https://github.com/wenjun1250/STM32G431-Sensorless-FOC)

---

## 实机演示（VOFA+ 波形 + 4006 无刷电机实时控制）

> 依次展示：**电流环外力拨动恒力矩补偿 → 速度环多阶梯平滑加减速 → 位置三闭环强行拧动回弹锁死**

![有感 FOC 三闭环实机演示](assets/demo.gif)

---

## 核心特性

- **硬件级高精度底层采样**：`TIM1` 中心对齐模式（`20 kHz`，`ARR=4250`，`RCR=1`）精准锁定波谷 `000` 零矢量时刻触发 `ADC2` 注入组同步采样两相电流（`IA` / `IC`）与母线电压（`VBUS`），上电零电流自动执行 1024 次偏置校准。
- **硬件 CORDIC 加速**：使用 STM32G4 硬件 `CORDIC` 协处理器计算正余弦，大幅压低 20 kHz 中断耗时。
- **开机免手工标定**：上电自动完成编码器方向极性辨识与正/反双向电角度零偏对齐（`foc_align.c`）。
- **三闭环模式无扰热切换**：
  - **电流/力矩环（20 kHz）**：`Id=0` 表贴式 MTPA 控制，独立力矩限压防空载飞车；
  - **速度双闭环（1 kHz 外环 → 20 kHz 内环）**：3 ms 滑动窗口 M 法低延迟测速 + `1500 RPM/s` 斜坡规划；
  - **位置三闭环（1 kHz 位置/速度外环 → 20 kHz 电流内环）**：速度/位置双模式参数解耦，位置模式关闭速度内环积分、`±10°` 积分分离 + 过零反向积分快速泄放 + `±0.15°` 死区锁位，彻底消除齿槽跳坑与高频自激。
- **完整硬件安全保护**：母线欠压/过压急停（`8V ~ 30V`）、20 kHz 相电流消抖过流保护（`8.0 A × 4 ticks`）、超速硬保护（`3500 RPM`）。

---

## 硬件配置一览

| 模块 | 规格 / 引脚分配 |
| :--- | :--- |
| **主控 MCU** | `STM32G431RBT6` @ `170 MHz`（硬件 FPU + LL CORDIC） |
| **三相 PWM** | `TIM1_CH1/2/3`（`PC0 / PC1 / PC2`），`20 kHz` 中心对齐 PWM Mode 2 |
| **半桥驱动** | `EG2104 × 3`（使能脚 `PB0 / PA1 / PA2` 高有效，`PA0` 强制拉低） |
| **电流与母线采样** | `ADC2` 注入组：`JDR1=PA6 (IA)`，`JDR2=PA4 (IC)`（`5 mΩ × 10×` 差分放大），`JDR3=PC5 (VBUS)` |
| **编码器** | `KTH7823` 增量 AB 相（`PB4 / PB5`，`TIM3` 4096 CPR） |
| **测试电机** | `4006 KV380` 航模无刷电机（`12N14P` / `7` 对极） |
| **上位机通信** | `USART1`，`1,000,000 bps`（8N1），VOFA+ `JustFloat` 协议 |

---

## VOFA+ 上位机配置与控制指令

### 1. 串口与引擎配置
- **数据引擎**：`JustFloat`
- **接口与波特率**：串口，**`1000000` bps**（8 数据位，无校验，1 停止位）
- **指令格式**：ASCII 文本，每条指令以换行符 **`\n`** 结尾（如在 VOFA+ 控件中配置 `M=%.0f\n`、`S=%.1f\n`）

### 2. 下行控制指令表

| 指令 | 含义 | 示例 | 取值范围 / 说明 |
| :---: | :--- | :---: | :--- |
| **`M=<模式>`** | **无扰切换运行模式** | `M=1\n` | `0` = 电流/力矩环<br>`1` = 速度双闭环<br>`2` = 位置三闭环（切入时自动以当前位置归零 `0°`，防累计多圈猛转）<br>**其他值（如 `M=4`）** = **紧急停机**（立刻关断功率桥并复位全部 PID 积分） |
| **`C=<电流>`** | 设定目标力矩电流 `Iq_ref` (A) | `C=0.4\n` | `-5.0 ~ +5.0 A`（电流环 `M=0` 下生效，默认 `0.40 A`） |
| **`S=<转速>`** | 设定目标机械转速 (RPM) | `S=600\n` | `-2500 ~ +2500 RPM`（速度环 `M=1` 下生效，默认 `600 RPM`，斜坡 `1500 RPM/s`） |
| **`P=<角度>`** | 设定目标机械位置 (°) | `P=360\n` | 任意多圈浮点角度（位置环 `M=2` 下生效，如 `360` = 正转 1 整圈，`-720` = 反转 2 圈） |

> 提示：开机自动对齐期间（约 1.5 s）会自动屏蔽模式切换指令，对齐完成后自动切入默认闭环模式。

### 3. 上行 6 通道实时波形定义（`1000 Hz` JustFloat）

上位机自动按当前运行模式自适应映射 `I0 / I1` 主对比通道：

| 通道 | 模式 `0`（电流环） | 模式 `1`（速度环） | 模式 `2`（位置环） |
| :---: | :--- | :--- | :--- |
| **`I0`** | 目标电流 `target_iq_a` (A) | 目标转速斜坡 `speed_ramp_rpm` (RPM) | 目标位置 `target_pos_deg` (°) |
| **`I1`** | 实测滤波电流 `Iq_filt` (A) | 实测转速 `speed_rpm` (RPM) | 实测累计位置 `actual_pos_deg` (°) |
| **`I2`** | A 相桥臂调制电压马鞍波 `Ua` (V) | A 相桥臂调制电压马鞍波 `Ua` (V) | A 相桥臂调制电压马鞍波 `Ua` (V) |
| **`I3`** | B 相桥臂调制电压马鞍波 `Ub` (V) | B 相桥臂调制电压马鞍波 `Ub` (V) | B 相桥臂调制电压马鞍波 `Ub` (V) |
| **`I4`** | C 相桥臂调制电压马鞍波 `Uc` (V) | C 相桥臂调制电压马鞍波 `Uc` (V) | C 相桥臂调制电压马鞍波 `Uc` (V) |
| **`I5`** | 电压矢量上限 `u_vec_limit_v` (`2.0 V`) | 电压矢量上限 (`Udc/√3·max_mod ≈ 6.77 V`) | 电压矢量上限 (`≈ 6.77 V`) |

---

## 工程目录与模块架构

应用层算法全部解耦在 `MDK-ARM/APP/` 下（`Core/Src/main.c` 仅保留初始化与回调桥接）：

```text
MOTOR/
├── Core/                                # CubeMX 生成的 STM32G431 外设初始化代码
├── Drivers/                             # STM32G4xx HAL / LL 驱动与 CMSIS
├── MDK-ARM/
│   ├── MOTOR.uvprojx                    # Keil MDK-ARM V5 工程（ARMCC V5.06）
│   └── APP/                             # 模块化 FOC 核心算法库
│       ├── foc_app.c/.h                 # 顶层调度、20kHz/1kHz 双节拍状态机与 VOFA 指令解析
│       ├── foc_align.c/.h               # 开机编码器极性辨识与双向零偏对齐校准
│       ├── foc_encoder.c/.h             # TIM3 编码器角度解算与 3 ms 滑窗 M 法测速
│       ├── foc_current.c/.h             # 静止零偏校准、双电阻三相重构与电流滤波
│       ├── foc_vbus.c/.h                # 母线电压采样与欠压/过压监控
│       ├── foc_clark.c/.h               # 等幅值 Clark 变换
│       ├── foc_park.c/.h                # Park / 逆 Park 变换
│       ├── foc_cordic.c/.h              # STM32G4 硬件 LL CORDIC 正余弦加速
│       ├── foc_pid.c/.h                 # 抗积分饱和 PI/PID 控制器
│       ├── foc_svpwm.c/.h               # 七段式 SVPWM 空间矢量调制
│       ├── foc_pwm.c/.h                 # TIM1 PWM 与 EG2104 功率桥安全开关封装
│       └── vofa_uart.c/.h               # USART1 1Mbps JustFloat 发送与环形缓冲指令解析
├── FOC三环PID调参与工程排障经验总结.md    # 电流/速度/位置三环实机调参与排障详录
├── MCU_CubeMX与IO配置梳理.md              # STM32G431 引脚、TIM1/ADC2/TIM3 配置笔记
├── FOC-G431实操笔记.md                    # 开发板实机调试记录
└── 有感FOC三闭环控制全流程架构图.svg/.png # 高清矢量控制全流程架构图
```

### 控制全流程架构图（预览）

- 矢量原图：[有感FOC三闭环控制全流程架构图.svg](有感FOC三闭环控制全流程架构图.svg) ｜ 高清大图：[有感FOC三闭环控制全流程架构图.png](有感FOC三闭环控制全流程架构图.png)

---

## 编译与烧录

1. 使用 **Keil µVision 5**（ARM Compiler V5.06）打开 `MDK-ARM/MOTOR.uvprojx`。
2. 编译确认 `0 Error(s), 0 Warning(s)`，使用 ST-Link / DAP-Link 下载固件。
3. 接通 `12V` 电源（确保在 `8V ~ 30V` 保护范围内），打开 VOFA+ 选择 `JustFloat` 与 `1000000` 波特率，即可实时观测波形并发送 `M / C / S / P` 指令控制电机。

---

## 开源协议与免责声明

- 本项目应用层核心代码（`MDK-ARM/APP/`）及原创工程文档采用 **[MIT License](LICENSE)** 开源；
- `Drivers/` 目录下的 STMicroelectronics HAL/LL 驱动与 ARM CMSIS 保留其各自原厂开源协议；
- **安全提示**：电机驱动涉及大电流与高速旋转部件，请务必在核对引脚、功率级参数与限流保护后再上电测试。
