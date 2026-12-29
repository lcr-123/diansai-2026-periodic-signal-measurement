# 2026 全国大学生电子设计竞赛 G 题：周期信号测量分析装置（STM32F429 + Cyclone IV FPGA）

面向 10 kHz–500 kHz 周期信号的便携式测量分析装置：双路 12-bit 高速采样、STM32 与 FPGA 通过 FMC 并行总线协同处理，完成频率、幅值、谐波及波形/频谱显示，并支持强干扰环境下的测频稳健性处理与串口屏人机交互。

## 功能与实现

- **STM32 + FPGA 协同采集**：STM32F429IGT6 通过 FMC Bank2 16-bit 地址/数据复用总线访问 Cyclone IV EP4CE10F17C8，FPGA 负责确定性高速采样、FIFO 缓冲、计频与波形输出。
- **信号处理算法**：FFT 频谱分析 + 最小二乘拟合，测量基波/谐波频率、幅值、Vpp、真 RMS 与相对相位；支持 FIR/Butterworth 滤波、相位测量与 Kalman 滤波等模块。
- **多帧投票测频与频点避让**：64/96/128 倍基频多档粗分析、多帧投票与频点避让，在强干扰/混叠条件下识别并抑制干扰，提高复杂信号测量精度与稳定性。
- **三问运行时切换**：KEY1/KEY2/KEY3 切换第一/二/三问工况，KEY4 一键重测；第三问通过多采样档避让与目标谐波模型分离干扰。
- **人机交互**：USART HMI 串口屏实时显示时域/频谱波形与测量参数，支持工况切换、冻结/重测等交互。
- **FPGA 启动**：STM32 从 SD 卡读取 FPGA RBF 并通过 PS 接口完成配置（见 `docs/SD卡固化FPGA使用说明.md`）。

> 实测记录（来自项目设计报告/验收记录）：可稳定测量 10 kHz–500 kHz 范围内基波与谐波；基频识别误差接近 0；峰峰值相对误差 ≤ 1.1%，有效值相对误差 ≤ 4.5%，叠加 3–10 MHz 干扰后附加误差 ≤ 0.34%，单次测量耗时约 0.6 s。

## 硬件平台

- 主控：STM32F429IGT6（Cortex-M4F，180 MHz）+ Cyclone IV E EP4CE10F17C8
- 数据链：双路 AD9226（12 bit）采集；双路 AD9764（14 bit）输出；AD9833 / 四通道 AD9959 DDS
- STM32 ⇄ FPGA：FMC Bank2，16-bit 地址/数据复用，基地址 `0x64000000`

## 仓库结构

```text
source/
  zuolan_stm32/                 STM32 裸机工程（HAL）
    Core/                       CubeMX 生成的时钟、GPIO、FMC、UART、DAC、SDIO 等
    MY_Utilities/               公共类型、FMC 寄存器映射、FPGA 控制位
    MY_Hardware_Drivers/        AD 采集/测频、DA 输出、按键、AD9833、AD9959、SD 启动
    MY_Communication/           UART 中断接收、二进制帧、HMI ASCII 输出
    MY_Algorithms/              FFT/THD/SINAD、FIR、相位、Kalman
    MY_APP/                     PID、非抢占调度器、G 题三问测量状态机
    test/                       硬件/算法/通信/契约测试脚本
    zuolan_STM32.ioc            STM32CubeMX 工程配置
  zuolan_FPGA/                  Quartus Prime 18.1 工程
    src/                        FMC 从接口、双 AD NCO/FIFO/计频、双 DA DDS/波形 RAM
    ip/                         PLL、FIFO、正余弦/三角/锯齿 ROM IP
    prj/                        Quartus 工程配置（qpf/qsf/sdc）
    script/, test/              波形生成、构建与自检脚本
docs/                           模块说明、接口映射与设计文档
```

## 开发环境

- **STM32**：STM32CubeMX 6.17.0、STM32CubeF4 1.28.3、Keil MDK-ARM V5 / ARM Compiler 5.06u7；算法使用 CMSIS-DSP，裸机 HAL（无 RTOS）
- **FPGA**：Quartus Prime 18.1 Standard Edition，顶层 `TOP`，工程 `source/zuolan_FPGA/prj/ZUOLAN_FPGA_OBJECT.qpf`
- **串口屏**：USART HMI（800×480，6 英寸以上）

## 编译与运行

1. **STM32**：用 CubeMX 打开 `source/zuolan_stm32/zuolan_STM32.ioc`，按 CubeF4 1.28.3 补齐标准 HAL/CMSIS 驱动与 CMSIS-DSP 库（为保持仓库精简，ST 官方 `Drivers/`、`Middlewares/` 以及 Keil 编译产物未纳入版本管理）；再用 Keil 打开 `MDK-ARM/zuolan_STM32.uvprojx` 编译下载。
2. **FPGA**：用 Quartus 18.1 打开 `source/zuolan_FPGA/prj/ZUOLAN_FPGA_OBJECT.qpf`，编译生成 SOF/RBF；引脚约束见同目录 `.qsf`，时序约束见 `.sdc`。
3. **FPGA 上电加载**：按 `docs/SD卡固化FPGA使用说明.md` 配置跳线，将 RBF 放入 SD 卡，由 STM32 上电时配置 FPGA。
4. **运行**：KEY1/2/3 选择第一/二/三问，KEY4 立即重测；USART HMI 串口屏显示波形与测量参数。

## 文档

- `docs/G题_周期信号测量分析装置.pdf`：赛题原文
- `docs/zuolan_v5系统设计说明.pdf`：系统总体设计
- `docs/硬件接口与寄存器映射.pdf`：STM32–FPGA 接口与寄存器定义
- `docs/STM32模块使用说明.pdf` / `docs/FPGA模块使用说明.pdf` / `docs/总体模块讲解.pdf`：模块说明
- `docs/SD卡固化FPGA使用说明.md`：SD 卡配置 FPGA 启动流程
- `docs/G题_USART_HMI交互优化代码.md`：串口屏交互与界面状态约定

## 说明

本仓库用于作品展示与学习交流，包含核心自研代码、工程配置与技术文档；第三方标准库（STM32Cube HAL/CMSIS、Quartus IP 生成文件等）及编译中间产物请按上述开发环境自行恢复。