# SD 卡固化 FPGA 使用说明

本工程已改为由 STM32F429 在每次上电时，从 SD 卡读取 RBF 文件，并通过 Cyclone IV 的 PS（Passive Serial）接口配置 FPGA。它不再依赖 JIC/EPCS4 完成启动。

## 1. 硬件跳线

断电后按开发板丝印连接配置选择排针：

- `Ex_DCLK` 连接 `PS_DCLK`
- `Ex_DATA0` 连接 `PS_DATA0`
- `Ex_MSEL0` 连接 `GND`

不要按 AS 模式连接。完成跳线后再上电。

本工程使用的板级连接为：

| PS 信号 | STM32F429 引脚 |
| --- | --- |
| nCONFIG | PC13 |
| DATA0 | PH6 |
| DCLK | PH7 |
| INIT_DONE | PI8 |

板载 SD 卡使用 4-bit SDIO：PC8、PC9、PC10、PC11、PC12 和 PD2。

## 2. 准备 SD 卡

1. 将 SD 卡格式化为 FAT16 或 FAT32，不要使用 exFAT。
2. 把 `deploy/sdcard` 目录中的内容复制到 SD 卡根目录。
3. 最终文件路径必须严格为 `IAP_FPGA/FPGA.RBF`。
4. 把 SD 卡插入开发板。

已经生成好的文件位于：

`deploy/sdcard/IAP_FPGA/FPGA.RBF`

## 3. 烧录 STM32

通过 SWD 将以下固件烧入 STM32。只要 SD 启动程序不变，这一步只需执行一次：

`source/zuolan_stm32/MDK-ARM/zuolan_STM32/STM32.hex`

上电时 STM32 会先加载 FPGA，成功后才初始化 FMC 和原测量程序。

UART1 115200 波特率会输出启动状态。成功信息如下：

```text
FPGA_SD_BOOT ok bytes=...
```

失败时每秒重试一次，常见信息如下：

| 信息 | 含义 |
| --- | --- |
| `sd_mount_failed` | SD 卡未识别、格式不支持或接触不良 |
| `rbf_open_failed` | `IAP_FPGA/FPGA.RBF` 不存在或文件名不符 |
| `rbf_bad_size` | RBF 文件损坏或不是当前 FPGA 镜像 |
| `init_done_stuck_high` | PS 跳线错误，或 INIT_DONE 线路未进入配置状态 |
| `rbf_read_failed` | 配置过程中 SD 读失败 |
| `fpga_init_not_done` | 数据传完但 FPGA 未进入用户模式，检查跳线和 RBF |

## 4. 更新 FPGA 程序

修改 FPGA RTL 后，在工程根目录运行：

```powershell
powershell -ExecutionPolicy Bypass -File source\zuolan_FPGA\script\build_sd_rbf.ps1
```

脚本会完成 Quartus 全编译、SOF 转 RBF，并更新 `deploy/sdcard/IAP_FPGA/FPGA.RBF`。随后只需替换 SD 卡中的同名文件，不需要重新烧 JIC。

如果已经确认 SOF 是最新的，可加 `-SkipCompile` 只转换和部署 RBF。

## 5. 启动机制

SD 卡本身不直接配置 FPGA，也不会把数据写入 FPGA 的非易失存储。真正的启动链为：

`STM32 内部 Flash 固件 -> SD 卡 FAT32 -> FPGA.RBF -> PS GPIO -> FPGA SRAM`

因此 SD 卡必须在每次上电时保持插入。FPGA 掉电后 SRAM 配置仍会丢失，但下次上电会由 STM32 自动恢复，达到整机使用上的断电固化效果。
