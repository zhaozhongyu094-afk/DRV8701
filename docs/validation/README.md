# DRV8701 1.9.1-dev 构建与验证

## 转向灵敏度修订

[手持端 HEX](../../Handheld_F103/Objects/Handheld_F103.hex) 由 GNU Arm 14.3.1 构建，Flash 占用 28,872 字节，SHA-256 为 `e856bde5d3be792f5f3f5423fb331a5f8d46040728f27f301aec0b639c61962c`。手持端通过 Keil 5 全量重编，0 错误、0 警告。车端重编 HEX 的 SHA-256 与下表相同。

双端 ARM 仿真使用 30% 车端限幅。默认 60% 灵敏度下，满杆原地右转得到左右轮 PWM +18%、−18%，直行满油门得到 +30%、+30%。从手持菜单调到 55% 并保存，遥控器重启后满杆原地左转得到 −16.5%、+16.5%。另已验证 17 档灵敏度的左右对称性、原回中边界，以及旧版标定记录的读取。实车手感待试。

## 2026-12-11 急停与摇杆恢复修订

本次急停修订的两份 HEX 来自 GNU Arm 14.3.1，保留校准向导和协议 v3。Keil 5（ARMCC 5.06 update 7）独立全量重编两端，均为 0 错误、0 警告。

| 固件 | Flash 占用（字节） | HEX SHA-256 |
|---|---:|---|
| [车端](../../DRV8701_F103/Objects/DRV8701_F103.hex) | 44,488 | `c1458fc032f3ccf8006f714d2e921c2cb6d71f0a3ad33743fc4ca6aee895f513` |
| 手持端（急停修订） | 28,704 | `7fe3a1f9721a83a684d6966b2c7fe82624317fe153891213933736f8d0125de0` |

双端 ARM 仿真覆盖断联超过 1 秒后送达急停、车端解锁、重新回中、500 ms 失联停车，以及换向时的 100 ms 死区。车端 SPI 故障注入覆盖完整急停包出队后清 RX_DR 超时。手持端 C 测试覆盖迟到的 DMA 回调和长时间停采后的首个偏杆读数。实车时序待测。

同版双端固件持续通信 300 秒虚拟时间，传递 15,000 帧驾驶指令和 15,000 帧回报，正常驾驶期间急停帧为 0。三组固定种子的有损链路测试均在上行完全中断满 500 ms 时归零。上述双端仿真使用表中校验值对应的默认配置。

## 2026-12-10 基线记录

固件提交 `6dbd10a9c91082e9d501dabdef66e0c870d096f8`，独立分支 `fix/direct-drive-v3`。 [默认配置](summary.json)和[隐藏向导配置](no_wizard/summary.json)各通过 13 个阶段。主机运行了实际 C 逻辑，Unicorn 执行了双端 ARM ELF。下列数值来自软件测试或工程配置，未在真实 NRF、电机或 Keil 上测量。

### 基线默认固件 · 保留可选向导

| 项目 | 车端 | 手持端 |
|---|---:|---:|
| GNU 编译警告 | 0 | 0 |
| Flash 占用 / 可用字节 | 46,808 / 63,488 | 30,760 / 63,488 |
| 静态 RAM 字节 | 5,132 | 2,040 |
| 含堆栈预留的 RAM 字节 | 9,740 / 20,480 | 6,648 / 20,480 |
| 保留参数区 | 2 KiB | 2 KiB |

RAM 预留值来自链接布局。栈峰值未在硬件测量。两个 HEX 的 SHA-256 如下。

```text
4946c15f5ab1ed572e0d0366450999f0112e7094c9ce88afe1ad96726ab988b4  DRV8701_F103.hex
ec451a374994e55023a926af6438b03eabf24454de33c0653a7759fef0fcf50d  Handheld_F103.hex
```

[构建和测试输入清单](source_manifest.json)的汇总摘要为 `f6908c9739f7efd6247ae40495f313ae891c1f18ddc1be72d88b2b368f86f130`。两端的 HEX 摘要均与长时间通信模拟所用版本一致。

## 隐藏向导配置

[隔离构建记录](no_wizard/build.log)使用同一提交的临时副本。[输入清单](no_wizard/source_manifest.json)仅有 `Shared/project_config.h` 的摘要与默认版不同，`APP_ENABLE_CALIBRATION_WIZARD` 设为 `0U`。双端编译警告均为零。车端 Flash 占 42,060 字节，含堆栈预留 RAM 占 9,732 字节。手持端为 30,752 和 6,648 字节。该配置参加了正常启动、掉线恢复、限幅保存和有损链路测试。300 秒双端持续通信仅在默认版执行。

```text
bb84e6b6831141dd66216d4daa1611f14ad141caa3666306c4291de57c0540b3  no_wizard/DRV8701_F103.hex
c353623850b018600ab19b7d0c0b006088e150455f77a4889fbf495cadbe090a  no_wizard/Handheld_F103.hex
```

## 结果与适用范围

| 证据 | 观察到的结果 |
|---|---|
| [双端联调](paired_elf.log) | 只丢 STATE 到 251 ms 时，ADC 样本年龄 3 ms，车端接受控制年龄 14 ms，左右输出 268‰、178‰，锁为 0。随后改变摇杆方向，两轮输出响应。自上电起没有任何遥测也能控制 |
| [控制中断](paired_elf.log) | 在测试时钟 499 ms 时输出仍非零，达到 500 ms 时归零。偏杆恢复不动，回中再操作可继续。ADC 失效触发暂停 |
| [持续通信](link_soak.log) | 300,000 ms 虚拟时间，15,000 帧 DRIVE、15,000 帧回传，内含 7,500 帧 STATE，STOP 0 次。四种上电或单端重启场景各 5 轮。该项用正常虚拟链路，丢包另测 |
| [混合启动标记](mixed_boot.json) | 旧发送端残包与当前 PAUSE、降油门和新启动包同批到达。观察到的油门指令依次为 0、300、0，前后两种情形均归零等待回中 |
| [有损通信](impaired_link_elf.log) | 三轮各 6 秒虚拟通信，分别使用 0、5、9 ms 任务相位，注入延迟、重复、丢包以及连续 1.4 秒下行中断。每 10 ms 采样的控制年龄最大值依次为 150、215、119 ms，无意外锁定。每轮另测上行完全中断 |
| [换向寄存器](motor_timing_elf.log) | 两个方向及限幅降零后恢复三种情况，100 ms 死区内维持原方向，重新切换时 CCR 为零，第一步为 10‰ |
| [手持 Flash](handheld_flash_elf.log) | 25 个模拟断电位置、28 种 HAL 异常、6 个菜单保存结果，以及记录损坏和默认参数回退 |
| [隐藏向导菜单](no_wizard/remote.log) | 遍历 6 项设置，离线编辑并保存死区，从第三项调整和保存车端限幅 |
| [遥控器](remote.log) | 7 组宿主测试。含无 ACK / 无 STATE 的 5 分钟逻辑回归、组合键、OLED、按键标定及 GPIO 模拟 SPI |
| [车端应用](car_elf.log) | 13 组测试。含看门狗写寄存器顺序、复位标志、K4、nFAULT、前台超时、启动失败恢复、重复和回绕、同批暂停、冷启动同标识恢复、配置持久化 |
| [车端无线](radio_elf.log)与[手持无线](handheld_radio_elf.log) | 分别 9、6 组，覆盖接收地址恢复、异常与超时、配置漂移、重初始化以及旧包清理 |
| [电驱](control.log) | 向导启用和关闭共 16 组，含限幅、换向、标定、保存失败回退与旧参数迁移 |
| [显示](ui.log)和[功率](power.log) | 原生 128×64 范围、离线菜单、三路采集有效性及 I²C 异常恢复 |
| [构建](build.log)与[布局](layout.log) | 两端 GNU 重建，核对 GNU/Keil 向量、工程路径和最后两页 Flash 保留范围 |

## 复现环境

Debian GNU/Linux 13.7，x86_64。执行时系统可见 Intel Xeon Platinum 8573C、9 个逻辑 CPU、约 2.30 GHz、9.7 GiB 内存、无交换区。工作盘共 20 GiB，检查时可用约 17 GiB。云端可见资源不代表独占硬件配额。

GNU Arm GCC 14.2.1、宿主 GCC 14.2.0、Python 3.12.16、Unicorn 2.1.4、pyelftools 0.33。目标 `STM32F103xB`，Cortex-M3，Thumb，软件浮点，C99，`-Os`，newlib-nano。构建脚本按照 Keil 工程 C 源清单，并行编译默认最多 8 个任务。

```bash
python3 tools/validate.py --cc arm-none-eabi-gcc
python3 tools/validate.py --no-wizard --cc arm-none-eabi-gcc
python3 tests/run_link_soak.py
```

未执行 Keil Rebuild、ST-LINK 烧录或真实射频与电机操作。虚拟链路和寄存器模型无法测出物理空口时序、干扰、LSI 漂移、板上复位时的输出、电流精度及真实 Flash 掉电行为。台架目标见[验收记录](../IMPLEMENTATION.md)。`strict/` 仅保留 1.8.3 历史记录。
