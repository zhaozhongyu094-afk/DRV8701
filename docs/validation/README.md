# 本地完整验证记录 · 1.8.2-dev

验证完成时间：2026-12-10 14:43:43（Asia/Shanghai）。总宏 `APP_SIMPLE_STARTUP=0` 与 `=1` 两种标准配置分别完成八阶段验证，均通过。仓库默认宏与配套 HEX 均为 **1：简易启动**。

本次运行实际 C 源码及已链接 ARM ELF，外设与无线交付由测试环境模拟；没有执行物理板卡烧录或 Keil 编译。GitHub Actions 状态请查看对应提交的远端记录。

## 简易模式构建结果

| 端 | Flash 字节 / 63,488 | 静态 RAM 字节 | 含栈堆预留 RAM / 20,480 | 编译警告 |
| --- | ---: | ---: | ---: | ---: |
| car | 41528 | 5240 | 9852 | 0 |
| handheld | 30904 | 2060 | 6668 | 0 |

栈预留 4096 B、堆预留 512 B；车端另有 4 B 对齐。这里是链接空间预留，没有测量运行时栈峰值。末尾 2 KiB Flash 留给参数，不计入 62 KiB 程序范围。

编译器：`arm-none-eabi-gcc (15:14.2.rel1-1) 14.2.1 20241119`。

## ARM 修复回归

修复前已复现三类失败：首个 ARM 包丢失导致约 1 秒后误发 STOP；车端本地 ARM 后首次 HELLO 误触发 LINK 锁；原中位区 ADC 值在新默认配置下不再归零。修复后的宿主与 ARM ELF 回归通过，详细路径见 [ARM 连接修复记录](../ARM_CONNECTION_FIX.md)。

本轮增加了有限定向丢包、延迟和重复包交付。覆盖首个 ARM/RESULT/ARM_WAIT STATE 丢失、迟到 STATE、同序号重放、STOP 压过 ARM 重试、本地先 ARM 后首次发现，以及首次尚未授权时连续缺失 STATE 再恢复。宿主另覆盖 3 秒超时不发无谓 STOP、迟到会话不复活、对端变化和终态退出、偏中可进入设置。

模型没有实现 NRF 半双工周转、硬件 ACK 时序、三项硬件 FIFO、模拟 ADC 噪声或真实 OLED 总线耗时；不能由软件回归推断实际射频距离和硬件响应时间。

## 全流程覆盖

- 控制实际源：完整模式 9 组、简易模式 4 组；保存与默认映射、限幅、停机和真实标定状态。
- 手持实际源：9 个测试二进制，含两种模式的 ADC 归一化和实际 Rocker DMA、严格/简易 Menu、实际 Key 消抖，以及两种 Dashboard/实际字体的 128×64 边界与无文字重叠检查。
- UI 两种配置：33 + 18 张原生 128×64 单色帧，入口、编辑、锁定菜单、明确解锁与像素边界。
- 电源、参数区与启动布局回归；两种配置的车端 ARM ELF 各 8 组。
- 双端 ARM ELF：完整模式 11 组，简易模式 17 组；既有正常驾驶、停机、撤权及重连回归保留。
- 原程序中位区 PA3 的 1851～2150、PA5 的 1951～2150 每个 ADC 值均归零；区外保持连续有符号输出，保存配置不被默认值覆盖。
- 两份 ELF 必须解析出完全一致的共享配置；关闭标定不改变真实标定标志。

## 配套固件 SHA-256

- [DRV8701_F103.hex](../../DRV8701_F103/Objects/DRV8701_F103.hex)：`21092d42b01c8102a3b034a21432119952f26231f1c2132bf579079fdcb3e5d6`
- [Handheld_F103.hex](../../Handheld_F103/Objects/Handheld_F103.hex)：`73dfaa2be8020b92218dc8e5a19e53e04758f3e08f64a519c5591c485c94def1`

## 简易模式各阶段日志

| 阶段 | 结果 | 用时（秒） | 日志 |
| --- | --- | ---: | --- |
| build | PASS | 2.781 | [build.log](build.log) |
| control | PASS | 1.418 | [control.log](control.log) |
| remote | PASS | 1.766 | [remote.log](remote.log) |
| ui | PASS | 1.457 | [ui.log](ui.log) |
| power | PASS | 0.220 | [power.log](power.log) |
| layout | PASS | 0.122 | [layout.log](layout.log) |
| car_elf | PASS | 0.890 | [car_elf.log](car_elf.log) |
| paired_elf | PASS | 6.355 | [paired_elf.log](paired_elf.log) |

## 完整标定模式回归

将总宏暂设为 `0U` 后重新构建两端，八阶段均通过；保留原向导、已标定要求和手动 ARM。完成后恢复 `1U` 并重跑全流程，生成上面的默认固件。

[完整模式汇总](strict/summary.json) · [源输入清单](strict/source_manifest.json) · [构建日志](strict/build.log) · [车端 ELF](strict/car_elf.log) · [双端 ELF](strict/paired_elf.log)

完整模式源清单与当前清单的配置差异为总宏取值；它记录该次实际构建输入，不用于指认当前默认二进制。没有宣称遍历所有独立细分宏的组合。

## 可追溯输入

默认简易模式源输入 SHA-256：`adfa088165160a3b79e422ab3d0dc1dcd6243b7c058e4cdd7584bc689b25a9c1`。

[结构化汇总](summary.json) · [逐文件源输入清单](source_manifest.json)

重跑：`python3 tools/validate.py --cc arm-none-eabi-gcc`。构建报告的 `project_switches` 字段来自实际编译器预处理结果。源清单包含工程、源代码、启动/链接文件和测试工具；生成固件、文档和图片不参与源输入哈希。不同编译器可能改变体积、地址和 HEX 哈希，应以对应构建报告为准。
