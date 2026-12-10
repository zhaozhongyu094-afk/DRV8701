# 本地完整验证记录 · 1.8.1-dev

验证时间：2026-12-10 13:22:21（Asia/Shanghai）。总宏 `APP_SIMPLE_STARTUP=0` 与 `=1` 两种标准配置分别完成八阶段验证，均通过。仓库默认宏与配套 HEX 均为 **1：简易启动**。

本次运行实际 C 源码及已链接 ARM ELF，外设与无线交付由测试环境模拟；没有执行物理板卡烧录或 Keil 编译。GitHub Actions 状态请查看对应提交的远端记录。

## 简易模式构建结果

| 端 | Flash 字节 / 63,488 | 静态 RAM 字节 | 含栈堆预留 RAM / 20,480 | 编译警告 |
| --- | ---: | ---: | ---: | ---: |
| car | 41508 | 5240 | 9852 | 0 |
| handheld | 30276 | 2052 | 6660 | 0 |

栈预留 4096 B、堆预留 512 B；车端另有 4 B 对齐。这里是链接空间预留，没有测量运行时栈峰值。末尾 2 KiB Flash 留给参数，不计入 62 KiB 程序范围。

编译器：`arm-none-eabi-gcc (15:14.2.rel1-1) 14.2.1 20241119`。

## 本次覆盖

- 控制实际源：完整模式 9 组、简易模式 4 组；保存与默认映射、限幅、停机和真实标定状态。
- 手持实际源：7 个测试二进制，含两种模式的 ADC 归一化和实际 Rocker DMA、严格/简易 Menu、实际 Key 消抖。
- UI 两种配置：33 + 18 张原生 128×64 单色帧，入口、编辑、锁定菜单、明确解锁与像素边界。
- 电源、参数区与启动布局回归；两种配置的车端 ARM ELF 各 6 组。
- 双端 ARM ELF：完整模式 4 组，简易模式 9 组；未标定首次自动 ARM、拨杆启动等待回中、无 ADC/按住 STOP 阻止自动授权、STOP 后解锁不自启、主动撤权保持待命、失联停机。
- 两份 ELF 必须解析出完全一致的共享配置；关闭标定不改变真实标定标志。

## 配套固件 SHA-256

- [DRV8701_F103.hex](../../DRV8701_F103/Objects/DRV8701_F103.hex)：`72c044ce892a1cdb45ee80692c2f44d91310bce59a7ff5f782d6bf50a1c2bb57`
- [Handheld_F103.hex](../../Handheld_F103/Objects/Handheld_F103.hex)：`9192394d752c9152908f897b37ec5c0da311486aee946eca5c39594f76f03f3e`

## 简易模式各阶段日志

| 阶段 | 结果 | 用时（秒） | 日志 |
| --- | --- | ---: | --- |
| build | PASS | 3.063 | [build.log](build.log) |
| control | PASS | 1.502 | [control.log](control.log) |
| remote | PASS | 1.345 | [remote.log](remote.log) |
| ui | PASS | 1.459 | [ui.log](ui.log) |
| power | PASS | 0.215 | [power.log](power.log) |
| layout | PASS | 0.119 | [layout.log](layout.log) |
| car_elf | PASS | 0.511 | [car_elf.log](car_elf.log) |
| paired_elf | PASS | 3.699 | [paired_elf.log](paired_elf.log) |

## 完整标定模式回归

将总宏暂设为 `0U` 后重新构建两端，八阶段均通过；保留原向导、已标定要求和手动 ARM。完成后恢复 `1U` 并重跑全流程，生成上面的默认固件。

[完整模式汇总](strict/summary.json) · [源输入清单](strict/source_manifest.json) · [构建日志](strict/build.log) · [车端 ELF](strict/car_elf.log) · [双端 ELF](strict/paired_elf.log)

完整模式源清单与当前清单的配置差异为总宏取值；它记录该次实际构建输入，不用于指认当前默认二进制。没有宣称遍历所有独立细分宏的组合。

## 可追溯输入

默认简易模式源输入 SHA-256：`986a2a6b07c0e92332262670544bb1d05cd9b04aac612b0b9f5c938cf470dacd`。

[结构化汇总](summary.json) · [逐文件源输入清单](source_manifest.json)

重跑：`python3 tools/validate.py --cc arm-none-eabi-gcc`。构建报告的 `project_switches` 字段来自实际编译器预处理结果。源清单包含工程、源代码、启动/链接文件和测试工具；生成固件、文档和图片不参与源输入哈希。不同编译器可能改变体积、地址和 HEX 哈希，应以对应构建报告为准。
