# 本地完整验证记录

验证时间：2026-12-10 11:34:52（Asia/Shanghai）。八阶段全部通过。

这是实际 C 源码及已链接 ARM ELF 的软件验证，没有连接或烧录物理板卡。GitHub Actions 的状态应查看对应提交的远端记录。

## 构建结果

| 端 | Flash 字节 / 63,488 | 静态 RAM 字节 | 含栈堆预留 RAM / 20,480 | 编译警告 |
| --- | ---: | ---: | ---: | ---: |
| car | 46276 | 5248 | 9860 | 0 |
| handheld | 30036 | 2052 | 6660 | 0 |

栈预留 4096 B、堆预留 512 B；车端另有 4 B 对齐。这里是链接空间预留，没有测量运行时栈峰值。参数另占末尾 2 KiB Flash，不计入 62 KiB 程序范围。

编译器：`arm-none-eabi-gcc (15:14.2.rel1-1) 14.2.1 20241119`。Keil 工程配置已静态校对，本次未进行 Keil 编译。

## 固件 SHA-256

- [DRV8701_F103.hex](../../DRV8701_F103/Objects/DRV8701_F103.hex)：`4c89a3660d475a545e37a144f2a6496d1e27bdd0782a867b877d9a1db09e824f`
- [Handheld_F103.hex](../../Handheld_F103/Objects/Handheld_F103.hex)：`ce49946903715aa0d71b72883b59397eaf7e0f8868d4b905ba1f0ca26a9ac09e`

## 各阶段日志

| 阶段 | 结果 | 用时（秒） | 日志 |
| --- | --- | ---: | --- |
| build | PASS | 2.833 | [build.log](build.log) |
| control | PASS | 0.651 | [control.log](control.log) |
| remote | PASS | 0.560 | [remote.log](remote.log) |
| ui | PASS | 0.716 | [ui.log](ui.log) |
| power | PASS | 0.215 | [power.log](power.log) |
| layout | PASS | 0.118 | [layout.log](layout.log) |
| car_elf | PASS | 0.698 | [car_elf.log](car_elf.log) |
| paired_elf | PASS | 2.039 | [paired_elf.log](paired_elf.log) |

测试场景与模拟边界详见 [实施记录](../IMPLEMENTATION.md#构建与验证体系)。

## 可追溯输入

源输入汇总 SHA-256：`e7e938e02244066ce75bfd8582a034be57d767d10268712eb47c2428bca49020`。

- [结构化汇总](summary.json)
- [逐文件源输入清单](source_manifest.json)

重跑：`python3 tools/validate.py --cc arm-none-eabi-gcc`。源清单包含参与构建的工程、源代码、启动/链接文件与测试工具；生成固件、文档和图片不参与源输入哈希。不同编译器可能改变体积、地址及 HEX 哈希，应以重新构建出的配套结果为准。
