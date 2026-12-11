# DRV8701 双轮电驱与无线监看 · 1.9.1-dev

两端上电，松开摇杆。车端收到有效中位后进入 REMOTE，再拨杆即可行驶。普通失联达到 500 ms 时车端归零，恢复后先回中再驾驶。遥测单独过期时，对应仪表显示失效。标定向导可按需进入。

本分支使用无线协议 v3。**车端与手持端须成对使用**，无法与 v1.6 的四字节遥控器或 v1.8.x 的协议 v2 混用。固件保留每块板最后 2 KiB 的配置区，升级保留现有参数时避免整片擦除。

| 板卡 | 工程 | 同版 GNU 构建固件 | 操作 |
|---|---|---|---|
| 车端 STM32F103C8 | [Keil](DRV8701_F103/DRV8701_F103.uvprojx) | [车端 HEX](DRV8701_F103/Objects/DRV8701_F103.hex) | [五页显示、轮向、编码器](DRV8701_F103/使用说明.md) |
| 手持端 STM32F103C8 | [Keil](Handheld_F103/Handheld_F103.uvprojx) | [手持端 HEX](Handheld_F103/Objects/Handheld_F103.hex) | [三页显示、标定、遥控限幅](Handheld_F103/使用说明.md) |

## 常用入口

- [快速使用与断线排查](docs/QUICK_START.md)
- [车端面板操作与故障处理](DRV8701_F103/面板与故障说明.md)
- [摇杆映射、差速混控与转速换算](DRV8701_F103/遥控映射.md)
- [1.9.1 复现、修复和回归记录](docs/ITERATION_1.9.1.md)
- [控制逻辑与实物验收表](docs/IMPLEMENTATION.md)
- [无线协议 v3](Shared/PROTOCOL_V3.md)
- [原生 128×64 渲染示例](docs/oled_rendered/README.md)
- [构建、自动测试与固件校验值](docs/validation/README.md)

## 构建和回归

依赖 GNU Arm Embedded、newlib-nano、宿主 GCC 与 Python 3.9 以上。构建脚本从两份 Keil 工程提取 C 源文件和头文件路径，GNU 构建使用独立的启动汇编和链接脚本。

```bash
python3 -m pip install -r tests/requirements.txt
python3 tools/validate.py
python3 tests/run_link_soak.py
```

`tools/validate.py` 会重新编译两端，逐项运行主机测试、布局检查和 ARM ELF 仿真。第三条另跑 300 秒虚拟链路和多轮重启。构建输出在 `build/car`、`build/handheld`，验证记录在 `build/validation`。

若要检查关闭标定入口的版本，另运行 `python3 tools/validate.py --no-wizard`。它在临时副本中切换共享宏，验证成功后把两份 HEX 和测试记录留在 `build/no_wizard/`。默认工程和默认固件保持不变。

2026-12-11 的修订覆盖断联时的急停重发、车端接收 FIFO 出队后的 SPI 异常，以及摇杆采样中断后的回中判断。双端通过本机 Keil 5 全量重编。实车无线、供电、看门狗时序、电机输出和传感器精度仍待台架验收。
