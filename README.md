# DRV8701 双端遥控小车 · 1.8.0-dev

本版将此前的小车整体方案与遥控端增量方案落实为配套固件：车端五页 OLED、按键切页与 EC11 参数编辑、左右轮统一引导校准、有效编码器测速、可设置遥控最大 PWM，以及双端显式授权和停机确认。

**这是待上板验收的开发固件。** 两端 GNU Arm 构建、实际 C 源码宿主测试、已链接 ARM 程序的模拟外设测试及双端虚拟无线联调均有自动验证入口。没有进行实物烧录、电机/无线台架测试或 Keil 编译。结果与边界见 [实施与验收记录](docs/IMPLEMENTATION.md) 和 [验证报告](docs/validation/README.md)。

## 工程与固件

| 端 | Keil 工程 | 配套 GNU 构建 HEX | 使用说明 |
| --- | --- | --- | --- |
| 车载 STM32F103C8 / DRV8701 | [DRV8701_F103.uvprojx](DRV8701_F103/DRV8701_F103.uvprojx) | [DRV8701_F103.hex](DRV8701_F103/Objects/DRV8701_F103.hex) | [车端说明](DRV8701_F103/使用说明.md)、[按键与故障](DRV8701_F103/面板与故障说明.md) |
| 双摇杆 STM32F103C8 手持端 | [Handheld_F103.uvprojx](Handheld_F103/Handheld_F103.uvprojx) | [Handheld_F103.hex](Handheld_F103/Objects/Handheld_F103.hex) | [手持端说明](Handheld_F103/使用说明.md) |

两端必须使用本版配套固件。协议 v2 为固定 32 字节，使用独立地址和双字节硬件 CRC；不会自动退回旧版 4 字节协议。`Objects/*.hex` 为本次 GNU 构建产物，校验值见验证报告；不是声称已通过实物测试的正式发布版。

## 本版操作

- 车端保留 **CAR / MOTOR / PWM / POWER / LINK** 五页；主视觉为左右实际有符号 PWM，电压、电流及估算电功率放在辅助区域。所有绘制直接使用 128×64 像素。
- 车端 **K1/K2 切页，K3 切焦点或长按进入设置，EC11 旋转编辑草稿、点击确认、长按返回**。K4 为全局软件停机键，独立于界面队列检查。
- `WHEEL CAL` 依次确认**左轮正转、右轮正转**；发现左右接反或方向相反后修改候选映射并要求复测。普通单轮调试与串口直接驱动入口已移除。
- 可继续进行左右轮编码器手动转圈标定。未标定或陈旧的速度显示 `-- / UNCAL / STALE`，不会把不可用数据显示为有效零转速。
- 遥控最大 PWM 默认 **30%**，编译期硬上限 **50%**。草稿、RAM 应用、Flash 保存分别确认；提高限幅须满足停止及回中条件并撤销旧授权。
- 手持端保留 **DRIVE / CAR / LINK** 三页；K1 长按申请/解除驾驶，K2 长按无线 STOP，安全条件满足时双键长按进入设置或摇杆标定。
- 每次开机、失联或停机后都需要重新授权。恢复通信不恢复行驶；STOP 的射频 ACK 与车端实际接受、零输出确认分别处理。

## 首次上板顺序

1. 核对实际板卡的接线、电机电源与停止方式，架空车轮，以限流电源开始台架验收。
2. 分别烧录同一提交的车端和手持端 HEX。两端最后 2 KiB Flash 已为参数保留；全片擦除会清掉已有标定。
3. 车端进入设置，按 `WHEEL CAL` 引导确认左轮和右轮正转。试转上限为 10%、最长 500 ms；动力不足时向导可能判断无动作，不能据此推断接线一定错误。
4. 若要有效 RPM，继续按提示手动转动指定车轮，记录编码器通道、方向和每轮计数。电机侧/减速后计数由实际手转结果确认，不预设齿轮比。
5. 明确应用并保存车端参数。向导结束仍保持锁定，按车端指引独立解锁。
6. 手持端首次无有效摇杆参数时进入引导标定，完成中位、前后、左右、回中检查；明确应用与保存。
7. 回到 DRIVE 页、释放摇杆，长按 K1。车端确认新鲜中位帧后方能进入 REMOTE。先以低输入验证左右和正反方向，再逐项执行 [台架验收表](docs/IMPLEMENTATION.md#台架验收顺序)。

## 构建和完整验证

Linux 完整验证环境需要宿主 GCC、GNU Arm/newlib-nano 与 Python 3.11+（CI 使用 3.12）：

```bash
sudo apt-get install build-essential gcc-arm-none-eabi libnewlib-arm-none-eabi libnewlib-dev
python3 -m pip install -r tests/requirements.txt
python3 tools/validate.py --cc arm-none-eabi-gcc
```

`validate.py` 先重新构建两端，构建失败立即退出；随后依次运行控制、协议/遥控、UI、电源、链接布局、车端 ARM ELF 与双端 ARM ELF 测试。源文件在验证期间改变也会判定失败，避免拿旧固件结果证明新代码。

单独编译：

```bash
python3 tools/build.py --target all --cc arm-none-eabi-gcc
```

输出在 `build/car`、`build/handheld`；逐项日志与 JSON 汇总在 `build/validation`，真实车端渲染帧在 `build/ui_snapshots`。构建器直接读取两个 `.uvprojx` 的 C 文件与头文件列表。GNU 与 Keil 均使用显式 62 KiB Flash 布局，末尾两页不参与程序链接，均保留 4 KiB 栈和 512 B 堆。

Keil 工程仍保留，使用 ARM Compiler 5 工程配置；本次仅校对文件路径、枚举 ABI、启动向量、栈与 scatter 配置，**没有在 Keil 中编译**。

仓库提供 [GitHub Actions 工作流](.github/workflows/firmware.yml)，运行同一完整验证命令并保存构建、原生像素图及日志。是否在远端通过，以当前提交的 Actions 结果为准。

## 文档与像素图

- [本次实现、默认值、测试与实物验收](docs/IMPLEMENTATION.md)
- [本地验证证据与固件 SHA-256](docs/validation/README.md)
- [协议 v2 的线格式与会话规则](Shared/PROTOCOL_V2.md)
- [车端真实渲染图逐张查看](docs/oled_rendered/README.md)
- [此前 58 张原生 128×64 参考图逐张查看](docs/oled_reference/README.md)
- [既有小车完整方案](docs/specifications/DRV8701_电驱小车整体逻辑_详细实施方案.md)
- [既有遥控端增量方案](docs/specifications/DRV8701_遥控端增量更新实施规范.md)

参考方案保留作为需求来源。当前操作、已实现行为和实测边界以本版使用说明、实施记录与代码为准。参考图片中的示例数据不表示实测结果。

## 当前实现边界

INA3221 继续读取原三路电源；分流电阻默认换算值尚需核对，界面电流/估算功率保留未校准标记。没有改为 DRV SO 电流采样，没有据未验证电流值增加自动过流判断，也没有加入速度闭环。

启动代号、会话和序号用于工程上的旧包隔离，不是加密认证；备份域完全失电后的代号唯一性、多车共存、射频时序、模拟 ADC 噪声、实际停机延迟及 Flash 掉电行为均需台架验证。
