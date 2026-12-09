# DRV8701 双轮遥控小车

本仓库包含相互配套的两个 STM32F103C8 Keil µVision 5 工程。使用 Arm Compiler 5.06 update 7，打开对应的 `.uvprojx` 后按 F7 编译。

| 板卡 | 工程 | 固件 | 操作说明 |
| --- | --- | --- | --- |
| 车载 DRV8701 电驱板 v1.6.0 | [DRV8701_F103.uvprojx](DRV8701_F103/DRV8701_F103.uvprojx) | [DRV8701_F103.hex](DRV8701_F103/Objects/DRV8701_F103.hex) | [面板与故障说明](DRV8701_F103/面板与故障说明.md) |
| 双摇杆手持遥控器，映射回显版 | [Handheld_F103.uvprojx](Handheld_F103/Handheld_F103.uvprojx) | [Handheld_F103.hex](Handheld_F103/Objects/Handheld_F103.hex) | [手持端使用说明](Handheld_F103/使用说明.md) |

车端的 [app_config.h](DRV8701_F103/Config/Inc/app_config.h) 集中设置油门轴、转向轴、左右轮接口和正反向。手持端通过 NRF24L01 发送摇杆档位，接收车况并回显车端配置的映射。
