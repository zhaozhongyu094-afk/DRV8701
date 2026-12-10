# 简易启动与配置宏 · 1.8.1-dev

本版默认关闭标定向导。烧录配套车端和手持端固件，两端连接、松开按键并释放摇杆回中后，即可进入遥控驾驶。编码器未标定不阻止开环 PWM 驾驶；未验证的转速继续显示无效。

## 1. 总开关在哪里

两个工程共用 [Shared/project_config.h](../Shared/project_config.h)：

```c
#define APP_SIMPLE_STARTUP 1U
```

| 总宏 | `1U`：默认简易启动 | `0U`：完整标定模式 |
| --- | --- | --- |
| 轮向、摇杆标定向导 | 关闭入口和启动调用 | 恢复原引导 |
| 未标定轮向 | 允许合法的默认或保存映射 | 需要已验证映射才能 ARM |
| 未标定摇杆 | 允许合法的预置或保存参数 | 需要完成实际摇杆标定 |
| 首次连接 | 有效新鲜中位后自动申请一次 ARM | 长按手持 K1 手动 ARM |
| 编码器没有有效标定 | 可驾驶，显示 `--RPM` | 仍允许只完成轮向标定，RPM 无效 |
| 车端首页 | `QUICK 1/5` | `CAR 1/5` |
| STOP、失联、故障停机 | 保留 | 保留 |

修改总宏后，需要**重新构建并更新两个端的固件**。不要只刷一端，也不要只修改 HEX 文件名。已有有效标定不会因切换模式而被删除；切回完整模式时，已保存的有效标定继续使用，不要求无故重新标定。

## 2. 现在怎么使用

1. 分别烧录仓库中的车端和手持端配套 HEX。初次检查方向时先架空车轮。
2. 两端上电，松开按键，释放摇杆回中；不用进入标定界面，也不用第一次长按 ARM。
3. 连接后，手持端自动发送一次 ARM 请求；车端仍完成现有 `ARM_WAIT` 中位确认。看到车端 `REMOTE`、手持 `ARMED` 后可拨动摇杆。
4. 默认遥控上限为 **30% PWM**，编译期硬上限为 **50%**。在车端 `LIM` 或手持设置 `RC LIMIT` 中调整；保存后下次上电沿用。

“上电可用”指省去首次向导与人工授权。上电时拨杆偏离中位，或没有新鲜 ADC 数据，系统会等待有效回中；不会把缺失样本当成零输入直接驾驶。

每次手持端启动只有一次自动授权机会，包含软件和看门狗复位。手动 ARM、STOP、主动撤权、进入设置、已连接后遥测过期、检测到车端重启或锁定等情况会消耗该机会；同一次手持端启动内，重连或解锁不会再次自动申请驾驶。需要时回中后长按 K1 手动 ARM。若车端本来已处于 STANDBY，重新启动手持端会获得新一次启动机会；该功能没有区分冷上电与热复位。

## 3. 默认轮向在哪里改

车端 [Config/Inc/app_config.h](../DRV8701_F103/Config/Inc/app_config.h)：

```c
#define APP_VEHICLE_LEFT_MOTOR       0U   /* 0 = M1，1 = M2 */
#define APP_VEHICLE_RIGHT_MOTOR      1U
#define APP_VEHICLE_LEFT_POLARITY    1    /* +1 或 -1 */
#define APP_VEHICLE_RIGHT_POLARITY   1
#define APP_VEHICLE_DEFAULT_LIMIT   300U  /* 千分比，300 = 30% */
```

左右轮相反时交换 LEFT/RIGHT_MOTOR；某一轮前进方向相反时改变对应 POLARITY 的符号。两侧不能选择同一电机。这里的正负只是软件映射，实际正转方向仍由接线与安装方向决定。

**有效 Flash 参数优先于编译默认值。** 如果设备以前保存过轮向，修改以上默认宏不会覆盖保存记录。本版不会自动擦除 Flash。要改变已有保存映射，可切回完整模式运行原轮向引导并明确保存；调试时如选择全片擦除，也会同时清除该端其他已保存参数，应先记录需要保留的值。

## 4. 摇杆预置值在哪里改

手持端 [Core/Inc/handset_config.h](../Handheld_F103/Core/Inc/handset_config.h)：

| 宏 | 默认值 | 含义 |
| --- | --- | --- |
| `HANDSET_AXIS0_MIN_ADC` / `CENTER_ADC` / `MAX_ADC` | `0 / 2048 / 4095` | DMA 第 0 路的预置范围和中位 |
| `HANDSET_AXIS1_MIN_ADC` / `CENTER_ADC` / `MAX_ADC` | `0 / 2048 / 4095` | DMA 第 1 路的预置范围和中位 |
| `HANDSET_DEFAULT_DEADBAND` | `40U` | 归一化千分比死区，40 = 4% |
| `HANDSET_THROTTLE_AXIS` | `1U` | 油门使用第 1 路 |
| `HANDSET_STEERING_AXIS` | `0U` | 转向使用第 0 路 |
| `HANDSET_THROTTLE_SIGN` | `1` | 油门方向，可改为 `-1` |
| `HANDSET_STEERING_SIGN` | `1` | 转向方向，可改为 `-1` |

两路编号指现有 ADC DMA 扫描顺序。Flash 中已有合法参数时仍优先使用保存值。若实际中位偏差超过死区，修改对应 CENTER_ADC 预置，或临时切回完整模式做一次摇杆标定再保存。硬件 ADC 的自校准和采样有效性检查继续执行，这与本次关闭的用户标定向导是两件事。

## 5. 还有哪些细分宏

一般只改总宏即可。以下宏位于同一共享头文件，可在编译时单独覆盖：

| 宏 | 跟随总宏 `1U` 时 | 跟随总宏 `0U` 时 | 功能 |
| --- | --- | --- | --- |
| `APP_ENABLE_CALIBRATION_WIZARD` | `0` | `1` | 标定入口和向导是否可启动 |
| `APP_REQUIRE_WHEEL_CALIBRATION` | `0` | `1` | 轮向已验证是否为驾驶前提 |
| `APP_REQUIRE_STICK_CALIBRATION` | `0` | `1` | 摇杆已标定是否为输入可用前提 |
| `APP_AUTO_ARM_ON_POWERUP` | `1` | `0` | 每次手持启动的初次连接自动 ARM |

例如只想免标定、保留手动 K1 授权，可以保留总宏为 `1U`，单独把 `APP_AUTO_ARM_ON_POWERUP` 改为 `0U`。本次完整构建回归覆盖总宏的两种标准组合；没有宣称遍历所有自定义细分组合。

## 6. 界面和数据

- 车端 MOTOR 页只保留 `ENC INFO`。可查看通道、原始计数与 CPR；缺少有效编码器标定时显示 `ENC N/A`、`--RPM`，不伪造转速。
- 车端设置为 `CONTROL LIMIT / ENC INFO / SAVE / UNLOCK / SYSTEM`。
- 手持端设置保留死区、响应、遥控限额、链路、保存、恢复默认，不出现用户摇杆标定入口。
- 标定状态位仍表示真实结果。简易模式不会把 `wheel_verified` 或 `cal_valid` 强行改成已完成。
- K4、手持长按 K2、失联归零、故障停机、看门狗和 PWM 限幅继续生效。STOP 后按原操作明确解锁、回中，再长按 K1。

代码构建产物内的配置解析结果保存在 `build/<target>/build_report.json` 的 `project_switches` 字段，可用于核对烧录文件究竟使用哪一种模式。实际源码测试与配套 ARM ELF 联调结果见 [验证报告](validation/README.md)。
