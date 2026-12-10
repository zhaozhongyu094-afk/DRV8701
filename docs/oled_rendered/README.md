# 车端真实渲染图：128×64（1.8.1-dev）

本目录将默认简易模式与完整标定模式分开列出。全部来自 `tests/run_ui_tests.py` 对实际 `panel.c / ui.c / ssd1306.c` 的渲染，使用受控示例数值，不是屏幕实拍。PNG 均为原生 **128×64、1-bit 单色图**，没有比例拉伸或抗锯齿；简易模式图片直接复制自已有测试输出，没有重画。

| 模式 | 测试构建开关 | 首页与入口 | 图片位置 |
| --- | --- | --- | --- |
| 默认简易模式 | `APP_SIMPLE_STARTUP=1` | `QUICK 1/5`；MOTOR 仅 `ENC INFO`，无标定向导入口 | `simple/`，18 张 |
| 完整标定模式 | `APP_SIMPLE_STARTUP=0` | `CAR 1/5`；保留 `WHEEL CAL` 与全部引导步骤 | 本目录原 33 张 |

两种模式的按键职责不变。简易模式未标定速度显示 `ENC N/A` / `--RPM`，仍可查看计数与 CPR、编辑遥控上限、保存和明确解锁；是否允许驾驶由当前配置、回中及安全状态共同决定，未标定本身不再一律阻止简易模式驾驶。完整模式保留校准门槛。

各图逐张列出，点击文件名可打开原图。操作详见[车端面板与故障说明](../../DRV8701_F103/面板与故障说明.md)。此前的设计图另见 [58 张参考图](../oled_reference/README.md)，不能将设计参考当作当前默认模式的入口说明。

## 默认简易模式：18 张

这些图片位于独立的 `simple/` 子目录。运行态、待命态、锁定态与未标定态均有单独样例。

### S01 · QUICK 首页：运行样例

![QUICK 首页：运行样例](./simple/car.png)

[car.png](./simple/car.png)

### S02 · QUICK 首页：反转与微小输出

![QUICK 首页：反转与微小输出](./simple/car_reverse.png)

[car_reverse.png](./simple/car_reverse.png)

### S03 · QUICK 首页：待命

![QUICK 首页：待命](./simple/quick_standby.png)

[quick_standby.png](./simple/quick_standby.png)

### S04 · QUICK 首页：停机锁定

![QUICK 首页：停机锁定](./simple/quick_locked.png)

[quick_locked.png](./simple/quick_locked.png)

### S05 · 双轮 PWM 与有效 RPM

![双轮 PWM 与有效 RPM](./simple/motor.png)

[motor.png](./simple/motor.png)

### S06 · 未标定转速：ENC N/A

![未标定转速：ENC N/A](./simple/motor_uncalibrated.png)

[motor_uncalibrated.png](./simple/motor_uncalibrated.png)

### S07 · 简易 MOTOR：只读 ENC INFO 入口

![简易 MOTOR：只读 ENC INFO 入口](./simple/quick_motor_uncalibrated.png)

[quick_motor_uncalibrated.png](./simple/quick_motor_uncalibrated.png)

### S08 · 已有效的编码器信息

![已有效的编码器信息](./simple/encoders.png)

[encoders.png](./simple/encoders.png)

### S09 · 未标定编码器：CPR 0 / --RPM

![未标定编码器：CPR 0 / --RPM](./simple/quick_encoders_uncalibrated.png)

[quick_encoders_uncalibrated.png](./simple/quick_encoders_uncalibrated.png)

### S10 · 实际 PWM 历史

![实际 PWM 历史](./simple/pwm.png)

[pwm.png](./simple/pwm.png)

### S11 · 三路电源与换算有效性

![三路电源与换算有效性](./simple/power.png)

[power.png](./simple/power.png)

### S12 · 链路、清故障及解锁入口

![链路、清故障及解锁入口](./simple/link.png)

[link.png](./simple/link.png)

### S13 · 简易设置首页

![简易设置首页](./simple/settings.png)

[settings.png](./simple/settings.png)

### S14 · 限幅、只读信息、保存与解锁

![限幅、只读信息、保存与解锁](./simple/quick_settings.png)

[quick_settings.png](./simple/quick_settings.png)

### S15 · 设置滚动至 SYSTEM

![设置滚动至 SYSTEM](./simple/quick_settings_system.png)

[quick_settings_system.png](./simple/quick_settings_system.png)

### S16 · 遥控最大 PWM 草稿

![遥控最大 PWM 草稿](./simple/limit_draft.png)

[limit_draft.png](./simple/limit_draft.png)

### S17 · 版本、参数与锁定信息

![版本、参数与锁定信息](./simple/quick_system.png)

[quick_system.png](./simple/quick_system.png)

### S18 · 明确长按解锁确认

![明确长按解锁确认](./simple/quick_unlock.png)

[quick_unlock.png](./simple/quick_unlock.png)

## 完整标定模式：原 33 张

以下保留原有文件及编号，仅用于 `APP_SIMPLE_STARTUP=0` 的完整标定模式。`WHEEL CAL`、`ENC CAL` 和各个 `cal_*` 页面不会出现在默认简易模式中。

### C01 · car

![car](./car.png)

[car.png](./car.png)

### C02 · car_reverse

![car_reverse](./car_reverse.png)

[car_reverse.png](./car_reverse.png)

### C03 · motor

![motor](./motor.png)

[motor.png](./motor.png)

### C04 · motor_uncalibrated

![motor_uncalibrated](./motor_uncalibrated.png)

[motor_uncalibrated.png](./motor_uncalibrated.png)

### C05 · pwm

![pwm](./pwm.png)

[pwm.png](./pwm.png)

### C06 · power

![power](./power.png)

[power.png](./power.png)

### C07 · link

![link](./link.png)

[link.png](./link.png)

### C08 · settings

![settings](./settings.png)

[settings.png](./settings.png)

### C09 · limit_draft

![limit_draft](./limit_draft.png)

[limit_draft.png](./limit_draft.png)

### C10 · encoders

![encoders](./encoders.png)

[encoders.png](./encoders.png)

### C11 · cal_01_safe

![cal_01_safe](./cal_01_safe.png)

[cal_01_safe.png](./cal_01_safe.png)

### C12 · cal_02_left_ready

![cal_02_left_ready](./cal_02_left_ready.png)

[cal_02_left_ready.png](./cal_02_left_ready.png)

### C13 · cal_03_left_pulse

![cal_03_left_pulse](./cal_03_left_pulse.png)

[cal_03_left_pulse.png](./cal_03_left_pulse.png)

### C14 · cal_04_left_settle

![cal_04_left_settle](./cal_04_left_settle.png)

[cal_04_left_settle.png](./cal_04_left_settle.png)

### C15 · cal_05_left_which

![cal_05_left_which](./cal_05_left_which.png)

[cal_05_left_which.png](./cal_05_left_which.png)

### C16 · cal_06_left_direction

![cal_06_left_direction](./cal_06_left_direction.png)

[cal_06_left_direction.png](./cal_06_left_direction.png)

### C17 · cal_07_right_ready

![cal_07_right_ready](./cal_07_right_ready.png)

[cal_07_right_ready.png](./cal_07_right_ready.png)

### C18 · cal_08_right_pulse

![cal_08_right_pulse](./cal_08_right_pulse.png)

[cal_08_right_pulse.png](./cal_08_right_pulse.png)

### C19 · cal_09_right_settle

![cal_09_right_settle](./cal_09_right_settle.png)

[cal_09_right_settle.png](./cal_09_right_settle.png)

### C20 · cal_10_right_which

![cal_10_right_which](./cal_10_right_which.png)

[cal_10_right_which.png](./cal_10_right_which.png)

### C21 · cal_11_right_direction

![cal_11_right_direction](./cal_11_right_direction.png)

[cal_11_right_direction.png](./cal_11_right_direction.png)

### C22 · cal_12_review_map

![cal_12_review_map](./cal_12_review_map.png)

[cal_12_review_map.png](./cal_12_review_map.png)

### C23 · cal_13_enc_left_ready

![cal_13_enc_left_ready](./cal_13_enc_left_ready.png)

[cal_13_enc_left_ready.png](./cal_13_enc_left_ready.png)

### C24 · cal_14_enc_left_record

![cal_14_enc_left_record](./cal_14_enc_left_record.png)

[cal_14_enc_left_record.png](./cal_14_enc_left_record.png)

### C25 · cal_15_enc_left_result

![cal_15_enc_left_result](./cal_15_enc_left_result.png)

[cal_15_enc_left_result.png](./cal_15_enc_left_result.png)

### C26 · cal_16_enc_right_ready

![cal_16_enc_right_ready](./cal_16_enc_right_ready.png)

[cal_16_enc_right_ready.png](./cal_16_enc_right_ready.png)

### C27 · cal_17_enc_right_record

![cal_17_enc_right_record](./cal_17_enc_right_record.png)

[cal_17_enc_right_record.png](./cal_17_enc_right_record.png)

### C28 · cal_18_enc_right_result

![cal_18_enc_right_result](./cal_18_enc_right_result.png)

[cal_18_enc_right_result.png](./cal_18_enc_right_result.png)

### C29 · cal_19_review_all

![cal_19_review_all](./cal_19_review_all.png)

[cal_19_review_all.png](./cal_19_review_all.png)

### C30 · cal_20_save

![cal_20_save](./cal_20_save.png)

[cal_20_save.png](./cal_20_save.png)

### C31 · cal_21_done

![cal_21_done](./cal_21_done.png)

[cal_21_done.png](./cal_21_done.png)

### C32 · cal_22_check

![cal_22_check](./cal_22_check.png)

[cal_22_check.png](./cal_22_check.png)

### C33 · cal_23_abort

![cal_23_abort](./cal_23_abort.png)

[cal_23_abort.png](./cal_23_abort.png)
