> 本文记录 1.8.x 的历史问题。当前驾驶与失联恢复行为见 [1.9 实施记录](IMPLEMENTATION.md)。

# STATE 回包中断修复 · 1.8.3-dev

本次基于 `c88b81ef74b714d707ca20f589f0ac357ffa8e90`（1.8.2-dev），继续检查用户提供的 STATE 超时截图。此前 ARM 请求重发修复保留，本轮处理实际无线驱动和反向回包调度。

## 截图能够确认什么

| 变量 | 截图数值 | 解释 |
| --- | ---: | --- |
| `now` | 2649 ms | 本次任务开始时取得的时间快照 |
| `uwTick` | 2650 ms | 调用 `Fresh()` 时系统时钟可能已推进 |
| `last_task` | 2649 ms | 这组数值没有显示 100 ms 的前台间隔 |
| `car.received[0]` | 2399 ms | 最近一次接受的 STATE 接收时间 |
| `stick.age_ms` | 9 ms | 摇杆样本仍在 75 ms 有效期内 |

`Fresh()` 使用实时 `HAL_GetTick()`，因此 `2650 - 2399 = 251 ms`，超过 STATE 的 250 ms 上限。在已取得候选会话的 ARM_WAIT 或 ARMED 下，这会触发 STOP。任务开始时的 `now - car.received[0] = 250 ms` 与此不矛盾。

这说明了停机分支，单张截图不能确定无线包在何处丢失，也不能区分所有硬件和调试暂停影响。本版保持 `CP_STATE_AGE_MS=250U`，没有通过扩大该值掩盖回包中断。

## 已复现的实际驱动错误

车端发送遥测前，会把 `TX_ADDR` 和 `RX_ADDR_P0` 从控制地址尾字节 `A1` 改为遥测地址尾字节 `B2`。旧代码在载荷 SPI 写入失败时只调用 `Nrf24_EnterReceive()`，该函数只恢复 CONFIG/CE，没有把接收地址改回 A1。此时发送 Busy 还没置位，后续 `Nrf24_Service()` 直接退出，也无法补做地址恢复。

在旧 ARM ELF 中执行真实 `Nrf24_Init/SendTelemetry/Service/Busy`，只用寄存器替身替代 SPI 和 GPIO，并注入一次载荷写入 HAL_TIMEOUT，观察到：

1. 初始化后 `RX_ADDR_P0 = D7 52 43 32 A1`。
2. 发送失败后返回 HAL_ERROR，Busy 为 0，但 `RX_ADDR_P0 = D7 52 43 32 B2`，CONFIG 仍表示 PRX。
3. 继续推进时间并调用真实 Service 后，接收地址仍为 B2。

因此一次 SPI 错误可以让模块处于接收模式，却监听错误地址，随后收不到上行命令，STATE 也不再更新。这是代码路径的确定错误；是否为用户板卡这一次中断的直接原因，仍需实物记录确认。

### SPI 的毫秒边界

旧驱动的 SPI 超时为 1 ms。本仓库 STM32 HAL 在发送/接收循环内检查 `HAL_GetTick() - tickstart >= Timeout`。正常事务只要跨过一个 SysTick 边界，计数差就可能为 1，并返回 HAL_TIMEOUT，即使实际耗时远小于 1 ms。

新增测试直接执行 ELF 中的 `HAL_SPI_TransmitReceive()`，不替换该 HAL 函数。SPI 状态寄存器固定为 TXE/RXNE 就绪、BSY 为 0，收发一个 `0x5A` 字节，只改变 `HAL_GetTick()` 的返回序列：

| 超时参数 | tick 序列 | 真实 HAL 返回 | 字节 / 剩余计数 |
| --- | --- | --- | --- |
| 1 ms | 100 → 100 | HAL_OK | 收到 0x5A，收发计数均为 0 |
| 1 ms | 100 → 101 | HAL_TIMEOUT | 收到 0x5A，收发计数均为 0 |
| 2 ms | 100 → 101 | HAL_OK | 收到 0x5A，收发计数均为 0 |

这证明了该 HAL 路径在单 tick 跨越下的误报条件，没有测量实板 SPI 的实际耗时，也不表示所有故障都能在 2 ms 内恢复。

新驱动将一条寄存器或载荷命令合为一次 SPI 事务，使用 2 ms 有界超时并检查返回结果。发送配置、载荷装入、发送完成、MAX_RT 和发送期限结束都使用一致的恢复过程：清理发送状态，恢复 A1 地址，再进入 PRX。若恢复本身失败，保持接收未就绪，不以错误地址继续工作，后续服务重试恢复。

## 反向回包的切换窗口

车端接收到 payload，并不意味着对端已经收到硬件 ACK、恢复遥测接收地址并进入 PRX。Nordic 的资料区分 RX_DR 与 TX_DS，官方支持也要求反向发送前给 ACK 留出时间。依据见 [Nordic 官方说明](https://devzone.nordicsemi.com/f/nordic-q-a/37054/irq-not-triggered-even-though-the-emission-status-seems-ok?pifragment-684=2)。

本版车端先保存待发回包，通过每轮前台的 `Communication_Poll()` 非阻塞等待：

- 接收处理结束后至少等待 2 个毫秒刻度再切 PTX；以毫秒计时，其实际等待下限约为 1 ms。
- 待发回包只保留 10 ms，避免前台延误后发送过旧的快照。
- 本地发送接口返回 BUSY/ERROR 时，在当前短窗口内继续处理。
- STOP 仍立即执行控制撤权，只有回包延后；STOP 结果优先于普通遥测。对端启动改变时清除旧待发内容。
- 10 ms 接收任务开始时只收尾既有发送，先处理 RX FIFO 中的新请求，再由前台服务发待发回包，避免旧回包抢占已到达的 STOP。
- 没有请求时，不产生周期性主动回包。

普通驾驶回包保持 WHEELS→STATE→POWER→STATE 的轮转。25 ms 上行周期下，正常 STATE 约每 50 ms 一次。时序回归覆盖特定相位下的反向接收窗口，不能等同于电气和射频实测。

## 遥控端显示调度

旧代码只限制发送中的 OLED 数据传输，没有限制整个 `Dashboard_Draw()`。它可能在新一笔 PTX 启动后立即绘制整帧，延后下一次 `ServiceTx()` 恢复遥测地址和 PRX 的时刻。

本版整帧绘制也检查无线 Busy。发送完成处理优先，恢复接收后再绘图、逐页发送 OLED。绘制内容、按键功能和 128×64 像素布局不变。

## 验证方式

- `remote_menu_test.c`：执行真实 Menu，验证 PTX 时不开始整帧绘制或 OLED 传输，完成或失败返回后继续刷新，STOP 仍先处理。
- `run_radio_driver_tests.py`：执行真实车端驱动 ARM 指令，模拟 SPI 寄存器、CE/CSN 和错误，覆盖接收地址恢复及失效路径。
- `run_paired_firmware_tests.py`：保留配套 ELF 的驾驶、授权和停机回归，增加受控回切窗口及待发队列检查。模型明确假设对端在上行交付后 3 ms 恢复 PRX，每次反向发送有 4 个尝试起点、间隔 415 μs、包长 165 μs；只要有一个起点落在恢复之后即可交付。覆盖车端 10 ms 任务的十种整数毫秒相位，并检查窗口条件下 STOP 首包丢失后的确认。该模型未实现完整自动 ACK 状态机或真实 CPU/SPI 时序，不能当作实物射频保证。
- 完整验证入口新增 `radio_elf` 阶段。宏 0/1 的结果、源输入清单与 HEX 校验值见 [验证报告](validation/README.md)。

本次没有实物烧录、示波器或逻辑分析仪测量，也没有执行 Keil 编译。新固件仍默认免用户标定、首次连接回中后自动准备驾驶；两端应配套更新。
