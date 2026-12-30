# EPS 慢速回零持续顶住限位的排查记录

审查对象为 12 月 29 日工作区 `f299a19` 加 14 个已修改的源码及链接文件，以及 [app/1.txt](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt>) 的 108 帧记录。以下编号使用日志第一列的帧号。ADC 仅接舵机支路，舵机按开环控制。

**结论**　最近一次失败已经进入限位后的停稳检查。优先排查第一次停车指令是否及时到达驱动、驱动是否执行，以及转速反馈能否正常读回。当前代码在这三个环节都缺少能直接区分原因的记录。机械持续顶住时应先使用设备的硬件急停或安全断能措施，切勿靠重复发清故障命令尝试脱困。

## 1. 日志能证明什么

| 帧号 | 解码 | 现场含义 |
|---|---|---|
| [15–17](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L16>) | 完成 10 点标定，随后自检中止，`89 10 05 0A 03 01 04 00` | 最终回程没有确认停稳。此路径先发 600 RPM 位置回程，必要时再用慢速回零 |
| [18–22](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L19>) | `0x05` 清故障后重新自检，`89 13 05 0A 03 01 05 00` | 此次通过停稳及限位复查，发出清零后未能确认坐标在 ±50 脉冲内。读超时和读到超差值都可能产生这个错误 |
| [23–26](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L24>) | 再次清故障后 `88 15 03 02 00 02` | 自检成功，读取已保存的数据 |
| [91–92](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L92>) | `89 34 05 01 03 03 0C B6`，`84 00 03 06 08 09` | 固件报告舵机支路 3,254 mA，触发 L3。已完成 8 个工位，当前工位为 9。无法据此推断步进电流 |
| [93–97](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L94>) | 清故障后启动自检，约 17.39 秒后中止，`89 37 05 0A 03 01 04 00` | 这次走开机自检的慢速回零逻辑。程序已经识别限位并调用停车函数，未确认停稳 |
| [98–101](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L99>) | 又一次清故障后自检成功 | 说明故障有间歇性，仍需查停车过程 |

[can_app.c 第 1690 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1690>) 的 `0x88` 中止事件对回零失败统一填 `04 01`。具体原因看 [第 864–892 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L864>) 打包的 `0x89`，并对照 [motor.h 第 183 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.h#L183>)。这里的 `0x0400` 和 `0x0500` 高字节分别为原因 4、5。停稳失败发生在保护位读取之前，低字节 00 不能用来判断驱动没有故障。[协议文档第 362 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/CANv3.txt#L362>) 把 0x0A 的参数写成位置毫米，建议明确区分回零原因与普通运动位置，避免主机把这些值显示为 1024 或 1280 mm。

## 2. 持续顶住时最值得检查的代码

1. **限位触发到首次停车存在延时。** [motor.c 第 390–407 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L390>) 先发 `F6` 速度指令，等待 PB4 连续 10 轮低电平才跳出循环。其间有通信服务和阻塞读数。低电平只短暂出现时，计数归零。建议首次有效沿即锁存停车请求，由有明确时限的路径停车，停稳后再消抖并确认零点有效。
2. **首次停车没有执行确认。** [motor.c 第 491–494 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L491>) 仅调用一次 `motor_stop()`，等待后进入停稳检查。[第 64 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L64>) 组出的 `01 FE 98 00 6B` 符合手册。[uart.c 第 61 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/uart.c#L61>) 逐字节入队忽略失败，入队也不能证明驱动收到。下一次 [motor_query 第 727 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L727>) 会先清接收缓冲，已到的停车应答可能被丢掉。
3. **停车失败的处理过慢，判定还可能相互矛盾。** [motor.c 第 250–271 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L250>) 最多循环 10 次，失败后才补发停车。读到非零转速时，程序仍允许 `0x32` 输入脉冲不变给停稳计数加一。超时或有运动时没有清空计数。建议有效的非零转速立即否决停稳，要求连续有效静止证据，区分通信超时和仍在转动。对反馈不可靠或停车未确认设置短时限并进入硬件允许的安全停机状态。停止和失能共用串口时，串口故障可能同时影响两者。
4. **触限后可能再次往同方向走。** [motor.c 第 274–280 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L274>) 复查限位若已释放，会记作超时。[第 545–549 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L545>) 因此允许自动重试。另有 [第 456–469 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/motor.c#L456>) 无位移自动重发。模拟能复现重新发 `F6`，但日志没有证明这次现场发生了重发。尤其是最后一次 `NOSTOP` 本身不会走这个内部重试分支。
5. **快速回程另有缺口。** [can_app.c 第 457–510 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L457>) 在位置回程结束前不检查 PB4，阻塞期间的 `can_idle()` 也不执行主循环的限位任务。若到位后刚好读到限位有效，就直接返回成功。建议所有向零点方向的动作都使用同一条独立的限位停车路径，靠近限位前受控减速，触限后统一校验。

对于持续顶住的现象，优先核对首次 `FE` 和后续速度、位置。若驱动已收到停车命令且速度为零，仍可能在机械阻挡下保持扭矩。要结合轴的实际位移、驱动使能和堵转状态判断，不宜单凭声音或一个速度读数认定已安全停车。

## 3. 一次抓取能区分哪些原因

建议在安全隔离负载、具备独立急停的条件下采集，使用提前触发的限位信号，不要再用撞机械止挡的方式复现。同步录制 **PB4 限位、PA04 步进 TX、PA03 步进 RX**，设置 115200、8N1，PB4 下降沿触发，保留触发前后数据。引脚见 [main.c 第 126–134 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/main.c#L126>)。

| 观察结果 | 下一步 |
|---|---|
| 机械开关动作，PB4 没持续拉低 | 查开关行程、接线、公共地、输入电平和短脉冲 |
| PB4 已拉低，TX 迟迟没有完整 `01 FE 98 00 6B` | 核查采样周期、阻塞代码、发送队列及 USART1 中断 |
| TX 有停车帧，驱动开启确认后 RX 返回 `01 FE E2 6B` 或 `01 FE EE 6B` | 分别核对执行条件或帧格式。若无应答，先检查驱动 Response 配置和接收链路 |
| RX 收到 `01 FE 02 6B` | 说明驱动接受了命令。继续检查 `0x35` 转速、`0x36` 实时位置、`0x3A` 使能与堵转位。确认有没有新的负向 `F6` 或 `FD` |
| 速度仍非零且实际位置变化 | 停车未生效或又收到运动命令，优先独立停机 |
| 转速为零、实际位置不变但仍用力 | 核对驱动堵转和保持扭矩，排查撞块与限位的机械余量 |
| 停车后速度及位置应答都消失 | 记录 UART 过载、帧错、校验错和查询超时次数，区分驱动不回和 MCU 没收到 |

[驱动手册第 3034 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/3.%20说明书/ZDT_X42S第二代闭环步进电机用户手册V1.0.4_260401.txt#L3034>) 给出停车格式。[第 1081–1096 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/3.%20说明书/ZDT_X42S第二代闭环步进电机用户手册V1.0.4_260401.txt#L1081>) 说明控制应答依赖 Response 配置。`0x32` 为输入脉冲，`0x36` 是实时位置，换算必须按实际驱动固件确认。

## 4. PC 模拟结果与现场时间核对

在临时目录重编译了当前 `can_app.c`、`motor.c`、`lc.c`、`can_proto_v3.c`，替换 GPIO、时钟、串口和 Flash 的硬件接口。以下为注入条件下的软件结果，模拟将 `DDL_DelayMS(1)` 计作 1 ms，不能据此给实机停车距离定值。

| 注入条件 | 当前程序的结果 |
|---|---|
| 持续触限，停车和回读正常 | 通过，第一条停车指令在第一次有效采样后约 9 个模拟毫秒发出 |
| 第一条停车命令未生效，转速仍 10 RPM，脉冲继续变化 | 报 `0x0400`，第二次停车比第一次晚 220 个模拟毫秒 |
| 已停车，但之后转速和脉冲应答全部丢失 | 同样报 `0x0400`，第二次停车晚 1450 个模拟毫秒 |
| 已停稳，清零后读数始终为 100 脉冲 | 两次清零后报 `0x0500` |
| 速度应答一直为 10 RPM，输入脉冲不变，之后清零读回 0 | 竟然返回回零成功。有效的非零转速必须阻止清零 |
| 限位低 35 个模拟毫秒，复查时释放，再次寻零后重新有效 | 发出两次负方向 `F6` |
| 600 RPM 位置回程，模拟限位在开始后 50 ms 有效，坐标到 900 ms 后才到零 | 整段仅查询一次 PB4，首次检查在 910 ms，期间没有发出停车命令 |

**时序异常值得实测。** [DDL_DelayMS](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/driver/src/hc32_ll_utility.c#L148>) 使用近似空循环。日志中多条已知延时链都显示约 2.7 倍的耗时。下表只比较设备接收记录方向一致的相邻帧，避免把上位机发送和接收时间列混加。

| 记录 | 代码中的主要延时 | 日志间隔 |
|---|---:|---:|
| 帧 2 到 3，开始标定到首轮扫描 | 100 ms 加位置查询 | 269.625 ms |
| 帧 4 到 5 等 9 组，扫描结束后恢复串口 | 171 ms 加队列排空和查询 | 461.874–462.296 ms |
| 帧 19 到 20、24 到 25、94 到 95、99 到 100，清故障应答到自检启动 | 250 + 171 ms 加通信 | 1127.889–1127.917 ms |

据此推测代码中按循环次数实现的“10 ms 消抖”“2 秒未动”和“210 秒总超时”均可能明显偏长。需要用板上定时器或示波器核对。建议按真实经过时间判断超时，同时消除长时间阻塞和限位检测死区。

## 5. 同一版本的其他问题

### 优先处理的两条联锁问题，均已模拟复现

- **清故障时再次过流仍使能步进。** [can_app.c 第 1201–1210 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1201>) 先报清故障成功，忽略舵机回中失败并继续串口恢复。[第 258–264 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L258>) 会清保护并使能，[第 1682 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1682>) 自检还会再使能。注入新的 L3 后实际观测到重新使能指令。应立即退出恢复流程，在每个使能点复查停止与 L3。
- **回零失败后还可能按旧坐标运动。** [can_app.c 第 1112–1120 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1112>) 处理 `0x09` 时先回中后设置 HOMING。模拟在回中期间提交第 50 工位任务，收到接受应答，随后回零失败且零点无效。[第 1836–1849 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1836>) 仍出队并下发位置运动。应在回中前标记回零状态，任务出队前再次检查零点有效性，给失效任务补回中止应答。

### 建议一并整改

- [uart.c 第 185–193 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/uart.c#L185>) 只绑定 USART1 的 RI、TI，错误中断 EI 未单独启用。接收错误函数只读 SR/RDR。应核对 [共享中断派发](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/driver/src/hc32f460_ll_interrupts_share.c#L826>)，按 [芯片库清错误接口](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/driver/src/hc32_ll_usart.c#L1022>) 处理错误标志并统计。日志没有直接记录 UART 错误，不能据此确认硬件串口故障。
- [lc.c 第 1148 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/lc.c#L1148>) 把轮间慢速回零失败折成扫描超时，可能使 [重标定失败处理](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1256>) 或 [主动校准失败处理](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_app.c#L1433>) 保留旧零点。应保留回零失败原因，禁止用未验证的坐标发回程指令。
- [check.c 第 139–161 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/check.c#L139>) 按函数调用计数，采样间隔不固定。跨过未采样区间或采样失败时也会保留先前的超流计数。建议用定时采样，记录舵机动作阶段和触发前后的 ADC 数据。开机首次回中 [main.c 第 241 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/main.c#L241>) 也应覆盖。
- [帧 85–89](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/app/1.txt#L86>) 连续出现三个相同首帧，按当前代码模拟这组数据仍能拼出 1–9 和 32。若换成重复一次首帧且丢掉中间帧，在超时内接上尾帧，可错误接受 1、2、3、4、10、1、2、3、4、32。协议缺少分片索引，当前 [组包超时](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_proto_v3.c#L135>) 又依赖全局最后接收时刻。建议增加分片序号或整包校验，记录各帧入队时间。
- 日志帧 29–33、55–59、80–84 的第一凸点分别为 139.9、140.5、142.8 mm。最后一次相对初次偏移 2.9 mm，其余 9 点均偏移 0.7–0.8 mm。建议复查首点重复性，不能仅据此判定皮带打滑。[lc.c 第 1191–1204 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/lc.c#L1191>) 在扫描结果未提交时就上报，之后又发送一次，[补偿更新号](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can_proto_v3.c#L256>) 按发送次数递增。帧 52–53 和 60–61 的同一组补偿分别标了 2、3 两个更新号。
- [can.h 第 22–31 行](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/can.h#L22>) 目前为 20 分钟自动校准、心跳超时关闭。正式参数需单独配置。每次成功校准都会擦写 [同一 Flash 扇区](<D:/Agongsi/stepper%20motor%20cc/EPS/Eclipse/source/lc.c#L761>)，应评估写入频率及掉电后的恢复方式。

## 6. 本次验证覆盖范围

- ARM Debug 重新编译并链接 27 个目标文件，Flash 92,996 B，RAM 5,352 B。重编译的代码和数据段与本地 `build/Debug/EPS.elf` 相同。仍存在未使用函数、newlib 桩函数和段权限警告。未读取板上固件。
- 既有 35 项协议测试通过。针对上版的模拟复查中，反向误判到位、迟到的 `0x32` 被当成 `0x9F`、失联后整段相对位移重发、保持阶段停止后继续回中、旧任务恢复、40 秒看门狗覆盖回零成功和 ADC 超时回绕均未再复现。
- 未改工程，未烧录，也没有在机构上做撞限位测试。最终验收应以隔离负载下的同步波形和实测停车距离为准。
