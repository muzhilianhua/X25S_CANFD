# 串口命令、遥测与保护机制参考

上手流程见 [README](../README.md)，历次问题见 [TROUBLESHOOTING.md](TROUBLESHOOTING.md)。

单位约定：除注明"输出端"的量外，均为转子侧协议单位。360 协议度 = 2097152 刻度，速度分辨率 0.1 rpm；输出轴 ≈ 协议值 ÷ 50。相对角度以**本次 `arm` 时记录的位置**为起点，不改变电机原点。

## 1. 串口命令

ASCII 行协议，115200，回车结束一行。命令前可加 `#<1–8 位字母数字> `，固件对该命令回一行 `ACK,<id>,OK|ERR,<消息>`；不加时只打印消息正文。除 `hb` 外，每条命令回显 `CMD,<接收毫秒>,<原文>`。字符 `!` 出现在任何位置都立即停机。

### 调试命令

| 命令 | 作用 |
|---|---|
| `help` | 打印命令列表 |
| `status` | 打印一组 `STAT` + 两行 `FB` |
| `stream on\|off` | 每 100 ms 打印一次 `status` 的内容 |
| `feedback` | 只打印两行 `FB` |
| `diag` | CAN 控制器初始化、寄存器与错误计数 |
| `info` | 固件、型号、节点信息 |
| `trace on\|off` | 逐帧记录每次测试（到停机确认后 500 ms） |
| `mode mit\|pos\|speed` | 停止并切换模式，等待 `IDLE` |
| `arm` | 停止 → 载入中性目标 → 请求运行，等待 `ARMED`；10 s 内未开始测试会自动停止 |
| `mit <deg> <rpm> <Kp> <Kd> <ff_A> <ms>` | MIT 单次测试，前馈单位是**电流 A** |
| `pos <deg> <rpm字段> <ms>` | 位置单次测试；速度字段实测不限速 |
| `speed <rpm> <ms>` | 速度单次测试，按 `lim.spd_ramp` 爬升 |
| `demo` | 当前模式下的默认短测试 |
| `stop` / `!` | 请求停机 |
| `clear` | 停机已确认、驱动无故障时清除本机故障锁存 |

单次测试 100–3000 ms，结束自动停止，不能重发延长。

### 上位机协议

| 命令 | 作用 |
|---|---|
| `tlm 0\|50\|100` | 按 0（关）/ 50 / 100 Hz 输出 `TLM` |
| `hb` | 心跳，不回显。样例运行时至少每 `live.host_ms`（500 ms）一次，上位机每 200 ms 发 |
| `param list` | 逐行 `PARAM`，以 `PARAM_END,<数量>,<来源>` 结尾 |
| `param get <名>` / `set <名> <值>` | 读 / 写一项；运行中锁定 |
| `param save` / `reset` | 存入 NVS / 恢复默认，仅 IDLE/FAULT |
| `app servo\|torque\|admit start` | 启动样例，需 ARMED 且模式为 mit |
| `app set goal\|tau\|x0 <值>` | 输出端设定值：度 / N·m / 度 |
| `app stop` | 停止样例并停机 |

## 2. 输出行

### TLM（`tlm 50|100`，全为整数）

```
TLM,seq,ms,stage,run,app,p,v10,i_mA,pdes,vdes10,ipred_mA,tau_mNm,flags,anchor,drops
```

| 字段 | 含义 |
|---|---|
| `seq` | 序号；被丢弃的行也占序号，跳号即丢行 |
| `ms` | 生成时刻（板上毫秒） |
| `stage` | 0 IDLE、1 WAIT_STOP、2 WAIT_SEED、3 WAIT_RUN、4 ARMED、5 STOPPING、6 FAULT |
| `run` | 0 无、1 单次测试、2 连续样例 |
| `app` | 0 无、1 servo、2 torque、3 admit |
| `p` | 实测位置（刻度），取回复帧与状态帧中较新者 |
| `v10` / `i_mA` | 实测转速 ×10 / 电流 mA |
| `pdes` / `vdes10` | 当前目标位置（刻度）/ 目标转速 ×10。停机后为中性目标 |
| `ipred_mA` | MIT 预测电流：样例运行时为控制器外推的锯齿峰值预测；MIT 单次测试时按目标与反馈计算；否则 0 |
| `tau_mNm` | 输出端力矩：样例运行时为样例估算，否则为实测电流 × Kt × 减速比 × 效率 |
| `flags` | 见下表 |
| `anchor` | 本次 arm 的起点（刻度），相对位移 = `p − anchor` |
| `drops` | 因串口缓冲剩余不足 2 KiB 丢弃的 TLM 行数（累计） |

| `flags` 位 | 含义 |
|---|---|
| bit0 (1) | FAULT |
| bit1 (2) | 连续样例运行中 |
| bit2 (4) | trace 开启 |
| bit8 (256) | 前馈达到上限被截断 |
| bit9 (512) | 设定值超范围被截断 |
| bit10 (1024) | 到达位置窗口 |
| bit11 (2048) | 样例软限速生效 |
| bit12 (4096) | 预测电流达到预算，目标被拉回 |

### STAT（`status`、`stream on`、阶段变化时）

```
STAT,ms,STAGE,选定模式,fresh,status_seen,age_ms,p_deg,rpm,A,fault,state,mode,type,Vraw,tx,rx,rx_reject,tx_reject,reason,meas_src,log_drop,cause,stop_ok,can_reset
```

| 字段 | 含义 |
|---|---|
| `fresh` | 状态帧与测量都在 150 ms 内；为 0 时禁止使能 |
| `status_seen` | 是否收到过有效状态帧；为 0 时 `state/type/fault` 是初值 |
| `age_ms` | 最近状态帧的年龄 |
| `p_deg` / `rpm` / `A` | 最近测量（来源见 `meas_src`） |
| `fault` / `state` / `mode` / `type` | 驱动器上报的故障字、运行状态、模式、型号码（见第 3 节） |
| `Vraw` | 电压字段原始值；手册公式有误，不换算 |
| `tx` / `tx_reject` | 发送入队成功 / 被拒次数；**入队不等于上了总线** |
| `rx` / `rx_reject` | 解码成功 / 被拒（解码失败或过期）帧数 |
| `reason` | 当前原因；未确认时为 `STOP UNCONFIRMED (<首个原因>): remove motor power`，迟到确认后为 `<首个原因> (stop confirmed late)` |
| `meas_src` | `reply` / `status` / `none` |
| `log_drop` | 串口日志丢弃行数 |
| `cause` | 第一次跳闸原因，不被停机结果覆盖；手动停机未确认时为 `stop request` |
| `stop_ok` | 最近一次停止是否已被 state 3 确认 |
| `can_reset` | CAN 控制器被重新初始化的次数 |

### FB（回复帧、状态帧各一行）

```
FB,ms,reply|status,id=0x705|0x706,seen,seq,fresh,rx_ms,age_ms,p_counts,p_deg,rpm,A,raw
```

- `reply` 是 12 字节回复帧（每收到一帧目标回一帧），`status` 是 20 字节状态帧（20 ms 周期）；ID 随节点号变化。
- `seq` 为该路累计接纳帧数，不随 arm/stop 清零；`rx_ms` 是 CAN 芯片硬件时间戳换算到板上时钟的接收时刻；`fresh` 表示 150 ms 内；`raw` 为原始字节。
- 未收到过时 `seen=0`，其余为 `NA`。停机后回复帧不再更新，保留最后的值且 `age_ms` 增长，不要当作新测量。
- FB 是有界快照，不是完整抓包；要逐帧数据用 `trace`。

### TEST（每次进入 STOPPING）

```
TEST,ms,模式,samples,peak_rpm,peak_A,peak_delta_deg,trip,trip_src,trip_rpm,trip_A,trip_delta_deg,reason
```

`peak_*` 是本次运行所有反馈帧的绝对值最大转速、电流、相对起点位移，`arm` 和新目标会清零；`trip_*` 是**第一帧**触发电流/转速保护的原始值，`clear` 后清零。

### TRACE（`trace on`）

```
TRACE_BEGIN,ms,模式,anchor_deg=...,fields=rx_ms|src|p_deg|rpm|A
T,rx_ms,r|s,p_deg,rpm,A
TRACE_END,ms,lines=...,trace_drop=...,log_drop=...
```

`r` 回复帧、`s` 状态帧；位移 = `p_deg − anchor_deg`。缓冲剩余不足 1 KiB 时跳过 T 行并计入 `trace_drop`，**`trace_drop=0` 才表示逐帧完整**。记录时建议 `stream off`。提取：`grep '^T,' 日志.txt > trace.csv`。

### diag

| 行 | 内容 |
|---|---|
| `CAN init=...` | 初始化返回码（0 成功）、`ready`、节点、晶振、接收范围、SPI/INT 引脚、INT 电平、`bus_rx`（过滤前总线帧数）、`can_reset` |
| `CAN TREC=...` | 错误计数与诊断寄存器原值、RX 溢出、`mode`：0 CAN FD 正常、2 内部回环、3 只听、4 配置（复位后状态）、5 外部回环、6 CAN 2.0、7 受限 |
| `CAN REC=...` | 收/发错误计数、错误被动、bus-off、历史错误标志（无 ACK、标称段、数据段、DLC） |
| `LAST_RX` | 最后一帧原始内容 |

`mode=4` 时芯片固定报告 `bus_off=1`，不是真正的总线关闭。

### 其他

| 行 | 含义 |
|---|---|
| `INFO,fw,motor,family,node,osc,params,param_count,type,cal,mode` | `params` 为 defaults/nvs；`type` 型号码；`cal` 校准字节；`mode` 0 mit / 1 speed / 2 pos |
| `PARAM,序号,名称,值,最小,硬上限,默认,单位,整数` | 例：`PARAM,37,torque.vmax_rpm,600,10,2500,600,rpm,0` |
| `PARAM_ERR,<原因>` | NVS 参数校验失败，已回退默认 |
| `PARAMS,defaults\|nvs` | 开机时的参数来源 |
| `CAN_RESET,ms,mode=n,count=n` | 检测到 CAN 控制器掉出正常模式 |
| `CAN_REINIT,ms,init=0x...,ready=0\|1` | 重新初始化结果 |

## 3. 驱动器状态码

- `state`：0 初始化、1 电流校准、2 编码器零点校准、3 停止、4 运行、5 错误。
- `fault`：bit0 驱动芯片、bit1 过压、bit2 欠压、bit3 过流（X20 为 10 s 内过功率）、bit4 编码器。任意非零都会触发本机停机。
- `type`（Data19）：25–30mm 为 2，X20 为 6；不符即停机。
- 状态帧没有温度数据，固件不提供温度保护；不使用 `Vraw` 做电压保护。

## 4. 保护与停机机制

**使能流程**：发送停止/模式 → 等待更新的停止状态 → 载入当前位置、零速度、零增益/电流目标 → 等待该目标触发的回复帧 → 请求运行 → 等待更新的运行状态。每阶段 600 ms 超时。只接受请求之后产生的反馈。

**停机确认**：只有在停止请求之后收到更新的 `state=3` 才算确认。驱动器没有 CAN 超时，会一直执行最后收到的目标，所以停机未确认时固件不放弃：`STOPPING`、`FAULT` 下每 20 ms 交替发送停止帧和中性目标（零速度、Kp=Kd=0、零电流；位置模式只发停止帧），直到确认。`clear` 只清本机锁存，不清驱动故障，也不恢复运动。

**CAN 控制器自检**：每 50 ms 及每次发送被拒时读取工作模式；不在 CAN FD 正常模式就跳闸（若电机在运行）并重新初始化，失败时每 200 ms 重试。

**发送队列**：目标 FIFO 不做软件积压，只有一个硬件槽；停止/控制帧走独立高优先级 TXQ，有限重发。

**连续样例的附加检查**：独立时限 `live.max_ms`、上位机心跳超时 `live.host_ms`、每周期目标变化上限、预测电流连续约 6 ms 超过 0.85 × `lim.fb_a` 停机。

**软件限幅**（`include/config.h` 硬上限，运行参数只能调低）：

| 项目 | 25–30mm（`esp32s3`） | 16–20mm（`esp32s3-x20`） |
|---|---|---|
| 目标相对角度 | ±3600 协议度 | ±3600 |
| 偏离起点的行程 | ±42000 协议度 | ±42000 |
| 命令转速 / 实测转速保护 | 2000 / 3000 rpm | 2000 / 2500 rpm |
| 前馈上限 / 实测电流保护 | 0.60 A（运行默认 0.50）/ 1.00 A | 0.40 A（运行默认 0.40）/ 0.58 A |
| Kp / Kd 上限 | 0.008 / 1 | 0.008 / 1 |
| 单次测试 / 单次使能 | 100–3000 ms / 10 s | 相同 |
| 反馈超时 / 阶段超时 | 150 ms / 600 ms | 相同 |
| 目标周期（单次 / 样例） | 5 ms / `live.period_ms` 1 ms | 相同 |

限幅依据《指尖智擎产品手册-轴向磁通关节模组1026》：

- X25S：额定 ≤2000 rpm、空载 ≤3000 rpm、连续堵转相电流 1.2 A、最大 3.2 A、Kt 42 mN·m/A。电流保护取连续堵转的约 83%。
- X20（`docs/VAXOR_X20_catalog.pdf`）：额定 ≤2000 rpm、空载 ≤3500 rpm、连续堵转 0.7 A、最大 1.5 A、Kt 29.5 mN·m/A、齿轮效率 64%/58%，供电 12–16 V（驱动过压 18 V、欠压 8 V），按 X25S 同样比例推导。

**这些是输出轴空载、可自由转动的台架设置；装入灵巧手前必须把目标角度和行程降到关节机械行程以内。** 位置/速度模式下驱动内部环路产生的电流不受前馈上限约束，软件只能在观察到越限后请求停机；这些都不是硬件限值，不能替代断电急停。

## 5. 上位机与控制样例

| 部分 | 位置 | 说明 |
|---|---|---|
| 连续控制（live） | `lib/vaxor/src/controller.h` | ARMED + MIT 下按 `live.period_ms` 向样例取目标，带第 4 节的附加检查 |
| 运行参数 | `include/param_table.h`、`lib/vaxor/src/params.h` | 51 项，NVS 持久化（带版本与 CRC，损坏回退默认并报 `PARAM_ERR`）；限幅类最大值即 `config.h` 硬上限 |
| 补偿模型 | `lib/vaxor/src/compensation.h` | 摩擦（库仑 + 粘滞，乘增益）与齿槽（按转子角的 9/10/19 次谐波，带延迟前瞻，高速淡出） |
| 控制样例 | `lib/vaxor/src/apps.h` | 位置伺服（梯形轨迹）、力矩控制（Kp=0 + 前馈）、导纳控制（电流估算外力矩 → 虚拟 M/B/K） |
| 上位机 | `host/`（PySide6 + pyqtgraph） | 参数读写 / 命令发送 / 控制样例 / 串口四页 + 实时曲线；急停按钮与 Esc 发送 `!` |
| 仿真器 | `tools/sim/` | 用主机桩把真实 `main.cpp` 编译成程序，接台架拟合的电机模型，通过 pty 暴露串口 |

**样例行为与已知限制**：

- **电流预算**：三个样例都把预测电流限制在 0.8 × 0.85 × `lim.fb_a`（X25S 约 0.68 A，X20 约 0.39 A）。超出时把目标往实测位置拉回并显示"电流饱和"。
- **位置伺服**：默认最大速度 10°/s、加速度 100°/s²（输出端）。实机齿槽波动比仿真大，提速需逐级试验。
- **力矩控制**：运动明显时按滤波转速方向补偿摩擦，静止时按指令方向给起步补偿；超过 `torque.vmax_rpm` 的 80% 逐步削减力矩，120% 停机；到达位置窗口后撤除向外的力矩，需反向力矩返回。X25S 实测约 0.2 N·m（输出）起转。
- **导纳控制**：无力传感器，外力矩由电流与模型之差估算，受背隙（20′）和减速器静摩擦影响，死区默认 0.1 N·m；虚拟速度限制在 `admit.vmax_rpm`。
- **断线**：USB 断开由心跳超时停机；ESP32 复位时不会发出停止帧，电机会保持最后的目标，台架必须有 `STOP_NC_PIN` 硬件急停或断电急停。
- `MAX_FEEDFORWARD_A`（X25S）由 0.30 提高到 0.60 A：前馈 0.30 A 加上摩擦（约 0.13 A）和齿槽（峰值约 0.25 A）补偿后，力矩控制会卡在齿槽阻力点。

## 6. 16–20mm 驱控一体电机差异

与 25–30mm 相比，帧载荷、MIT 控制律常数（Kp/0.001115、Kd/85.636）、CAN ID、使能顺序完全相同，由编译开关 `VAXOR_FAMILY_1620`（环境 `esp32s3-x20`）切换以下差异：

| 项目 | 25–30mm | 16–20mm（X20） |
|---|---|---|
| 目标 / 运行停止 / 回复 / 状态 ID | 0x501+4N / 0x502+4N / 0x701+4N / 0x702+4N | 相同（实测；手册写固定 ID，与实物不符） |
| 状态帧 Data19 | 2 | 6（实测；手册写 0x00） |
| 校准 | 出厂已校准 | 校准中（1）或校准错误（3）时拒绝使能；不发送校准指令 |
| NVS 参数命名空间 | `x25s` | `x20`（两种固件互不加载对方参数） |
| Kt / 减速比 / 效率（运行参数默认） | 0.042 / 50 / 0.6，输出端约 1.26 N·m/A | 0.0295 / 50 / 0.6，输出端约 0.885 N·m/A |
| 摩擦与齿槽补偿 | 台架拟合值 | 默认全 0，待实测拟合写入 `comp.*` |

X20 规格书未给极对数和槽数；若实测主谐波不是 9/10/19 次，还需改 `compensation.h` 的 `COG_ORDERS`。
