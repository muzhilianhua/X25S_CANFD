# VAXOR 关节电机 CAN FD 调试程序（ESP32-S3 + MCP2518FD）

## 项目背景

灵巧手关节使用 VAXOR 轴向磁通驱控一体电机，厂家协议为 ISO CAN FD（12 字节目标帧、20 字节状态帧），不是通用 8 字节 MIT 协议。本项目用 ESP32-S3 通过 SPI 驱动 MCP2518FD CAN FD 控制器，在台架上完成：

- MIT、位置、速度三种模式的单次测试，带完整的使能握手、停机确认和软件保护；
- 板载连续控制样例：位置伺服、力矩控制、导纳控制，运行参数存于 NVS；
- PySide6 上位机（参数读写、命令发送、控制样例、串口四页 + 实时曲线）与无硬件仿真器。

支持的电机：

| 型号 | 编译环境 | 依据 |
|---|---|---|
| X25S-UZ50（25–30mm 系列，50:1） | `esp32s3` | `docs/VAXOR_25-30mm_V20260204.pdf` |
| X20-UZ50（16–20mm 驱控一体，50:1） | `esp32s3-x20` | `docs/VAXOR_16-20mm_driver.pdf`、`docs/VAXOR_X20_catalog.pdf` |

现状：X25S 已在台架上完成通信、三种模式和三个样例的实测；X20 已完成通信与力矩样例实测，补偿参数待拟合。

文档索引：

- [docs/REFERENCE.md](docs/REFERENCE.md)：串口命令、遥测字段（TLM/STAT/FB/TEST/TRACE/diag）、保护机制与限幅、样例行为、X20 差异。
- [docs/TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md)：历次故障排查记录、诊断固件用法。
- [docs/SOURCES.md](docs/SOURCES.md)：资料来源与核对事项。

## 关键说明

1. **必须用 MCP2517FD/MCP2518FD。** MCP2515 和 ESP32-S3 内置控制器只支持经典 CAN（最多 8 字节），无法通过分包或改程序替代。模块需带支持 4 Mbps 的 CAN FD 收发器。
2. **驱动器没有 CAN 超时。** 主控失联、ESP32 复位或 CAN 芯片故障时，电机会一直执行最后收到的目标（包括力矩）。台架必须有能切断电机电源的急停；软件 `stop` 不能保证送达。
3. **协议单位是转子侧。** 360 协议度 = 2097152 刻度，减速比 50:1，输出轴角度/转速 ≈ 协议值 ÷ 50。命令和遥测都按转子侧显示（样例的设定值除外，为输出端）。
4. **停机以驱动器回报为准。** 只有在停止请求之后收到更新的 `state=3` 才算停机确认；`tx` 增长只表示入队，不代表上了总线。停机未确认时固件会持续重发停止帧和零力矩目标。
5. **开机只观察。** 上电后不发送任何停止、使能或运动命令，需要手动 `stop` / `mode` / `arm`。
6. **限幅是台架设置。** 默认值针对输出轴空载、可自由转动的台架；装入灵巧手前必须把目标角度与行程降到关节机械行程以内。
7. **X20 以实测为准。** 16–20mm 手册写的固定 CAN ID 与 Data19=0 与实物不符；实物与 25–30mm 一样按节点号推算 ID，Data19=6。

## 上手调试

### 1. 接线

| ESP32-S3 | CAN FD 模块 |
|---|---|
| GPIO12 | SCK |
| GPIO11 | SI / MOSI |
| GPIO13 | SO / MISO |
| GPIO10 | CS |
| GPIO9 | INT（必须连接） |
| GND | GND |

| 电机线色 | 连接 |
|---|---|
| 红 | 独立电机电源正极（初次用 12 V；X20 为 12–16 V） |
| 黑 | 电源负极 / 总线参考地 |
| 蓝 | CANH |
| 白 | CANL |

- 电机不要从 ESP32 的 3V3/USB 供电。模块 GND、ESP32 GND 与电机电源负极相连，建议在电机接口附近单点连接。
- 总线两端各 120 Ω，断电测 CANH–CANL 约 60 Ω；不要重复并联模块自带终端。
- 首次测试固定电机外壳，输出端空载并留出运动空间。

### 2. 配置（`include/config.h`）

- `NODE`：厂家控制器编号，默认 1（1–60）。
- `OSCILLATOR_MHZ`：CAN 模块晶振，当前优信 MCP2518FD 为 20（支持 20/40）。
- GPIO：按实际开发板调整，避开 Flash/PSRAM（N32R16V 的 GPIO26–37）与 USB 管脚。
- `STOP_NC_PIN`：默认 -1。可接常闭开关到 GND 作为辅助停机输入，不能替代断电急停。

CAN 参数固定为厂家要求：ISO CAN FD、11 位标准 ID、BRS、仲裁 1 Mbps / 数据 4 Mbps、采样点 80%。

### 3. 编译与烧录

VS Code + PlatformIO 打开本目录；ACAN2517FD 驱动已内置。开发板为 ESP32-S3-WROOM-2-N32R16V（项目已覆盖存储器配置）。

```sh
pio run -e esp32s3 -t upload      # X25S；X20 用 esp32s3-x20
pio device monitor -e esp32s3
```

`pio` 不在 PATH 时用 `~/.platformio/penv/bin/pio`。串口为 ESP32-S3 原生 USB（如 `/dev/cu.usbmodem11101`），115200；CH343 口不承载本固件通信。

### 4. 首次连接检查

串口逐行输入：

```text
info
status
stop
```

- `info` 中 `motor`、`family`、`type` 与电机一致（X25S `type=2`，X20 `type=6`）。
- `status` 中 `fresh=1`、`status_seen=1`、`fault=0x00000000`、`rx` 持续增长；`stop` 后为 `state=3`。
- 收不到反馈时先看 `diag`，再按 [TROUBLESHOOTING.md](docs/TROUBLESHOOTING.md) 排查。

### 5. 三种模式的单次测试

**逐行发送，每步等待反馈**：`mode` 后等 `IDLE`，`arm` 后等 `ARMED`，测试结束自动停机，等 `IDLE`/`state=3` 后再做下一项。

| 测试 | 命令 | 动作 |
|---|---|---|
| MIT | `mode mit` → `arm` → `mit 2 0 0.008 1 0 1000` | 相对起点 +2 协议度（约 0.25 A），Kp=0.008、Kd=1、零前馈，1 s 后停止 |
| 位置 | `mode pos` → `arm` → `pos 5 0 1000` | 相对起点 +5 协议度（驱动内部阶跃，速度字段不限速） |
| 速度 | `mode speed` → `arm` → `speed 120 2000` | 120 rpm（输出轴约 2.4°/s），2 s 后停止 |

```text
mit <相对角度deg> <转速rpm> <Kp> <Kd> <前馈电流A> <时长ms>
pos <相对角度deg> <速度字段rpm> <时长ms>
speed <转速rpm> <时长ms>
```

MIT 前馈单位是**电流 A**，Kp/Kd 是厂家协议参数（厂家建议初值 0.008 / 1）。每次测试会输出一行 `TEST` 摘要（峰值转速、电流、位移）。`stop` 或 `!` 随时停机；进入 `FAULT` 后，确认电机已停止再用 `clear` 清除。

### 6. 上位机与控制样例

```sh
cd host && uv sync                # 首次安装依赖（Python 3.12）
uv run x25s-gui                   # 选择串口后连接
```

上位机连接后自动开启 100 Hz `TLM` 遥测并每 200 ms 发心跳；急停按钮与 Esc 发送 `!`。在"控制样例"页启动样例前，先在命令页完成 `mode mit` 和 `arm`。

首测由保守到激进：

1. 参数页"读取全部"应得到 51 项；"保存到 Flash"后重新上电显示 `nvs`。
2. 命令页小角度 MIT 单次测试（2–5 协议度，峰值电流低于实测保护），对照 `TEST` 摘要。
3. 位置伺服：±2° → ±10°（输出端）。
4. 力矩控制：0 → 0.1 → 0.2 N·m，确认位置窗口保护生效。
5. 导纳控制：保持默认 M/B/K，轻推输出轴并松开。
6. 拔掉 USB：0.5 s 内应停机，重连后为 `FAULT`、原因 `host heartbeat lost`。

无硬件联调：

```sh
bash tools/sim/build.sh && ./tools/sim/x25s-sim    # X20: X20=1 bash tools/sim/build.sh && ./tools/sim/x20-sim
cd host && uv run x25s-gui --port /dev/ttysNNN     # 使用仿真器打印的 SIM_PORT
```

仿真器终端输入 `push 0.4` 模拟手推输出轴 0.4 N·m，`push 0` 松手。

### 7. 自动化测试

```sh
bash tests/run.sh                  # 固件主机测试（ASan/UBSan/TSan）
cd host && uv run pytest           # 上位机协议解析
cd host && QT_QPA_PLATFORM=offscreen uv run python tools/e2e_sim.py --out <目录>   # 仿真器 + 上位机全流程截图
```

编译通过和主机测试不能代替台架验证；烧录由使用者操作。
