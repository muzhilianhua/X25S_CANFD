# 协议与依赖来源

核对日期：2026-11-13。

## 厂家协议（实现的直接依据）

- 厂家商品页：https://shop.vaxor-motor.cn/product/vaxor-x25/
- 页内“25–30mm 驱控一体使用说明手册”：https://shop.vaxor-motor.cn/wp-content/uploads/2026/03/25-30mm.pdf
- 本地原始副本：`VAXOR_25-30mm_V20260204.pdf`，共 6 页，标题变更说明版本 V20260204。
- SHA-256：`436fc5edffdc7687435ad07de7bd845eb5e5d49e90ae1f1a1d36cbf7f3bd44d8`。
- 已阅读全部文本，并查看第 2–5 页图像，核对控制/反馈表、模式值及 FD+BRS 示例。示例截图使用编号 2，不能误当作默认编号 1 的报文。

默认 N=1（有效范围 1..60），所有 ID 为 11 位标准 CAN FD 帧：

| 用途 | 公式 | N=1 | 数据字节数 |
|---|---|---|---|
| 三模式目标 | 0x501+4N | 0x505 | 12 |
| 运行/停止/模式 | 0x502+4N | 0x506 | 8 |
| 目标触发回复 | 0x701+4N | 0x705 | 12 |
| 20 ms 周期状态 | 0x702+4N | 0x706 | 20 |
| 校准保留，程序不发送 | 0x503+4N | 0x507 | 未使用 |

目标帧（小端）：位置32位、速度16位、Kp16位、Kd16位、电流16位。位置偏置 0x80000000，速度与电流偏置 0x8000；不是二补码直接发送，也不是常见 16/12/12/12/12 位 MIT 打包。Kp 分辨率 0.00001，Kd 分辨率 0.01，电流分辨率 11/4096 A。8 字节控制帧 Data0=运行开关、Data1=置零开关（始终 0）、Data2=模式（0 MIT/1 速度/2 位置），余下为 0。切换模式必须 Data0=0。

### 16–20mm 驱动器（esp32s3-x20 环境的依据，2026-12-05 核对）

- 本地副本：`VAXOR_16-20mm_driver.pdf`（《16-20mm 外置驱动器使用说明手册》，6 页，用户提供，无版本号）。SHA-256：`5b56829097541bd4c1c6ad67731717cea85a6fee2506d20988fd3037e4147d27`。
- 手册针对外置驱动板；用户使用驱控一体版。
- 载荷编码与 25–30mm 完全相同（手册示例逐字节核对见 `tests/test_vaxor.cpp` 的 `family1620Tests`）。手册另写固定 ID（目标 0x702、运行/停止/模式 0x701、回复 0x500、状态 0x501、校准 0x7FF/0x7FE）与状态帧 Data19=0x00；**2026-12-05 台架实测驱控一体 X20 不符**：按 25–30mm 的节点号规则寻址（node=1 状态帧 0x706，Data0–1 回显 0x0505），Data19=0x06。固件采用实测值，与 25–30mm 仅差 Data19（6 vs 2）。驱动板首次接编码器需校准（程序不发送校准指令，只在校准中/校准错误时拒绝使能）。
- 手册不含电机本体参数。电机参数来自《指尖智擎产品手册-轴向磁通关节模组1026-x20》，本地副本 `VAXOR_X20_catalog.pdf`（3 页，用户提供，2026-12-05），SHA-256：`9bd3b29a473f5a4300e1a9e808285c6efce4f9301c215e552ae63240267b892c`。采用：连续堵转相电流 0.7 A、最大堵转 1.5 A、额定 ≤2000 rpm、空载 ≤3500 rpm、Kt 29.5 mN·m/A、50:1 齿轮效率 64%/58%、供电 12–16 V。规格书未给极对数/槽数。

厂家公开产品目录也将 X25S-UZ/BZ30/50-MH-3 标为 CAN FD：

- https://www.vaxor-motor.com/MicroJointActuator/
- https://www.vaxor-motor.com/uploads/upload/20261026/Micro%20Joint%20Actuator%20Product%20Catalog_VAXOR%20x25.pdf

仍需确认的事项：

1. 本机电机固件是否与 V20260204 一致，是否在停止时响应目标帧。
2. 编码器位置和 rpm 对应输入轴还是减速后的输出轴。程序维持手册协议单位，不从型号 UZ50 推导换算。
3. 位置模式中速度字段的语义。手册仅明确位置模式使用位置字段，不保证用户所说“位置速度模式”的最大速度限制。
4. 状态 Data10–11 电压公式疑似 `Data1` → `Data10` 排版错误。保留原始值，不实现猜测的电压换算。
5. 驱动端通信丢失保护/看门狗：该手册没有给出配置；本程序无法保证 CAN 失联后电机自行停止。

## CAN 控制器与开源驱动

- Microchip MCP2515 官方页：https://www.microchip.com/en-us/product/mcp2515 ，明确 CAN FD=No、最大 1 Mbps。
- 官方数据手册：https://www.microchip.com/content/dam/mchp/documents/APID/ProductDocuments/DataSheets/MCP2515-Family-Data-Sheet-DS20001801K.pdf ，经典 CAN 载荷最大 8 字节。
- 驱动原作者仓库：https://github.com/pierremolinaro/acan2517FD
- 已内置 `lib/ACAN2517FD/src/`、`library.properties`、MIT `LICENSE`，版本 2.1.16；支持 MCP2517FD、MCP2518FD 和 ESP32。
- 原始 master 源码压缩包获取地址：https://codeload.github.com/pierremolinaro/acan2517FD/tar.gz/refs/heads/master
- 获取包 SHA-256：`51ac34c1104d042fac23b106c40084e53902dc91cfe2dceb1870dfab56218333`。master 链接会变化；原始内置源码为固定副本；2026-11-16 P1修复添加本地队列同步和硬件接收时间戳补丁，详见 `../lib/ACAN2517FD/LOCAL_PATCHES.md`，不能再用该原始压缩包的SHA代表当前修改版。
- `tryToSend` 返回入队结果；`CANFDMessage.len` 使用实际字节长度（12/20），不是 CAN FD 的 DLC 编码（9/11）。控制帧以 `idx=255` 走 TXQ，目标帧以 `idx=0` 走 FIFO。
- PlatformIO `espressif32@6.6.0` / Arduino ESP32 2.0.14，基础开发板定义 `esp32-s3-devkitc-1`。2026-11-14 按用户提供的 N32R16 型号覆盖为 32 MB Octal Flash + 16 MB Octal PSRAM，`opi_opi`、80 MHz，启用 PSRAM，采用框架自带的 `large_littlefs_32MB.csv`。未使用 ESP32 内置经典 TWAI。
- N32R16V 存储器规格依据乐鑫官方型号表：https://documentation.espressif.com/esp32-s3-wroom-2_datasheet_cn.html 。未通过烧录/实机验证板载存储器。
- CAN 诊断寄存器位定义：Microchip MCP2518FD DS20006027B，Register 3-20 (CiTREC)、3-22 (CiBDIAG1)，https://ww1.microchip.com/downloads/en/DeviceDoc/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf 。NACKERR 为 BDIAG1 bit18；数据阶段错误位不能与仲裁阶段位互换。诊断固件沿用本地修补后的驱动，不清除历史错误寄存器。
- 2026-11-14 用户确认实际 CAN 模块为 MCP2518FD、晶振 20 MHz，因此将 `include/config.h` 中 `OSCILLATOR_MHZ` 从 40 改为 20；此为用户提供的硬件信息，尚未进行实机连接或读取验证。CAN 时钟配置适用于普通、UART 和诊断三个环境。
- 2026-11-16 内部回环固件依据 Microchip MCP25xxFD Family Reference Manual §2.6.3.1：Internal Loopback 断开外部 RXCAN 路径、TXCAN 保持高电平、无需外部 ACK。https://ww1.microchip.com/downloads/en/DeviceDoc/MCP251XXFD-CAN-FD-Controller-Module-Family-Reference-Manual-20005678B.pdf 。内部回环通过不能证明外部链路或绝对位速率。
- CAN ACK 为成功接收报文的节点发出的链路层确认：https://developerhelp.microchip.com/xwiki/bin/view/applications/can/overview/errors/ 。本项目不根据接收编号筛选结果推断 ACK 是否存在。
- 2026-11-16 通过用户商品链接 https://item.taobao.com/item.htm?id=968726427139 的“技术文档 → SPI-CANFD原理图.PDF”取得模块原理图：https://itemcdn.tmall.com/attachment/icoss2535689791f3bb270e95f7e8fc 。已阅读整页原理图并视觉核对，副本 `Youxin_SPI-CANFD_schematic.pdf`，SHA-256 `4cced5eb5f858b5a06cc4c5eb462076865a7a55fc96b98fed3372f7ff6c24a6e`。U2=ATA6563-GAQW1，R18=10 kΩ STBY 下拉，P2=3.3/5 V 电源连接，P3=R15 120 Ω 终端使能。商品资料不等同于实际焊接状态验证。
- ATA6563 的 VCC/VIO、STBY 阈值和正常隐性电平依据官方 DS20005790D，§1.1、Table 2-1：https://ww1.microchip.com/downloads/en/DeviceDoc/ATA6562.3-Data-Sheet-DS20005790D.pdf 。本次只按证据补充测量步骤，没有改变外部收发器控制配置。
- `esp32s3-meter` 的 External Loopback 输出、`esp32s3-receiver` 的 RestrictedOperation 接收/ACK 语义依据 MCP25xxFD Family Reference Manual §2.6.2/§2.6.3.2：https://ww1.microchip.com/downloads/en/DeviceDoc/MCP251XXFD-CAN-FD-Controller-Module-Family-Reference-Manual-20005678B.pdf 。外部回环的回声仍来自内部路径，不是外部收发器回声验证。
- 10 kbit/s 模块独立输出测试使用合法经典 CAN 位填充，最大连续显性五位=0.5 ms；ATA6563 TXD 显性超时最小 0.8 ms 见 DS20005790D Table 2-1。MCP2518FD 手册 Table 7-4 注明可配置低于列出测试范围的位速率：https://ww1.microchip.com/downloads/en/DeviceDoc/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf 。该低速台架测试不证明 4 Mbps 性能。
- CLKO 默认 SYSCLK/10 由内置 ACAN2517FDSettings 的 `mCLKOPin=CLKO_DIVIDED_BY_10` 设置。诊断工具使用 Arduino-ESP32 2.0.14 所带 ESP-IDF PCNT 驱动计数，GPIO4 仅在显式 `clock` 命令中配置为输入，不强驱芯片输出引脚。
- meter fw=2 的模式检查/原始寄存器位依据 DS20006027B Register 3-7（REQOP bits26:24、OPMOD bits23:21）、OSC 地址 0xE00；模式切换需等待实际状态而非只看请求写入，见 MCP25xxFD Family Reference Manual §2.1–§2.2：https://ww1.microchip.com/downloads/en/DeviceDoc/MCP25XXFD-CAN-FD-Controller-Module-Family-Reference-Manual-DS20005678E.pdf 。本项目采用完整 reset/begin 来重新配置；该模式切换实现本身没有另改驱动的模式切换流程，也没有声称已确定旧版切换失败的硬件原因；驱动另有下述P1修复补丁。
- 接收固件 fw=2 的 `activity` 使用 ESP-IDF 4.4 PCNT 单元高限事件、ISR service与handler，API依据 https://docs.espressif.com/projects/esp-idf/en/v4.4/esp32s3/api-reference/peripherals/pcnt.html ，并核对本机 Arduino-ESP32 2.0.14 所带 `driver/pcnt.h`。该GPIO边沿计数不是 CAN 帧解码器，也不是精密波特率测量。

## 2026-11-16 本地接收安全补丁依据

- Microchip MCP2518FD DS20006027B，Register 3-11/3-12：CiTBC=0x010、CiTSCON=0x014、TBCEN=bit16、TBCPRE编码为分频数减1；TSEOF=0按SOF记录，Table 3-6中RXTSEN启用时R2为时间戳，载荷自R3开始。已核对官方手册： https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf 。本地将20/40 MHz系统时钟分频为1 MHz，每个接收对象另计4字节RAM。
- ESP32队列临界区使用当前安装Arduino-ESP32 2.0.14的FreeRTOS `portMUX_TYPE` / `portENTER_CRITICAL` / `portEXIT_CRITICAL`；SPI事务锁保持主循环取帧与后台任务更新接收中断使能状态的串行关系。主机用同接口的标准互斥锁运行并发检测；主机测试不能替代真实双核时序验证。
- 当前板定义选择硬件USB CDC；本机框架 `cores/esp32/HWCDC.cpp` 的连接后默认发送等待为100 ms，`setTxTimeoutMs(0)`可关闭等待。正常控制主循环仅在 `availableForWrite()` 报告空间后进行有界写入，日志生产端不调用串口。台架meter/receiver/loopback固件保留各自原有诊断输出逻辑，不负责运动控制保护。
