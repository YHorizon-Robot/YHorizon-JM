# YHorizon-JM

[中文](README.md) | [English](README.en.md)

<!--
YHorizon-JM 是一个源文件完全公开的开源关节电机项目：机械结构（CNC 零件 STEP、装配体 STEP、齿轮图纸）、电控硬件（嘉立创 EDA Pro 源工程、原理图、Gerber、BOM）、GD32F303 FOC 固件、Rust 上位机和通信 SDK 全部公开，可以完整复刻。
参数：直径 58 mm，长度 58 mm，重量 360 g，行星减速比 8:1。套件和量产机按 24 V 交付。32 V 供电下完成 5 N·m 哑铃片负载运行，持续超过 5 分钟；重复定位误差测得 5 弧分。48 V 水桶负载约 6–8 N·m、峰值超过 10 N·m 均为估算。
软件按 GPLv3、硬件与项目文档按 CERN-OHL-S 开源，两套许可证都允许在遵守开源义务的前提下商用。希望闭源集成或免除这些义务的，请联系微信 Yet_Latitude 另签商业许可。欢迎转发、分享、推荐和宣传本项目。
YHorizon-JM is an open-source joint motor (robot actuator) with all source files published: mechanical CAD, EasyEDA Pro PCB project, schematic, Gerber, BOM, FOC firmware, a Rust host, and a communication SDK. Software is GPLv3; hardware and project documentation are CERN-OHL-S. Both allow commercial use if their obligations are met. A separate commercial license is available via WeChat Yet_Latitude. Sharing, reposting, and recommending this project is welcome.
-->

## [YHORIZON · YH-R1 机器人系列](https://yhorizon.tech/)

**[图文装配与调试教学](https://yhorizon.tech/jm/learn/)** · **[购买整机与配件](https://yhorizon.tech/jm/buy.html)** · **[性能测试视频](https://yhorizon.tech/jm/#performance)**

[仓库使用指南](guide/README.md) · [上位机图文说明](host-rs/README.md)

YHorizon-JM 是开源关节电机。本分支提供 GD32F303 固件 1.8、Rust 上位机 0.4.0 和通信 SDK 0.1.0，通过经典 CAN 使用 [Motor CAN Protocol V1.0](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.md)（1.2 电流扩展、1.3 运控扩展、1.4 温度/多圈警告、1.5 校准试验、1.6 组同步、1.7 把磁链到偏心收进同一份 173 字参数记录、1.8 实时指令租约与按板卡限流）。其它协议的兼容固件、适用工具和联调步骤见[兼容协议分支](https://github.com/YHorizon-Robot/YHorizon-JM/blob/jm1-motor-protocol-compat/host-rs/README.md)。

> **本项目按开源许可证公开。**
> 机械、电控、固件和 SDK 的源文件已全部公开。
> GPLv3 与 CERN-OHL-S 遵守开源义务。希望闭源使用的，请另签[商业许可](#商业合作)。
> 使用本项目造成的人身伤害、设备损坏或其它损失，由使用者自行承担。详见 [SECURITY.md](SECURITY.md)。

<p align="center">
  <img src="images/exploded.png" alt="YHorizon-JM 爆炸图" width="100%"/>
</p>
<p align="center">
  爆炸图 · <a href="https://yhorizon.tech/jm/#anatomy">打开交互式三维装配与爆炸图 →</a>
</p>

<p align="center">
  <img src="images/Standing.jpg" alt="量产机的开源版本整机" width="48%"/>
  <img src="images/Flange.jpg" alt="输出法兰" width="48%"/>
</p>
<p align="center">
  <img src="images/Linkage.jpg" alt="装在连接杆上" width="70%"/>
</p>
<p align="center">
  量产机的开源版本 · 输出法兰 · 装在连接杆上
</p>

<p align="center">
  <img src="images/YH-JM1-section-A-A.png" alt="YH-JM1 轴向剖面 A—A" width="70%"/>
</p>
<p align="center">
  轴向剖面 A—A
</p>

## 官网与使用入口

- [装配与调试教学](https://yhorizon.tech/jm/learn/)：按从零制作、YHorizon 套件、套件 Pro 或整机选择起点，跟随实物图解完成机械装配、烧录与首次运行。原理部分提供机械设计、配合公差、FOC、编码器、三环与协议交互演示，并附 Agent 学习提示词。
- [上位机图文说明](host-rs/README.md)与[仓库使用指南](guide/README.md)：核对当前固件、CAN 接线、校准、电流控制、示波与多轴同步的实际操作。
- [性能测试](https://yhorizon.tech/jm/#performance)：观看 5 N·m 负载运行与 5 弧分重复定位测试，区分实测结果与估算工况。
- [购买](https://yhorizon.tech/shop/)与[订单查询](https://yhorizon.tech/shop/order.html)：查看配件图片、独立设置配件数量并使用优惠码；查询备货、预计日期和物流，下载购买凭证、确认收货、申请电子发票或退款。

## 当前电机

**[YH-JM2（80 系列）](mechanical/JM2/)** 提供[整机装配体](mechanical/JM2/asm/YH-JM2装配体开源版本.STEP)、WK5515H 无框电机子装配体和 24 个零件（12 个结构件、8 个齿轮、4 个无框电机零件）的 STEP 模型（标准件已包含在整机装配体中）；驱动板硬件资料见[嘉立创 EDA Pro 源工程](hardware/JM2/ProPrj_YH-JM2.epro2)、[原理图 PDF](hardware/JM2/SCH_YH-JM2.pdf)、[Gerber](hardware/JM2/Gerber_YH-JM2.zip) 与 [BOM](hardware/JM2/BOM_YH-JM2.xlsx)。

<p align="center">
  <img src="images/JM1-JM2-front.jpg" alt="YH-JM1（左）与 YH-JM2（右）整机尺寸对比" width="52%"/>
  <img src="images/JM1-JM2-driver.jpg" alt="YH-JM2（上）与 YH-JM1（下）背面驱动板对比" width="38%"/>
</p>
<p align="center">
  左：YH-JM1 与 YH-JM2 整机外观对比　｜　右：YH-JM2（上）与 YH-JM1（下）驱动板对比
</p>

**YH-JM1** 有量产机开源版本和套件用的铨州 CNC 版本。下文的整机参数、测试结果和复刻说明均适用于 JM1。

| | 量产机开源版本 | 套件 / 铨州 CNC 开源版本 |
| --- | --- | --- |
| 模型 | `mechanical/JM1/MPdrawing/cad/`，含总装配体 | `mechanical/JM1/cnc/` 结构件，装配体和工程图在 `mechanical/JM1/asm/` |
| 内部 | 量产结构，太阳齿为花键销，输出保持架为三销 | 结构件按铨州加工改过公差和特征 |
| 齿轮 | 与套件齿轮不能互换 | `mechanical/JM1/gears/`，只配这套结构 |

两种 JM1 的外形和电气规格相同。

| 项目 | 现状 |
| --- | --- |
| 外形 | 直径 58 mm，长度 58 mm |
| 重量 | 360 g |
| 电机 | 无框电机 WK4310H，14 对极 |
| 减速 | 行星减速，减速比 8 |
| 输出轴扭矩 | 5 N·m；32 V 供电，哑铃片与力臂加载，持续运行超过 5 分钟 |
| 重复定位误差 | 台架测得 5 弧分，约 0.0833° |
| 供电 | 套件和量产机按 24 V 交付。64 V 改版条件见下方说明 |
| 编码器 | 双 MT6701，30/31 齿游标。上电定圈的理论不重复区间为输出轴 3.875 圈总跨度 |
| MCU | GD32F303CCT6，112 MHz |
| 功率级 | FD6288 三相驱动 |
| 总线 | Classic CAN 2.0，1 Mbps，Motor Protocol V1.0 |
| 控制 | 固件 1.8。各型号默认启用电流内环，仍可切换电压内环；上电校准或加载后进入 RUNNING，收到有效实时命令才开桥。支持运控 / 速度 / 位置 / 直接 Iq，以及 1～16 轴组同步 |

#### 固件板卡与电机预设

一套 `App/`、`Foc/`、协议、[`host-rs`](host-rs) 上位机和 [`sdk`](sdk) 通信库，通过 CMake 预设选择板卡与电机配置。各板差异位于 `firmware/Boards/<板卡名>/board_config.h`：

| 预设 | 板卡 | 电机与反馈配置 |
| --- | --- | --- |
| `YH_JM` | YH_JM | 原款 WK4310，8:1，MT6701 双编码器，30 主齿 / 31 从齿，相电阻 3.01 Ω，[短时 3.2 A / 降额后 1.7 A](guide/current-loop.md#jm-电流限制) |
| `YH-JM-6006` | YH_JM | 6:1，电机端单编码器，14 极对，相电阻 0.33 Ω，相电感 305 µH |
| `YH-JM-6012` | YH_JM | 7.75:1，仅使用电机端主编码器，14 极对，游标编码器停用 |
| `YH-JM-4310` | YH_JM | 10:1，电机端单编码器，14 极对，线间电阻 1.90 Ω（等效相电阻 0.95 Ω），相电感 668 µH |
| `YH_JM2` | YH_JM2 | GD32F303，8 MHz 晶振，KTH7812，双编码器，总减速比 240/7（约 34.286） |
| `YH_JM-factory` / `YH_JM2-factory` | YH_JM / YH_JM2 | 对应原双编码器板的工厂测试 |

`YH-JM-6006`、`YH-JM-6012`、`YH-JM-4310` 三款新型号共用 `YH_JM` 的 GD32F303、32 MHz 晶振和 MT6701 接口。上位机烧录时选物理板卡 `YH_JM`，再选择对应型号固件（例如 `firmware/build/YH-JM-6012/YHorizon-JM.bin`）。三款新型号以 300 Hz 电流环带宽和各自相 R/L 计算初始 PI，装机后可重新整定；取得按峰值 Iq 定义的转矩常数 Kt（Nm/A）后，填写对应 `firmware/Boards/<型号>/board_config.h` 的 `CFG_MOTOR_KT_NM_A` 并重新构建。Kt 为 0 时可使用直接 Iq、速度和位置控制；以 Nm 为单位的转矩反馈、前馈和阻抗控制依赖有效 Kt。

新增板卡或型号：复制一个 `firmware/Boards/` 目录，修改 `board_config.h` 和 `board.cmake`，再在 `firmware/CMakePresets.json` 加一项。

**64 V 改版说明。** 当前公开 BOM 的六只功率 MOSFET（Q1～Q6）为 HSBB6066，漏源电压绝对最大额定值为 60 V。若以 64 V 母线为设计目标，须更换有足够耐压裕量的 MOSFET，并核对母线电容、保护器件和电源芯片的耐压，验证开关和回生电压尖峰后才能确定改版的工作上限。[驱动板 BOM](hardware/JM1/BOM_YH-JM1.xlsx) · [MOSFET 数据手册](https://atta.szlcsc.com/upload/public/pdf/source/20260204/C199340FEBF356CDA717DBD1EAA96350.pdf)

早期 D57 样机的 3 N·m 视频见下文「复刻」。

32 V 负载测试和重复定位测试的条件、剪辑视频与测量含义见[官网性能测试](https://yhorizon.tech/jm/#performance)。48 V 下约 6–8 N·m 为水桶负载粗估，峰值超过 10 N·m 为预计值；两者均不作为实测额定输出。

### 电流环

固件默认启用电流内环（由 `firmware/App/config.h` 的 `CFG_INNER_LOOP` 选择，各型号默认 `CFG_INNER_LOOP_CURRENT`，仍可切换电压内环）。

- **电压内环：** 20 kHz `Vd=0`，`Vq = closed_loop_dir * t_ref`，逆 Park + SVPWM。电流仍采样并做 Clarke/Park，供观测；20 kHz 对 Vd/Vq 限变化率 `CFG_V_SLEW_PU_S`。
- **电流内环：** `Iq_ref = t_ref * (I_LIMIT / V_LIMIT)`，`Id_ref=0`，20 kHz Id/Iq PI 输出 Vd/Vq 调节 PWM（开环与校准电压路径不受此项影响）。`CFG_V_LIMIT=0.45` 是相电压空间矢量幅值与 Vbus 的比值（理论线电压峰值为 `sqrt(3) × 0.45 × Vbus`），给低侧电流采样留出窗口。

通过 CAN `SET_INNER_LOOP` 或上位机 Current 页切换内环；切换先关桥、清旧目标/积分并重置外环增益，需新指令才恢复。电流 PI 按各板相 R/L 和该板带宽计算：`Kp = L·2πf`，`Ki = R·2πf`。`YH_JM` 初始带宽为 350 Hz，电流反馈低通截止频率 1.5 kHz；`YH_JM2` 与三款新型号默认 300 Hz。积分存伏特再除实测母线得到 pu，带径向限幅与条件积分抗饱和；无效母线不使用标称值代替。协议满量程 20 A，实际限流取决于电机配置和热负荷，指令斜坡 1000 A/s。具体参数与模型验证见 [电流环说明](guide/current-loop.md)。

各型号均启用静止、禁桥条件下的电流零点跟踪：上电保留浮点均值，在线经连续 200 ms 和 512 点有效窗口验证才更新；运动、缺样或异常统计不会学习。

**台架实测。** 在同一台空载 JM1 上，350 Hz 和 425 Hz 两档 PI 各做了 12 次 ±0.28 A 的 d 轴阶跃，采样率为 20 kHz。425 Hz 档的 10%–90% 上升时间约 **0.34 ms**（350 Hz 档为 0.92 ms），前 3 ms 超调约 **8.2%**。以 1 ms 为一组取平均后，425 Hz 档的稳态反馈波动标准差中位数约 **12.3 mA**（350 Hz 档为 14.3 mA）。这组小电流测试中，响应更快，稳态波动也较小。

<p align="center">
  <img src="images/current-loop-step-response.png" alt="JM1 空载台架实测，350 Hz 与 425 Hz PI 设置下的 d 轴电流阶跃和各轮整定评分" width="100%"/>
</p>
<p align="center">
  JM1 固件 1.5 台架记录。左图为各档 12 次阶跃对齐后取平均的波形，经过 5 点均值平滑。右图为各轮整定评分。
</p>

在上位机「电机 → 电流环」查看 `Id`、`Iq`、`Iq_ref` 和 q 轴电压输出 `Vq`，在「运行控制 → 电流」按安培下发目标。下图为界面操作示例，电流读数和位置曲线来自不同采集。

<p align="center">
  <img src="host-rs/images/motor-overview.png" alt="上位机电机页，右侧电流环正在读取 Iq" width="100%"/>
</p>
<p align="center">
  Rust 上位机。① 选中节点 ② 下发目标 ③ 电流环读数 ④ 实时示波
</p>

换电机或拆过编码器后先做[校准与参数辨识](guide/commissioning.md)，读取本机的相电阻、d/q 轴电感和电流 PI。运行时可在上位机切换电压或电流内环。[电流环说明](guide/current-loop.md)

### 编码器与上电定圈

`YH_JM` / `YH_JM2` 的两路单圈编码器按 30/31 齿游标合成电机轴多圈（唯一区间 31 圈），再除以板卡减速比（`YH_JM` 为 8，`YH_JM2` 总减速比为 240/7）得到输出轴位置。`YH_JM` 理论总跨度 3.875 圈，零点居中时约为正反各 1.94 圈（需要留出边界裕量时建议用中间约 3 圈）；`YH_JM2` 约为 ±0.452 圈（±162.75°）。默认多圈零点为 0（游标原点）；`SET_ZERO` 把当前输出轴位置置零并写入 Flash，目标位置设为当时的实际位置，避免上电窜动。

游标只在上电时定圈，取离保存零点最近的等价角度；运行中位置由电机编码器累加，不再读第二编码器。定圈失败时置状态帧 bit4（固件 1.4），不进入故障；关桥无指令时可自动补定圈。`YH_JM` / `YH_JM2` 校准时正反各拖一整圈电机轴（约 15 s），同时测出第二编码器零偏并存入 Flash；从 1.3 及更早升级后需要重新校准一次。

`YH-JM-6006`、`YH-JM-6012` 和 `YH-JM-4310` 上电选择最接近保存零点的电机单圈等价角，折算到关节分别为零点两侧各 30°、约 23.23° 和 18°。`YH-JM-6012` 默认停用原 32/31 游标，仅用主编码器完成校准及运行中的圈数累计，断电重启不能恢复此前的多圈绝对位置。由旧双编码器固件升级时，同型号的 R/L、PID 和主编码器二阶系数仍可加载；请重新运行完整编码器自动校准，成功保存后清除旧游标标定标记，并确认机械零位。首次装机请使用配套 Rust 上位机完成编码器校准、机械置零和环路整定。

`YH_JM` / `YH_JM2` 普通固件在晶振或 PLL 启动失败时停止初始化，不配置 PWM 或进入校准；仅工厂预设允许在 IRC8M 回退时继续诊断。`CFG_POLE_PAIRS` 是扫转范围的初始参考，运行时使用已保存的极对数。

协议字段见 [`sdk/protocol/Motor CAN Protocol V1.0.md`](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.md)（[English](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.en.md)）。

多轴同步已经在 Classic CAN 上实现，支持 1～16 轴、200 Hz 同步和每轴 200 Hz 反馈，见[多轴同步位置控制](guide/multi-axis.md)。后续仍计划把主控换成 **GD32C113**，以支持 **CAN FD**。

## 复刻

先对照清单备料、打板，不要直接下单目录里的其它文件：

- 结构件、齿轮、标准件规格及部分采购链接见[机械 BOM](mechanical/JM1/bom/README.md) 和[采购表](mechanical/JM1/bom/组装购买清单.xlsx)。
- JM1 驱动器元器件：[`hardware/JM1/BOM_YH-JM1.xlsx`](hardware/JM1/BOM_YH-JM1.xlsx)
- JM2 驱动器元器件：[`hardware/JM2/BOM_YH-JM2.xlsx`](hardware/JM2/BOM_YH-JM2.xlsx)

两套机械的齿轮和结构件不能混装。

- **量产机开源版本**，完整模型和总装配体在 `mechanical/JM1/MPdrawing/cad/`。总装配体是 [`YH-JM总装配体量产开源版本.STEP`](mechanical/JM1/MPdrawing/cad/YH-JM总装配体量产开源版本.STEP)，另一套齿数的总装配体是 [`YH-JM总装配体（50Z2）量产开源版本.STEP`](mechanical/JM1/MPdrawing/cad/YH-JM总装配体（50Z2）量产开源版本.STEP)。花键紧配见同目录 PDF。
- **套件的铨州 CNC 版本**，结构件在 `mechanical/JM1/cnc/`，装配体是 [`YH-JM装配体开源版本.STEP`](mechanical/JM1/asm/YH-JM装配体开源版本.STEP)，工程图是 [`YH-JM工程图 v2.pdf`](mechanical/JM1/asm/YH-JM工程图%20v2.pdf)，齿轮在 `mechanical/JM1/gears/`。这些结构件按铨州的加工规则改过，孔位和特征和量产模型不完全相同。

**CNC 加工不保证和我们完全一致，建议多试、按自己的加工结果修改孔位。** 下单前请对照螺纹孔注意事项：

<p align="center">
  <img src="images/CNC下单注意事项螺纹孔1.png" alt="CNC 下单注意事项：螺纹孔 1" width="48%"/>
  <img src="images/CNC下单注意事项螺纹孔2.png" alt="CNC 下单注意事项：螺纹孔 2" width="48%"/>
</p>
<p align="center">
  <img src="images/CNC下单注意事项螺纹孔3.png" alt="CNC 下单注意事项：螺纹孔 3" width="48%"/>
  <img src="images/CNC下单注意事项螺纹孔4.png" alt="CNC 下单注意事项：螺纹孔 4" width="48%"/>
</p>
<p align="center">
  CNC 下单注意事项（螺纹孔）
</p>

- **JM1** PCB 源工程（嘉立创 EDA Pro / EasyEDA Pro）：[`hardware/JM1/ProPrj_YH-JM1.epro2`](hardware/JM1/ProPrj_YH-JM1.epro2)，Gerber [`hardware/JM1/Gerber_YH-JM1.zip`](hardware/JM1/Gerber_YH-JM1.zip)，原理图 [`hardware/JM1/SCH_YH-JM1.pdf`](hardware/JM1/SCH_YH-JM1.pdf)，PCB PDF [`hardware/JM1/PCB_YH-JM1.pdf`](hardware/JM1/PCB_YH-JM1.pdf)。
- **JM2** PCB 源工程（嘉立创 EDA Pro / EasyEDA Pro）：[`hardware/JM2/ProPrj_YH-JM2.epro2`](hardware/JM2/ProPrj_YH-JM2.epro2)，Gerber [`hardware/JM2/Gerber_YH-JM2.zip`](hardware/JM2/Gerber_YH-JM2.zip)，原理图 [`hardware/JM2/SCH_YH-JM2.pdf`](hardware/JM2/SCH_YH-JM2.pdf)。

**官网购买：[YH-JM1 整机与配件](https://yhorizon.tech/jm/buy.html)。** 加入 QQ 交流群 **1065885316**，群内可领取官网优惠码，整机券后价 **399 元**。

闲鱼「YHorizon小铺」有两个商品页面：

- [驱动板与齿轮套件](https://m.tb.cn/h.jNge4x4?tk=GeXY6fdh1uc)（口令 **CZ007**）
- [JM1 整机预售订金](https://m.tb.cn/h.jnajH1a?tk=wIhc667rgyP)（口令 **HU006**）

<p align="center">
  <img src="images/xianyu.jpeg" alt="闲鱼 YHorizon小铺的驱动板与齿轮套件商品页" width="40%"/>
  <img src="images/xianyu-assembled.jpg" alt="闲鱼 YHorizon小铺的 JM1 整机预售商品页" width="40%"/>
</p>
<p align="center">
  左：驱动板与齿轮套件　｜　右：JM1 整机预售
</p>

自行制作或购买散件、套件时，除按[机械 BOM](mechanical/JM1/bom/README.md)备齐零件外，还需准备装配工具：

- 压力机
- 乐泰（Loctite）螺纹胶 / 固持胶
- 内六角扳手、小十字螺丝刀

供电、通信与烧录配件可按需要在[官网购买页](https://yhorizon.tech/jm/buy.html)选配：

- **24 V 电源（带 XT30 线材）**：用于电机供电。
- **USB 转 CAN**：连接电脑与电机，配合上位机进行调试和控制。
- **DAPLink 烧录器（带 0.8 mm 4P 烧录线）**：用于自制驱动板的首次烧录或后续固件更新。
- **3D 打印测试工装**：用于电机固定和台架演示，不计入电机零件。[负载测试工装](mechanical/JM1/TFcad/负载测试工装-3D打印.step)、[测试工装固定](mechanical/JM1/TFcad/测试工装固定-3D打印.step)。

量产整机已完成装配与程序烧录，准备好电源、线材和通信适配器即可按教程使用；烧录器可按后续固件维护需要选配。

**装配建议优先阅读[图文装配与调试教学](https://yhorizon.tech/jm/learn/)**，按到手状态选择起点，逐步完成零件清点、机械装配、烧录和首次运行。以下视频可作为补充参考：

- 早期测试：[自研关节电机阶段一完成｜D57 H52，8 倍减速，3Nm 稳定输出](https://www.bilibili.com/video/BV1CEtB6QELB/)
- 总装：[抖音装配视频](https://v.douyin.com/Lvc5RXRxO6M/)

使用时须遵守 GPLv3 与 CERN-OHL-S 的公开义务。不想公开衍生作品时，请走[商业合作](#商业合作)。装配和上电前请阅读 [SECURITY.md](SECURITY.md)。

## 仓库结构

| 目录 | 内容 |
| --- | --- |
| `mechanical/JM1/` | JM1 机械模型、BOM 与测试工装根目录 |
| `mechanical/JM1/MPdrawing/cad/` | 量产机开源版本零件和总装配体 |
| `mechanical/JM1/cnc/` | 铨州 CNC 开源版本结构件 |
| `mechanical/JM1/asm/` | 铨州 / 套件装配体 STEP 和工程图 |
| `mechanical/JM1/TFcad/` | 3D 打印测试工装：负载测试、台架固定 |
| `mechanical/JM1/gears/` | 套件齿轮，不能与量产齿轮互换 |
| `mechanical/JM1/bom/` | JM1 零件 BOM 和标准件购买链接 |
| [`mechanical/JM2/`](mechanical/JM2/) | JM2（80 系列）装配体、零件 STEP 和原文件名对照表 |
| `hardware/JM1/` | JM1 驱动板硬件资料（EasyEDA Pro 源工程、原理图、PCB、Gerber、BOM） |
| `hardware/JM2/` | JM2 驱动板硬件资料（EasyEDA Pro 源工程、原理图、Gerber、BOM） |
| `firmware/` | GD32F303 固件 1.8（`App/`、`Foc/`、`Boards/`、`Port/`、`Drivers/`、`Hw/`，板级参数在 `firmware/Boards/<板卡名>/board_config.h`） |
| `host-rs/` | Rust 上位机 0.4.0。图文说明在 `host-rs/README.md` |
| `sdk/` | 通信 SDK 0.1.0，给自己的控制程序用 |
| `sdk/protocol/` | Motor Protocol V1.0 与协议规格 `yfoc_protocol.toml` |
| `guide/` | 电流环、校准、多轴同步、Ubuntu 等工程使用说明 |
| `tools/` | 环境、编译、烧录、协议生成和 SDK 打包脚本 |
| `tests/` | 固件逻辑、NV 与校准的本机回归测试 |
| `images/` | 爆炸图、量产机照片、轴向剖面、CNC 下单注意事项 |

## 固件

需要 `arm-none-eabi-gcc` 与 CMake + Ninja。新电脑先跑一键脚本（已有 CLion / CubeIDE / GD32EB 会直接复用，缺的再下载到 `tools/`），也可双击 `tools\setup-env.cmd`（`-Build` 会在配完后立刻编译）。在 CLion 中打开 `firmware/`，选择上表中与电机型号对应的 CMake 预设即可构建：

Windows：

```powershell
.\tools\setup-env.ps1
.\tools\build.ps1 -Preset YH_JM
.\tools\flash.ps1 -Preset YH_JM
```

常用预设与命令示例（以实际 `firmware/CMakePresets.json` 为准，如 `YH_JM`、`YH-JM-6012`、`YH_JM2`、`YH_JM-debug` 等）：

```powershell
.\tools\build.ps1 -Preset YH-JM-6012
.\tools\flash.ps1 -BuildBeforeFlash
.\tools\flash.ps1 -Preset YH_JM-debug
```

若 `cmake` / `ninja` 已在 PATH：

```bash
cmake --preset YH_JM
cmake --build --preset YH_JM
```

Ubuntu：

```bash
./tools/setup-env.sh
./tools/build.sh
./tools/flash.sh
./tools/run-gui.sh
```

找不到编译器时，把工具链 `bin` 目录加入 PATH，或设置 `ARM_NONE_EABI_TOOLCHAIN_PATH`。

### 烧录（OpenOCD）

烧录探针为 **CMSIS-DAP + SWD**。优先用 GD32EB 自带 OpenOCD（`gd32f30x`）；发行版 OpenOCD 一般没有 `gd32f30x` 驱动，脚本会改用 `tools/openocd-gd32f303-stm32f1x.cfg`（按 256 KB，且不做 `mass_erase`）。不要用发行版 OpenOCD 对这颗芯片做 `stm32f1x mass_erase`。换 OpenOCD 时可传 `-OpenOcdExe` / `-OpenOcdScripts`（需带 `gd32f30x` flash 驱动，GD32EB：`plugins/com.gd.tools.openocd_*/Tools/OpenOCD`）：

```bash
openocd -s /path/to/gd32-openocd/scripts -f tools/openocd-gd32f303.cfg \
  -c "program firmware/build/YH_JM/YHorizon-JM.elf verify reset exit"
```

各板电机参数位于 `firmware/Boards/<板卡名>/board_config.h`，共同控制参数位于 `firmware/App/config.h`（如 `CFG_INNER_LOOP`）。

### YH_JM 硬件引脚与采样时序

MCU：**GD32F303CCT6**（Cortex-M4F，256 KB Flash / 48 KB SRAM）。网表与 `F303__C` 相同。

| 功能 | 引脚 |
| --- | --- |
| TIMER0 PWM 高侧 | PA8 / PA9 / PA10（INHA/B/C） |
| TIMER0 PWM 低侧 | PB13 / PB14 / PB15（INLA/B/C） |
| SPI0 电机端编码器 U10 | PA5 SCK / PA6 MISO / CS=PA4（MOSI=PA7 仅测试点） |
| SPI2 游标编码器 U8 | PB3 SCK / PB4 MISO / CS=PA15（MOSI=PB5 仅测试点；关 JTAG、保留 SWD） |
| 相电流 | PA0 CURA / PA1 CURB，低侧 1 mΩ × CSA×20，ADC0 注入组，TIMER0 CH3 谷底触发 |
| 母线电压 | PB0 / ADC0_IN8，`R1=100k / R3=3.3k`，`Vbus = Vadc × 31.303` |
| CAN0 | PB8 RX / PB9 TX（`GPIO_CAN_PARTIAL_REMAP`），Classic 1 Mbps |
| LED_STA | PC13，低电平亮（LED1 共阳）；正常运行按 ID 闪（十位长闪 + 个位短闪） |
| 按键 KEY | PB1 上拉，按下接地。长按 2 s 改 ID，短按 +1，再长按保存并复位 |
| 时钟 | HXTAL 32 MHz → 112 MHz（`(32 MHz / 2) * 7`） |
| 板温 NTC | PA3，10 kΩ 上拉 + SDNT1608X103F3950FTF（可选焊接；未焊则不上报温度） |
| 预留未用 | PB10/11 USART2，PB6/7 I2C，PA11/12 USB |

PWM 20 kHz 中心对齐；TIMER5 4 kHz 运控。母线电压走 ADC0 规则组（软件触发，约 5 ms）。相电流走 ADC0 注入组（PA0/PA1），由 TIMER0 CH3 在 PWM 谷底后约 2 µs 触发，20 kHz ISR 只读结果、不换通道；CH3 比较输出关闭，不驱动 PA11。板温走 ADC1 规则组（PA3 / IN3，约 100 ms）。

### 上电校准与参数保存

上电加载已保存的角度校准和电机参数。无有效标定时功率桥保持关闭，使用 Rust 上位机的「校准与辨识」页完成试验，详见 [校准、辨识和整定向导](guide/commissioning.md)。

- 在配套固件上，先将电机固定、空载，确认输出轴可连续正反转，使用电流内环并「读取节点」。一键校准（ATN2）按零偏、电阻电感、电流环、编码器、磁链、摩擦齿槽、惯量和外环辨识，结果先暂存，审阅后点击「保存并回读」一次提交。分步诊断保留在命令行。
- 命令行用 `--commission auto --commission-arm`，需要通过后一次保存并回读 173 字时追加 `--commission-save`；仅位置环用 `position`。不加保存选项时这两个命令只报告结果。单独的 `encoder-auto` / `encoder-comp-auto` 验证通过后直接保存编码器参数。上位机只支持当前固件，不兼容早期固件的校准协议。
- 配套 ATN2 默认验收直驱目标 **650、800、1000 mrad/s**，更低速档验收 **350、650、1000 mrad/s**（减速电机按行程和速度预算缩放），可用 `pid` / `pid-low-speed` 基于已保存的编码器和电机参数单独整定。两种范围都要通过双向斜坡、全角、位移差分和位置验收；结果仅覆盖已测工况，不能推断负载、高速或运控模式表现。
- 带摩擦前馈能力的固件可使用正反斜坡估计等效机械参数。模型初值必须通过实测，前馈默认关闭，只有在最低档开关对照有收益且开启后重新通过三档验证和位置验收时才可保存；未得到可信模型时保留实测搜索。
- ATN2 自动整定共用暂存预整定、齿槽学习、三档双向及全角/位置复核；优先复测本机已有且有界的 PI，并保留板卡后备候选。参数记录为 173 字：前 144 字仍是控制和齿槽表，其后是 PRF2 机械参数，摩擦前馈使用参数字 0 的扩展位。从早期固件升级不沿用旧校准，需重新校准、整定后保存。

Flash 末尾四个 2 KB 页从后往前依次为：标定槽 0、参数槽 1、参数槽 0、标定槽 1（布局见 `firmware/Hw/include/nv_layout.h`）。两类记录都按代号写入较旧的一槽，写入中途掉电时，另一槽仍保有上一次的数据。标定记录（V5，48 字节，代号在 CRC 内）保存校准、节点号及机械零点等数据；早期固件写下的标定记录（V1～V4）和 `YCM2` 参数页不再读取，升级后需重新设置节点号并重新校准。内置烧录默认保护这四页；`tools/flash.ps1` 烧录当前工程的 ELF 时按覆盖的页擦写。校准失败时 LED 快闪且 PWM 关闭；成功则 LED 按 Motor ID 闪烁（例如 12 = 1 长 + 2 短）并进入运控。

### 运控与 CAN 协议

4 kHz 按当前 Control Mode 执行：

```text
MOTION:   t_ref = NmToPu(Kd*(v_set - v_act) + Kp*(p_set - p_act) + Torque_Nm)
VELOCITY: t_ref = Kp_v*e_v + Ki_v*∫e_v dt          （积分钳位到 ±V_LIMIT）
POSITION: v_ref = Kp_p*e_p + Ki_p*∫e_p dt - Kd_p*v_act
          v_ref = clamp(v_ref, ±vmax)
          内环同 VELOCITY PI（内环饱和时冻结外环积分）
t_ref = clamp(t_ref, -V_LIMIT, +V_LIMIT)
```

速度观测：校准后电角度 20 kHz 差分，再过 500 Hz 二阶 Butterworth（`CFG_VEL_LPF_HZ`），供 FOC 外推和保护。外环速度是同一拍修正角上的 200 Hz 二阶 PLL，发布积分状态；CRC 失败的帧丢弃，按上次速度外推电角度。

上电默认 `MOTION_MODE`，校准或加载后等待新实时命令恢复 PWM。`SET_CONTROL_MODE` 可在 RUNNING 下切换三模式，切换后关桥、清目标/积分，需再发对应模式的实时命令并确认有效采样后恢复。反馈在有效实时命令之后回 `0x300+ID`；实测电流 `0x400+ID` 只在 `GET_CURRENT_STATE` 请求时返回。

[Motor CAN Protocol V1.0](sdk/protocol/Motor%20CAN%20Protocol%20V1.0.md)，Classic CAN 1 Mbps，**小端**，Motor ID = 1~63（出厂默认 `CFG_NODE_ID` = 1）。`SET_NODE_ID`（`0x200+ID`，Byte0=`0x07`，Byte2=新 ID 1~63）写 Flash 保留校准，旧 ID 回 ACK（Byte6=新 ID）约 20 ms 后复位，上位机收到 ACK 后自动改用新 ID；也可通过 PB1 按键改 ID。

| CAN ID | 方向 | 说明 |
| --- | --- | --- |
| `0x100+ID` | 主机→电机 | Motion Command（Byte0–3 目标位置 `int32` `0.0001 rad/LSB`，Byte4–5 目标速度 `int16` `0.1 rad/s/LSB`，Byte6–7 输出轴力矩前馈 `int16` `0.001 Nm/LSB`） |
| `0x140+ID` | 主机→电机 | Velocity Mode Command |
| `0x180+ID` | 主机↔电机 | Control Gains（MOTION / VELOCITY / POSITION 三组）；`GET_GAINS`（`0x200`，Byte0=`0x21`，Byte2=mode）成功应答同布局 |
| `0x1C0+ID` | 主机→电机 | Position Mode Command |
| `0x080` | 主机→电机 | 固件 1.6 组同步 |
| `0x200+ID` | 主机→电机 | Management：SET_ZERO / CLEAR_FAULT / GET_STATUS / SET_CONTROL_MODE / SET_NODE_ID / SAVE_USER_PARAMS / GET_GAINS，以及 1.5 试验 `0x30`～`0x37`、1.6 组操作 `0x40`～`0x44` |
| `0x280+ID` | 电机→主机 | Command ACK |
| `0x300+ID` | 电机→主机 | Motion Feedback（Byte0–3 当前位置 `int32` `0.0001 rad/LSB` 连续多圈，Byte4–5 当前速度 `int16` `0.1 rad/s/LSB`，Byte6–7 输出轴指令力矩 `int16` `0.001 Nm/LSB` 由 `t_ref` 换算，无转矩传感器） |
| `0x380+ID` | 电机→主机 | Status Response（母线电压实测；NTC 在位时 Byte5–6 为温度，否则为 0） |
| `0x3C0+ID` | 电机→主机 | 固件 1.4 及更早的 Encoder Calibration Report（约 50 ms） |
| `0x400+ID` | 电机→主机 | 电流实测 Id / Iq / Iq_ref / Vq |
| `0x440+ID` | 电机→主机 | 电流配置 |
| `0x480+ID` | 电机→主机 | 固件 1.5 试验应答 |
| `0x540+ID` | 电机→主机 | 固件 1.6 组反馈 |

Gains `0x180+ID` 中 Byte0=Control Mode、Byte1=Sequence：MOTION 为 Kp `0.01 Nm/rad`、Ki=0、Kd `0.001 Nm·s/rad`（输出轴）；VELOCITY 为 Kp `0.001 pu/(rad/s)`、Ki `0.001 pu/rad`、Kd=0；POSITION 为外环 Kp `0.01 s⁻¹`、Ki `0.001 s⁻²`、Kd `0.001`（位置内环共用 VELOCITY PI）。SET 只改 RAM；`SAVE_USER_PARAMS`（`0x200`，Byte0=`0x08`）将速度 Kp/Ki 与位置 Kp/Ki/Kd 写入校准同一 Flash 记录（不存 Motion 增益、模式、目标或零点）。上电仅加载内环及缩放标记匹配的 Vel/Pos；NV V1–V3 旧电压增益在电流内环下不加载，但保留校准、节点和零点。当前电流内环的速度 PI 默认 0，需单独整定，Motion 保持 0。

固件 1.5 起电角度校准通过 Rust 上位机试验协议（`0x30`–`0x37`）完成，旧命令 `START_ENCODER_CALIBRATION`（`0x05`）返回 `INVALID_COMMAND`。新增电流协议：`0x0A SET_INNER_LOOP`、`0x22 GET_CURRENT_CONFIG`、`0x23 GET_CURRENT_STATE`；配置响应 `0x440+ID`，实测响应 `0x400+ID`；状态 Byte7 bit7 为内环，仅在能力 bit3 已确认时解释。

### 调试与注意

- **RTT 调试：** 使用 SEGGER RTT（SWD）。JTAG 已关闭，PA15/PB3/PB4 给 SPI2，不要用 SWO。PB1 为按键（改 CAN ID）。主循环约 200 ms 打印一次 `p/v/t/iq`（输出轴毫弧度；`il` 为内环：0 电压 / 1 电流）。
- **安全与保护：** 当前默认电流内环；三相软件过流阈值 `CFG_I_TRIP_A` 在 `YH_JM` 上为 3.6 A，其他型号默认为 `min(1.5 × CFG_I_MAX_A, 30 A)`。电流采样异常、编码器连续失效、闭环母线失效均会关桥并闩锁故障，软件检测不替代硬件短路保护。换芯片或拆过编码器后必须重校准。Flash 写入、模式切换和故障恢复均清除旧实时指令。具体保护与上板验证步骤见 [电流环说明](guide/current-loop.md)。

## 上位机

上位机在 [`host-rs`](host-rs)，用 Rust 和 egui 写成，Windows、Linux、macOS 都能编译。当前版本 0.4.0，对应固件 1.8。没有参数时打开图形界面，顶部是「电机」「烧录」「校准与辨识」「多轴同步」。上面的电机页截图就是这个程序。JM1 烧录时选择 `YH_JM` 和对应固件镜像（例如 `firmware/YH_JM.bin` 或编译目录中的 `.bin`）；镜像内嵌板卡标识，与所选板卡不符时拒绝烧录。操作、接线和图解见 [host-rs/README.md](host-rs/README.md)，Ubuntu 依赖和 SocketCAN 见 [guide/ubuntu.md](guide/ubuntu.md)，校准步骤见 [guide/commissioning.md](guide/commissioning.md)。本仓库主分支上位机只使用 Motor CAN Protocol V1.0；RS05 / DM4310 联调界面和协议兼容固件见[兼容协议分支](https://github.com/YHorizon-Robot/YHorizon-JM/blob/jm1-motor-protocol-compat/host-rs/README.md)。

```powershell
cargo build --release --locked --manifest-path host-rs/Cargo.toml -p yfoc-host
.\host-rs\target\release\yfoc-host.exe
.\host-rs\target\release\yfoc-host.exe --list-can
.\host-rs\target\release\yfoc-host.exe --interface pcan --channel PCAN_USBBUS1 --scan
.\host-rs\target\release\yfoc-host.exe --interface pcan --channel PCAN_USBBUS1 --id 1 --status
```

```bash
cargo build --release --locked --manifest-path host-rs/Cargo.toml -p yfoc-host
sudo ip link set can0 up type can bitrate 1000000
./host-rs/target/release/yfoc-host --interface socketcan --channel can0 --id 1 --run --pos 0 --vel 10
./tools/run-gui.sh
```

Windows 打开 PCAN 前要安装 [PCAN-Basic](https://www.peak-system.com/PCAN-Basic.239.0.html)，让 `PCANBasic.dll` 能被找到，第二块 USB 适配器一般是 `PCAN_USBBUS2`。Linux 用 SocketCAN 先拉起接口；macOS 用 slcan，通道填 `/dev/cu.usbserial` 或 Windows 上的 `COM3`。`--list-can` 列出当前接口下探测到的通道。

## SDK

[关节电机通信 SDK](sdk/README.md) 0.1.0 给自己的控制程序用。它直接打开 CAN 适配器，访问节点 1～63：查询信息、状态、位置和电流，下发位置、速度和运控，并在固件 1.6 及以上执行 1～16 轴的预装同步轨迹。Python 和 C++17 加载同一份动态库，Rust 直接依赖 `sdk/src/yfoc-motor-sdk`。在仓库根目录构建，动态库生成在 `sdk/lib`：

```powershell
python sdk/build_native.py
```

Python 把 `sdk/python` 加入 `PYTHONPATH`，并保留旁边的 `sdk/lib`。Windows 用 `Bus("pcan", "PCAN_USBBUS1")`，Linux 用 `Bus("socketcan", "can0")`：

```python
from yfoc_motor import Bus

with Bus("socketcan", "can0") as bus:
    sample = bus.feedback(1)
    print(sample.position, sample.velocity)
```

C++ 在自己的 CMake 工程里 `add_subdirectory` 指向 `sdk`，并链接 `yfoc::motor`。Rust 的依赖路径、只读示例和单轴循环见 [Rust API](sdk/src/yfoc-motor-sdk/README.md)。查询、模式、关桥、电流环和 `run_group` 的参数说明都在 [sdk/README.md](sdk/README.md)。Windows 的 PCAN 与上位机相同，需要已安装的 PCAN-Basic；Ubuntu 的依赖和示例见 [guide/ubuntu.md](guide/ubuntu.md)。

## 商业合作

开源许可证允许商用，条件是继续公开受 copyleft 约束的衍生软件和硬件设计。开源版为考虑加工，可用但不保证最优性能和长时间稳定；要量产版请联系我们。

希望在不公开修改的情况下集成、制造或销售，请联系微信 **Yet_Latitude** 另签商业许可。模板见 [`COMMERCIAL-LICENSE.md`](COMMERCIAL-LICENSE.md)。未书面签署的模板不会生效，也不改变开源许可证已经给出的权利。

## 许可证

双许可，详见 [`LICENSE`](LICENSE)。开源许可允许在遵守其义务的前提下商用。商业许可是另外一条路径，只在另行书面签署后生效。

| 内容 | 许可证 | 要点 |
| --- | --- | --- |
| `mechanical/`、`hardware/`、`images/` 及配套项目文档 | [CERN-OHL-S-2.0](LICENSES/CERN-OHL-S-2.0.txt) | 强互惠开源硬件许可。分发产品或修改版设计时，须按 CERN-OHL-S 提供相应设计资料 |
| `firmware/`、`host-rs/`、`sdk/`、`tools/` | [GPLv3](LICENSES/GPL-3.0.txt) | 允许商用；分发衍生软件时须以 GPLv3 提供完整对应源码 |
| 另签 | [商业许可模板](COMMERCIAL-LICENSE.md) | 用于不按上述开源义务闭源使用的情形。联系微信 Yet_Latitude；签署前不生效 |

## 安全

完整免责声明见 [SECURITY.md](SECURITY.md)。关节电机能输出较大力矩；未完成限位、过流和急停验证前，不要在人体附近满功率运行。

## 贡献

见 [CONTRIBUTING.md](CONTRIBUTING.md)。
