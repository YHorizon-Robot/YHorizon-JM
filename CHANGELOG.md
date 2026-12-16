# 变更记录

[中文](CHANGELOG.md) | [English](CHANGELOG.en.md)

## [Unreleased]

- 固件更新到 1.8、Rust 上位机更新到 0.4.0（同步 JM 系列固件与通用上位机/SDK 更新）：
  - 新增 `YH-JM-6006`、`YH-JM-6012`、`YH-JM-4310` 与 `YH_JM2` 固件板卡/电机预设（及 `YH_JM-factory` / `YH_JM2-factory` 工厂预设），并完善 `tools/` 构建/烧录脚本、`tools/gen_protocol.py`、`tools/package_sdk.py` 与 `tests/` 本机回归测试。
  - 新增 173 字 `YCM3` 参数记录（含 `PRF2` 机械参数与 32 点偏心表）、ATN2 一键校准与辨识流水线、主编码器二阶角度补偿、实时指令租约（默认 50 ms）、按板卡限流与 I²t 热保护、静止禁桥电流零点跟踪、`0x4C0+ID` 直接 Iq 指令、`0x24` 驱动诊断帧与上位机镜像板卡标识校验。
- 新增 [YH-JM2（80 系列）机械模型](mechanical/JM2/)，包含整机装配体、WK5515H 子装配体和 24 个零件（不含单独拆出的标准件）的 STEP 文件，并将 `mechanical/` 拆分为 `JM1/` 与 `JM2/` 两个子目录。
- 固件 1.6 起默认电流内环、校准与辨识试验、Classic CAN 上的 1～16 轴组同步
- 用 Rust 上位机 `host-rs` 和通信 SDK 0.1.0 替代原来的 Python `servo_gui` / `servo_host`
- 更新整机规格（直径 58 mm、长度 58 mm、重量 360 g）。套件和量产机按 24 V 交付。32 V 供电下完成 5 N·m 负载运行，持续超过 5 分钟；重复定位误差测得 5 弧分。48 V 水桶负载约 6–8 N·m、峰值超过 10 N·m 为估算。64 V 为改版目标，需更换功率 MOSFET 并验证整板耐压。
- 新增电流环读数图解，说明游标上电定圈的理论范围（输出轴总跨度 3.875 圈）。
- 分列量产开源模型与铨州 CNC 套件模型，注明两套齿轮不能互换。[机械 BOM](mechanical/JM1/bom/README.md) 补充了标准件规格及部分采购链接。
- 补充套件工程图 [`YH-JM工程图 v2.pdf`](mechanical/JM1/asm/YH-JM工程图%20v2.pdf)，以及 [`mechanical/JM1/TFcad/`](mechanical/JM1/TFcad/) 中的负载测试工装和测试工装固定（3D 打印）。

- 更新官网、装配教学、性能测试和购买／查单入口；补充独立配件数量、订单进度及退款功能说明。
- 公开嘉立创 EDA Pro 源工程与装配体 STEP
- 开源许可改为 GPLv3（软件）与 CERN-OHL-S（硬件和项目文档），并提供另行签署的商业许可模板。开源许可证允许在遵守其义务的前提下商用
