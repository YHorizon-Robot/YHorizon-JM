//! Motor CAN Protocol 打包与解包。
//!
//! Classic CAN，标准帧 8 字节，小端。节点号 1..=63，仲裁 ID = 基址 + 节点号。
//! 常量来自 `protocol/yfoc_protocol.toml` 生成的 [`spec`]，与固件共用同一份规格。

mod spec;
pub use spec::*;

/// 租约取几个发送周期。
pub const CMD_LEASE_PERIODS: f64 = 8.0;

/// 已定义的全部警告位。状态帧 Byte7 其余位不是警告。
pub const WARN_DEFINED: u8 = WARN_TEMP | WARN_BUS_VOLTAGE | WARN_CURRENT_LIMIT | WARN_ABS_UNKNOWN;

/// 直接电流指令的软件上限，A。实际限幅还要和设备 `i_limit` 取较小值。
pub const HOST_CURRENT_CAP_A: f64 = 20.0;

/// 力矩指数的合理上限。超过它说明配置页损坏。
const TORQUE_EXP_MAX: u8 = 3;

const FAULT_BITS: &[(u16, &str)] = &[
    (FAULT_OVER_TEMP, "OVER_TEMPERATURE"),
    (FAULT_OVER_CURRENT, "OVER_CURRENT"),
    (FAULT_OVER_VOLTAGE, "OVER_VOLTAGE"),
    (FAULT_UNDER_VOLTAGE, "UNDER_VOLTAGE"),
    (FAULT_ENCODER, "ENCODER_FAULT"),
    (FAULT_STALL_OVERLOAD, "STALL_OVERLOAD"),
    (FAULT_DRIVER, "DRIVER_FAULT"),
    (FAULT_CMD_TIMEOUT, "COMMAND_TIMEOUT"),
    (FAULT_POSITION_ERROR, "POSITION_ERROR"),
    (FAULT_MOTOR_PHASE, "MOTOR_PHASE_FAULT"),
    (FAULT_CURRENT_SENSE, "CURRENT_SAMPLE_FAULT"),
];

/**
 * @brief 运控力矩、运控 Kp/Kd 的实际 LSB 倍率 10^e。
 *
 * e 由电流配置页 2 的 Byte7 给出，随板卡满量程力矩而定。三个量共用同一倍率，
 * 因此 Motion 前馈、反馈力矩和运控增益必须用同一个 `TorqueScale` 编解码。
 */
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorqueScale {
    exponent: u8,
}

impl TorqueScale {
    /// 由配置页上的指数构造。超出范围说明配置页损坏。
    pub fn from_exponent(exponent: u8) -> Result<Self, String> {
        if exponent > TORQUE_EXP_MAX {
            return Err(format!("设备返回的力矩指数 {exponent} 无效"));
        }
        Ok(Self { exponent })
    }

    /// 十进制指数。
    pub fn exponent(self) -> u8 {
        self.exponent
    }

    fn factor(self) -> f64 {
        10f64.powi(i32::from(self.exponent))
    }

    /// 力矩 LSB，输出轴 Nm。
    pub fn torque_lsb(self) -> f64 {
        TORQUE_LSB * self.factor()
    }

    /// 运控 Kp LSB，输出轴 Nm/rad。
    pub fn kp_lsb(self) -> f64 {
        KP_LSB_MOTION * self.factor()
    }

    /// 运控 Kd LSB，输出轴 Nm·s/rad。
    pub fn kd_lsb(self) -> f64 {
        KD_LSB_MOTION * self.factor()
    }

    /// 线上可表示的最大力矩，Nm。
    pub fn torque_max(self) -> f64 {
        I16_MAX * self.torque_lsb()
    }

    /// 线上可表示的最大运控 Kp。
    pub fn kp_max(self) -> f64 {
        U16_MAX * self.kp_lsb()
    }

    /// 线上可表示的最大运控 Kd。
    pub fn kd_max(self) -> f64 {
        U16_MAX * self.kd_lsb()
    }
}

/// 一个节点的标准帧 ID。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ids {
    /// Motion `0x100 + id`。
    pub motion: u32,
    /// Direct Iq `0x4C0 + id`。
    pub iq_cmd: u32,
    /// Velocity `0x140 + id`。
    pub vel: u32,
    /// Gains `0x180 + id`。
    pub gains: u32,
    /// Position `0x1C0 + id`。
    pub pos: u32,
    /// Management `0x200 + id`。
    pub mgmt: u32,
    /// ACK `0x280 + id`。
    pub ack: u32,
    /// Feedback `0x300 + id`。
    pub fb: u32,
    /// Status `0x380 + id`。
    pub status: u32,
    /// Current state `0x400 + id`。
    pub current: u32,
    /// Current config `0x440 + id`。
    pub current_config: u32,
    /// Drive diagnostic `0x580 + id`。
    pub drive_diag: u32,
}

/// 把节点号夹到 1..=63 并生成各帧 ID。
pub fn ids(node_id: u8) -> Ids {
    let nid = node_id.clamp(1, 63) as u32;
    Ids {
        motion: CAN_MOTION + nid,
        iq_cmd: CAN_IQ_CMD + nid,
        vel: CAN_VEL + nid,
        gains: CAN_GAINS + nid,
        pos: CAN_POS + nid,
        mgmt: CAN_MGMT + nid,
        ack: CAN_ACK + nid,
        fb: CAN_FB + nid,
        status: CAN_STATUS + nid,
        current: CAN_CURRENT + nid,
        current_config: CAN_CURRENT_CONFIG + nid,
        drive_diag: CAN_DRIVE_DIAG + nid,
    }
}

/// 标准帧属于哪个节点。扩展帧或节点号不在 1..=63 时返回 `None`。
pub fn node_of(arbitration_id: u32) -> Option<u8> {
    if arbitration_id > 0x7FF {
        return None;
    }
    let node = (arbitration_id & 0x3F) as u8;
    if (1..=63).contains(&node) {
        Some(node)
    } else {
        None
    }
}

/// 主机发出的实时控制帧（Motion / Velocity / Position / Direct Iq）。
pub fn is_realtime(arbitration_id: u32) -> bool {
    let base = arbitration_id & !0x3F;
    matches!(base, CAN_MOTION | CAN_VEL | CAN_POS | CAN_IQ_CMD)
}

/// 电机上行帧种类。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RxKind {
    /// `0x180` 增益读回。
    Gains,
    /// `0x280` 命令 ACK。
    Ack,
    /// `0x300` 运动反馈。
    Feedback,
    /// `0x380` 状态。
    Status,
    /// `0x400` 电流实测。
    Current,
    /// `0x440` 电流配置。
    CurrentConfig,
}

/// 由仲裁 ID 判断上行帧种类。
pub fn rx_kind(arbitration_id: u32) -> Option<RxKind> {
    match arbitration_id & !0x3F {
        CAN_GAINS => Some(RxKind::Gains),
        CAN_ACK => Some(RxKind::Ack),
        CAN_FB => Some(RxKind::Feedback),
        CAN_STATUS => Some(RxKind::Status),
        CAN_CURRENT => Some(RxKind::Current),
        CAN_CURRENT_CONFIG => Some(RxKind::CurrentConfig),
        _ => None,
    }
}

/// 外环模式名称。未知值返回十六进制。
pub fn mode_name(mode: u8) -> String {
    match mode {
        MODE_MOTION => "MOTION".into(),
        MODE_VELOCITY => "VELOCITY".into(),
        MODE_POSITION => "POSITION".into(),
        other => format!("0x{other:02X}"),
    }
}

/// 设备状态名称。
pub fn state_name(state: u8) -> String {
    match state {
        STATE_DISABLED => "DISABLED".into(),
        STATE_READY => "READY".into(),
        STATE_RUNNING => "RUNNING".into(),
        STATE_FAULT => "FAULT".into(),
        STATE_CALIBRATING => "CALIBRATING".into(),
        other => format!("0x{other:02X}"),
    }
}

/// ACK 结果名称。
pub fn result_name(result: u8) -> String {
    match result {
        RES_OK => "OK".into(),
        RES_INVALID_COMMAND => "INVALID_COMMAND".into(),
        RES_INVALID_STATE => "INVALID_STATE".into(),
        RES_OUT_OF_RANGE => "PARAMETER_OUT_OF_RANGE".into(),
        RES_FAULT_ACTIVE => "FAULT_ACTIVE".into(),
        RES_BUSY => "BUSY".into(),
        RES_INTERNAL_ERROR => "INTERNAL_ERROR".into(),
        other => format!("0x{other:02X}"),
    }
}

/// 管理命令名称。
pub fn cmd_name(cmd: u8) -> String {
    match cmd {
        CMD_DISABLE => "DISABLE".into(),
        CMD_SET_ZERO => "SET_ZERO".into(),
        CMD_CLEAR_FAULT => "CLEAR_FAULT".into(),
        CMD_SET_MODE => "SET_CONTROL_MODE".into(),
        CMD_SET_NODE_ID => "SET_NODE_ID".into(),
        CMD_SAVE_USER_PARAMS => "SAVE_USER_PARAMS".into(),
        CMD_GET_DEVICE_INFO => "GET_DEVICE_INFO".into(),
        CMD_SET_INNER_LOOP => "SET_INNER_LOOP".into(),
        CMD_SET_CMD_TIMEOUT => "SET_CMD_TIMEOUT".into(),
        CMD_GET_STATUS => "GET_STATUS".into(),
        CMD_GET_FEEDBACK => "GET_FEEDBACK".into(),
        CMD_SET_GAINS => "SET_GAINS".into(),
        CMD_GET_GAINS => "GET_GAINS".into(),
        CMD_GET_CURRENT_CONFIG => "GET_CURRENT_CONFIG".into(),
        CMD_GET_CURRENT_STATE => "GET_CURRENT_STATE".into(),
        CMD_GET_DRIVE_DIAG => "GET_DRIVE_DIAG".into(),
        other => format!("0x{other:02X}"),
    }
}

/// 内环名称。
pub fn inner_loop_name(inner: u8) -> &'static str {
    match inner {
        INNER_LOOP_VOLTAGE => "VOLTAGE",
        INNER_LOOP_CURRENT => "CURRENT",
        _ => "UNKNOWN",
    }
}

/// 板卡号名称。
pub fn board_name(board_id: u8) -> String {
    match board_id {
        BOARD_YH_JM => "YH_JM".into(),
        BOARD_YH_JM2 => "YH_JM2".into(),
        BOARD_YH_ESC_G4 => "YH_ESC_G4".into(),
        other => format!("board {other}"),
    }
}

/// 故障位名称。无故障返回 `NONE`，有未知位时以十六进制附在后面。
pub fn fault_name(fault: u16) -> String {
    if fault == 0 {
        return "NONE".into();
    }
    let mut names: Vec<String> = FAULT_BITS
        .iter()
        .filter(|(bit, _)| fault & bit != 0)
        .map(|(_, name)| (*name).to_string())
        .collect();
    let known = FAULT_BITS.iter().fold(0u16, |acc, (bit, _)| acc | bit);
    if fault & !known != 0 {
        names.push(format!("0x{:04X}", fault & !known));
    }
    names.join(",")
}

/**
 * @brief 警告位名称。只解释 `WARN_DEFINED` 内的位，无警告返回 `NONE`。
 */
pub fn warn_name(warn: u8) -> String {
    let warn = warn & WARN_DEFINED;
    if warn == 0 {
        return "NONE".into();
    }
    let mut names: Vec<String> = Vec::new();
    if warn & WARN_TEMP != 0 {
        names.push("MOTOR_TEMPERATURE_WARNING".into());
    }
    if warn & WARN_BUS_VOLTAGE != 0 {
        names.push("BUS_VOLTAGE_WARNING".into());
    }
    if warn & WARN_CURRENT_LIMIT != 0 {
        names.push("CURRENT_LIMIT_ACTIVE".into());
    }
    if warn & WARN_ABS_UNKNOWN != 0 {
        names.push("ABS_POSITION_UNKNOWN".into());
    }
    names.join(",")
}

fn clamp_i16(v: i64) -> i16 {
    v.clamp(i16::MIN as i64, i16::MAX as i64) as i16
}

fn clamp_u16(v: i64) -> u16 {
    v.clamp(0, u16::MAX as i64) as u16
}

fn round_i64(v: f64) -> i64 {
    v.round() as i64
}

/// Motion 命令：位置 int32、速度 int16、输出轴力矩 int16（`scale.torque_lsb()`）。
pub fn pack_motion(pos: f64, vel: f64, torque_nm: f64, scale: TorqueScale) -> [u8; 8] {
    let pos_raw = round_i64(pos / POS_LSB).clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    let vel_raw = clamp_i16(round_i64(vel / VEL_LSB));
    let torque_nm = torque_nm.clamp(-scale.torque_max(), scale.torque_max());
    let ff_raw = clamp_i16(round_i64(torque_nm / scale.torque_lsb()));
    let mut data = [0u8; 8];
    data[0..4].copy_from_slice(&pos_raw.to_le_bytes());
    data[4..6].copy_from_slice(&vel_raw.to_le_bytes());
    data[6..8].copy_from_slice(&ff_raw.to_le_bytes());
    data
}

/// 速度模式命令。后 4 字节为 0。
pub fn pack_velocity(vel: f64) -> [u8; 8] {
    let vel_raw = round_i64(vel / VEL_LSB).clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    let mut data = [0u8; 8];
    data[0..4].copy_from_slice(&vel_raw.to_le_bytes());
    data
}

/// 位置模式命令：目标位置与最大速度。
pub fn pack_position(pos: f64, max_vel: f64) -> [u8; 8] {
    let pos_raw = round_i64(pos / POS_LSB).clamp(i32::MIN as i64, i32::MAX as i64) as i32;
    let max_raw = round_i64(max_vel.abs() / VEL_LSB).clamp(0, u32::MAX as i64) as u32;
    let mut data = [0u8; 8];
    data[0..4].copy_from_slice(&pos_raw.to_le_bytes());
    data[4..8].copy_from_slice(&max_raw.to_le_bytes());
    data
}

/// 各模式增益的 LSB：(Kp, Ki, Kd)。Motion 的 Ki、速度模式的 Kd 不使用。
fn gain_lsbs(mode: u8, scale: TorqueScale) -> (f64, f64, f64) {
    match mode {
        MODE_MOTION => (scale.kp_lsb(), 0.0, scale.kd_lsb()),
        MODE_VELOCITY => (KP_LSB_VEL, KI_LSB_VEL, 0.0),
        _ => (KP_LSB_POS, KI_LSB_POS, KD_LSB_POS),
    }
}

fn encode_gain(value: f64, lsb: f64) -> u16 {
    if lsb > 0.0 {
        clamp_u16(round_i64(value / lsb))
    } else {
        0
    }
}

/// 增益帧。Motion 强制 Ki=0，速度模式强制 Kd=0。
pub fn pack_gains(mode: u8, seq: u8, kp: f64, ki: f64, kd: f64, scale: TorqueScale) -> [u8; 8] {
    let (kp_lsb, ki_lsb, kd_lsb) = gain_lsbs(mode, scale);
    let mut data = [0u8; 8];
    data[0] = mode;
    data[1] = seq;
    data[2..4].copy_from_slice(&encode_gain(kp, kp_lsb).to_le_bytes());
    data[4..6].copy_from_slice(&encode_gain(ki, ki_lsb).to_le_bytes());
    data[6..8].copy_from_slice(&encode_gain(kd, kd_lsb).to_le_bytes());
    data
}

/// 解出的增益。
#[derive(Clone, Debug, PartialEq)]
pub struct Gains {
    /// 模式字节。
    pub mode: u8,
    /// 模式名称。
    pub mode_name: String,
    /// 序号。
    pub seq: u8,
    /// Kp，单位随模式变化。
    pub kp: f64,
    /// Ki。Motion 恒为 0。
    pub ki: f64,
    /// Kd。速度模式恒为 0。
    pub kd: f64,
}

/// 解析 8 字节增益帧。
pub fn unpack_gains(data: &[u8; 8], scale: TorqueScale) -> Gains {
    let mode = data[0];
    let (kp_lsb, ki_lsb, kd_lsb) = gain_lsbs(mode, scale);
    Gains {
        mode,
        mode_name: mode_name(mode),
        seq: data[1],
        kp: f64::from(u16::from_le_bytes([data[2], data[3]])) * kp_lsb,
        ki: f64::from(u16::from_le_bytes([data[4], data[5]])) * ki_lsb,
        kd: f64::from(u16::from_le_bytes([data[6], data[7]])) * kd_lsb,
    }
}

/// 管理帧。`arg` 写入 Byte2，其余为 0。
pub fn pack_mgmt(cmd: u8, seq: u8, arg: u8) -> [u8; 8] {
    let mut data = [0u8; 8];
    data[0] = cmd;
    data[1] = seq;
    data[2] = arg;
    data
}

/// `SET_CMD_TIMEOUT` 帧。
pub fn pack_cmd_timeout(seq: u8, ms: u16) -> [u8; 8] {
    let mut data = [0u8; 8];
    data[0] = CMD_SET_CMD_TIMEOUT;
    data[1] = seq;
    data[2..4].copy_from_slice(&ms.to_le_bytes());
    data
}

/**
 * @brief 按实时帧发送频率给出租约：[`CMD_LEASE_PERIODS`] 个周期，不低于下限。
 *
 * 频率过低、租约超过上限时返回错误，调用方应提高发送频率。
 */
pub fn lease_ms_for_rate(rate_hz: f64) -> Result<u16, String> {
    if !(rate_hz.is_finite() && rate_hz > 0.0) {
        return Err("发送频率无效".into());
    }
    let ms = (CMD_LEASE_PERIODS * 1000.0 / rate_hz).ceil();
    if ms > f64::from(CMD_LEASE_MS_MAX) {
        let min_hz = CMD_LEASE_PERIODS * 1000.0 / f64::from(CMD_LEASE_MS_MAX);
        return Err(format!("实时帧频率须不低于 {min_hz} Hz"));
    }
    Ok((ms as u16).max(CMD_LEASE_MS_MIN))
}

/// 运动反馈。`torque` 是运控指令换算的输出轴力矩，不是实测转矩。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Feedback {
    /// 多圈位置，rad。
    pub pos: f64,
    /// 速度，rad/s。
    pub vel: f64,
    /// 输出轴指令力矩，Nm。
    pub torque: f64,
}

/**
 * @brief 解析运动反馈中与力矩倍率无关的位置和速度。
 * @return (位置 rad, 速度 rad/s)
 */
pub fn unpack_feedback_motion(data: &[u8; 8]) -> (f64, f64) {
    let pos_raw = i32::from_le_bytes([data[0], data[1], data[2], data[3]]);
    let vel_raw = i16::from_le_bytes([data[4], data[5]]);
    (f64::from(pos_raw) * POS_LSB, f64::from(vel_raw) * VEL_LSB)
}

/// 解析运动反馈。
pub fn unpack_feedback(data: &[u8; 8], scale: TorqueScale) -> Feedback {
    let (pos, vel) = unpack_feedback_motion(data);
    let torque_raw = i16::from_le_bytes([data[6], data[7]]);
    Feedback { pos, vel, torque: f64::from(torque_raw) * scale.torque_lsb() }
}

/// 命令 ACK。
#[derive(Clone, Debug, PartialEq)]
pub struct Ack {
    /// 被应答的命令。
    pub cmd: u8,
    /// 命令名称。
    pub cmd_name: String,
    /// 序号。
    pub seq: u8,
    /// 结果码，0 为成功。
    pub result: u8,
    /// 结果名称。
    pub result_name: String,
    /// 设备状态。
    pub state: u8,
    /// 状态名称。
    pub state_name: String,
    /// 故障位。
    pub fault: u16,
    /// 故障名称。
    pub fault_name: String,
    /// `SET_NODE_ID` 成功时的新节点号。
    pub new_id: u8,
}

/// 解析 ACK。
pub fn unpack_ack(data: &[u8; 8]) -> Ack {
    let cmd = data[0];
    let result = data[2];
    let state = data[3];
    let fault = u16::from_le_bytes([data[4], data[5]]);
    Ack {
        cmd,
        cmd_name: cmd_name(cmd),
        seq: data[1],
        result,
        result_name: result_name(result),
        state,
        state_name: state_name(state),
        fault,
        fault_name: fault_name(fault),
        new_id: data[6],
    }
}

/// `GET_DEVICE_INFO` 基本页的成功应答。
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DeviceInfo {
    /// 序号。
    pub seq: u8,
    /// 结果码。
    pub result: u8,
    /// 板卡号。
    pub board_id: u8,
    /// 板卡名称。
    pub board_name: String,
    /// 能力字节。
    pub caps: u8,
    /// 第二编码器。
    pub encoder2: bool,
    /// 电流采样硬件。
    pub current: bool,
    /// 工厂固件。
    pub factory: bool,
    /// 电流内环可用。
    pub current_loop: bool,
    /// 上电探测到 NTC，状态帧温度字段有效。
    pub temp_sensor: bool,
    /// 支持试验与整定接口。
    pub commission: bool,
    /// 固件主版本。
    pub fw_major: u8,
    /// 固件次版本。
    pub fw_minor: u8,
}

/// 解析设备信息基本页。调用方应先确认这是成功的 `GET_DEVICE_INFO` ACK。
pub fn unpack_device_info(data: &[u8; 8]) -> DeviceInfo {
    let board_id = data[4];
    let caps = data[5];
    DeviceInfo {
        seq: data[1],
        result: data[2],
        board_id,
        board_name: board_name(board_id),
        caps,
        encoder2: caps & CAP_ENCODER2 != 0,
        current: caps & CAP_CURRENT != 0,
        factory: caps & CAP_FACTORY != 0,
        current_loop: caps & CAP_CURRENT_LOOP != 0,
        temp_sensor: caps & CAP_TEMP_SENSOR != 0,
        commission: caps & CAP_COMMISSION != 0,
        fw_major: data[6],
        fw_minor: data[7],
    }
}

/// `GET_DEVICE_INFO` 扩展页：可选功能。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ExtCaps {
    /// 多轴同步运动。
    pub sync: bool,
}

/// 解析设备信息扩展页。调用方应先确认这是成功的 `GET_DEVICE_INFO` ACK。
pub fn unpack_ext_caps(data: &[u8; 8]) -> ExtCaps {
    let bits = u32::from(data[4]);
    ExtCaps { sync: bits & XCAP_SYNC != 0 }
}

/// 状态应答。
#[derive(Clone, Debug, PartialEq)]
pub struct Status {
    /// 状态字节。
    pub state: u8,
    /// 状态名称。
    pub state_name: String,
    /// 故障位。
    pub fault: u16,
    /// 故障名称。
    pub fault_name: String,
    /// 母线电压，V。
    pub vbus: f64,
    /// 温度，°C。无 NTC 时为 0。
    pub temp: f64,
    /// 外环模式。
    pub mode: u8,
    /// 模式名称。
    pub mode_name: String,
    /// 内环。
    pub inner_loop: u8,
    /// 内环名称。
    pub inner_loop_name: String,
    /// 警告位，Byte7 中 `WARN_DEFINED` 部分。
    pub warn: u8,
}

/// 解析状态。
pub fn unpack_status(data: &[u8; 8]) -> Status {
    let state = data[0];
    let fault = u16::from_le_bytes([data[1], data[2]]);
    let byte7 = data[7];
    let mode = (byte7 >> STATUS_MODE_SHIFT) & STATUS_MODE_MASK;
    let inner = (byte7 >> STATUS_INNER_SHIFT) & 1;
    Status {
        state,
        state_name: state_name(state),
        fault,
        fault_name: fault_name(fault),
        vbus: f64::from(u16::from_le_bytes([data[3], data[4]])) * VBUS_LSB,
        temp: f64::from(i16::from_le_bytes([data[5], data[6]])) * TEMP_LSB,
        mode,
        mode_name: mode_name(mode),
        inner_loop: inner,
        inner_loop_name: inner_loop_name(inner).into(),
        warn: byte7 & WARN_DEFINED,
    }
}

/// 一页电流配置。页 0 是限幅与带宽，页 1 是 PI，页 2 是转矩常数、减速比与力矩指数。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurrentConfigPage {
    /// 页号。
    pub page: u8,
    /// 序号。
    pub seq: u8,
    /// 电流限幅，A。仅页 0。
    pub i_limit: Option<f64>,
    /// 标幺限幅，pu。仅页 0。
    pub v_limit: Option<f64>,
    /// 带宽，Hz。仅页 0。
    pub bandwidth_hz: Option<u16>,
    /// Kp，V/A。仅页 1。
    pub kp: Option<f64>,
    /// Ki，V/(A·s)。仅页 1。
    pub ki: Option<f64>,
    /// 电流环频率，Hz。仅页 1。
    pub loop_hz: Option<u16>,
    /// 转矩常数，Nm/A。仅页 2。
    pub kt: Option<f64>,
    /// 减速比。仅页 2。
    pub gear: Option<f64>,
    /// 页 2 Byte6 bit0，支持独立的 Iq 指令。
    pub direct_iq: Option<bool>,
    /// 页 2 Byte7，运控力矩与增益的十进制指数。
    pub torque_exp: Option<u8>,
}

/// 解析电流配置页。未知页返回错误。
pub fn unpack_current_config(data: &[u8; 8]) -> Result<CurrentConfigPage, String> {
    let page = data[0];
    let seq = data[1];
    let a = f64::from(u16::from_le_bytes([data[2], data[3]]));
    let b = f64::from(u16::from_le_bytes([data[4], data[5]]));
    let c = u16::from_le_bytes([data[6], data[7]]);
    let base = CurrentConfigPage { page, seq, ..CurrentConfigPage::default() };
    match page {
        0 => Ok(CurrentConfigPage {
            i_limit: Some(a * CURRENT_LSB),
            v_limit: Some(b * VOLT_PU_LSB),
            bandwidth_hz: Some(c),
            ..base
        }),
        1 => Ok(CurrentConfigPage {
            kp: Some(a * CUR_KP_LSB),
            ki: Some(b * CUR_KI_LSB),
            loop_hz: Some(c),
            ..base
        }),
        2 => Ok(CurrentConfigPage {
            kt: Some(a * KT_LSB),
            gear: Some(b * GEAR_LSB),
            direct_iq: Some(data[6] & 1 != 0),
            torque_exp: Some(data[CURRENT_CONFIG_TORQUE_EXP_BYTE]),
            ..base
        }),
        other => Err(format!("Unknown current configuration page {other}")),
    }
}

/// 电流实测与指令。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CurrentState {
    /// 实测 Id，A。
    pub id: f64,
    /// 实测 Iq，A。
    pub iq: f64,
    /// 指令 Iq，A。有符号，以本帧为准。
    pub iq_ref: f64,
    /// PI 输出 Vq，pu。
    pub vq: f64,
}

/// 驱动诊断：主编码器与电压输出的最近值。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DriveDiag {
    /// 主编码器最近一次有效的原始读数。
    pub encoder_raw: u16,
    /// 最近的 Vd 输出指令，pu。
    pub vd: f64,
    /// 最近的 Vq 输出指令，pu。
    pub vq: f64,
    /// 上电以来 PWM 节拍里主编码器读数无效的次数，满 65536 回绕。
    pub encoder_rejected: u16,
}

/// 解析驱动诊断帧。
pub fn unpack_drive_diag(data: &[u8; 8]) -> DriveDiag {
    let half = |i: usize| [data[i], data[i + 1]];
    DriveDiag {
        encoder_raw: u16::from_le_bytes(half(0)),
        vd: f64::from(i16::from_le_bytes(half(2))) * VOLT_PU_LSB,
        vq: f64::from(i16::from_le_bytes(half(4))) * VOLT_PU_LSB,
        encoder_rejected: u16::from_le_bytes(half(6)),
    }
}

/// 解析电流实测帧。
pub fn unpack_current_state(data: &[u8; 8]) -> CurrentState {
    let word = |i: usize| f64::from(i16::from_le_bytes([data[i], data[i + 1]]));
    CurrentState {
        id: word(0) * CURRENT_LSB,
        iq: word(2) * CURRENT_LSB,
        iq_ref: word(4) * CURRENT_LSB,
        vq: word(6) * VOLT_PU_LSB,
    }
}

/// 已收齐的电流配置，供换算与界面使用。
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CurrentConfig {
    /// 电流限幅，A。
    pub i_limit: Option<f64>,
    /// 标幺限幅，pu。
    pub v_limit: Option<f64>,
    /// 带宽，Hz。
    pub bandwidth_hz: Option<u16>,
    /// Kp，V/A。
    pub kp: Option<f64>,
    /// Ki，V/(A·s)。
    pub ki: Option<f64>,
    /// 环频率，Hz。
    pub loop_hz: Option<u16>,
    /// 转矩常数，Nm/A。
    pub kt: Option<f64>,
    /// 减速比。
    pub gear: Option<f64>,
    /// 页 2 Byte6 bit0，支持独立的 Iq 指令。
    pub direct_iq: Option<bool>,
    /// 页 2 Byte7，运控力矩与增益的十进制指数。
    pub torque_exp: Option<u8>,
}

impl CurrentConfig {
    /// 合并一页配置。
    pub fn apply_page(&mut self, page: &CurrentConfigPage) {
        fn take<T: Copy>(dst: &mut Option<T>, src: Option<T>) {
            if src.is_some() {
                *dst = src;
            }
        }
        take(&mut self.i_limit, page.i_limit);
        take(&mut self.v_limit, page.v_limit);
        take(&mut self.bandwidth_hz, page.bandwidth_hz);
        take(&mut self.kp, page.kp);
        take(&mut self.ki, page.ki);
        take(&mut self.loop_hz, page.loop_hz);
        take(&mut self.kt, page.kt);
        take(&mut self.gear, page.gear);
        take(&mut self.direct_iq, page.direct_iq);
        take(&mut self.torque_exp, page.torque_exp);
    }

    /// 页 0 是否到了，可以计算 A/pu。
    pub fn has_scale(&self) -> bool {
        self.i_limit.is_some() && self.v_limit.is_some()
    }

    /// 运控力矩与增益的编码倍率。页 2 未读时返回错误。
    pub fn torque_scale(&self) -> Result<TorqueScale, String> {
        TorqueScale::from_exponent(self.torque_exp.ok_or("尚未读取设备力矩指数（电流配置页 2）")?)
    }
}

/// 该设备的 A/pu。只在配置页 0 有效之后可用。
pub fn current_scale(config: Option<&CurrentConfig>) -> Result<f64, String> {
    let config = config.ok_or("尚未读取设备电流配置")?;
    let limit = config.i_limit.unwrap_or(0.0);
    let voltage_limit = config.v_limit.unwrap_or(0.0);
    if !(limit.is_finite() && voltage_limit.is_finite() && limit > 0.0 && voltage_limit > 0.0 && voltage_limit <= 1.0)
    {
        return Err("设备返回的电流配置无效".into());
    }
    Ok(limit / voltage_limit)
}

/// 编码直接 Iq，零电流也使用本帧。只有固件明确支持时才能发送。
pub fn pack_direct_iq(amps: f64, config: Option<&CurrentConfig>) -> Result<[u8; 8], String> {
    if config.and_then(|cfg| cfg.direct_iq) != Some(true) {
        return Err("设备未声明独立 Iq 指令能力".into());
    }
    validate_current_amps(amps, config)?;
    let mut data = [0; 8];
    data[..2].copy_from_slice(&((amps / CURRENT_LSB).round() as i16).to_le_bytes());
    Ok(data)
}

/// 根据电机参数估算等效输出轴力矩。发送直接 Iq 使用 `pack_direct_iq`。电流限幅与 `current_command_to_pu` 相同，再乘转矩常数和减速比。
pub fn current_command_to_nm(amperes: f64, config: Option<&CurrentConfig>) -> Result<f64, String> {
    let _pu = current_command_to_pu(amperes, config)?;
    let config = config.ok_or("尚未读取设备电流配置")?;
    let kt = config.kt.unwrap_or(0.0);
    let gear = config.gear.unwrap_or(0.0);
    if !(kt.is_finite() && gear.is_finite() && kt > 0.0 && gear > 0.0) {
        return Err("设备返回的转矩常数或减速比无效".into());
    }
    Ok(amperes * kt * gear)
}

/// 把安培指令换成 Motion 前馈 pu。允许范围是设备限幅与 `HOST_CURRENT_CAP_A` 的较小值。
pub fn current_command_to_pu(amperes: f64, config: Option<&CurrentConfig>) -> Result<f64, String> {
    let scale = current_scale(config)?;
    validate_current_amps(amperes, config)?;
    Ok(amperes / scale)
}

fn validate_current_amps(amperes: f64, config: Option<&CurrentConfig>) -> Result<(), String> {
    let rated = config.and_then(|c| c.i_limit).ok_or("尚未读取设备电流上限")?;
    if !rated.is_finite() || rated <= 0.0 {
        return Err("设备返回的电流上限无效".into());
    }
    let limit = rated.min(HOST_CURRENT_CAP_A);
    if !amperes.is_finite() || amperes.abs() > limit {
        return Err(format!("电流指令须在 ±{limit} A 内"));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn pack_config(page: u8, seq: u8, a: u16, b: u16, c: u16) -> [u8; 8] {
        let mut data = [0u8; 8];
        data[0] = page;
        data[1] = seq;
        data[2..4].copy_from_slice(&a.to_le_bytes());
        data[4..6].copy_from_slice(&b.to_le_bytes());
        data[6..8].copy_from_slice(&c.to_le_bytes());
        data
    }

    fn unit() -> TorqueScale {
        TorqueScale::from_exponent(0).unwrap()
    }

    #[test]
    fn config_pages_and_nondefault_scale() {
        let mut config = CurrentConfig::default();
        config.apply_page(&unpack_current_config(&pack_config(0, 17, 2000, 5000, 500)).unwrap());
        config.apply_page(&unpack_current_config(&pack_config(1, 18, 7477, 8106, 20000)).unwrap());
        assert_eq!(config.i_limit, Some(2.0));
        assert_eq!(config.kp, Some(7.477));
        assert_eq!(config.ki, Some(16212.0));
        assert_eq!(current_scale(Some(&config)).unwrap(), 4.0);
        assert_eq!(current_command_to_pu(1.0, Some(&config)).unwrap(), 0.25);
        assert!(config.torque_scale().is_err());
        config.apply_page(&unpack_current_config(&pack_config(2, 19, 200, 100, 0x0101)).unwrap());
        assert_eq!(config.kt, Some(0.2));
        assert_eq!(config.gear, Some(1.0));
        assert_eq!(config.torque_exp, Some(1));
        let scale = config.torque_scale().unwrap();
        let data = pack_motion(0.0, 0.0, current_command_to_nm(-1.0, Some(&config)).unwrap(), scale);
        assert_eq!(i16::from_le_bytes([data[6], data[7]]), -20);
        assert!((unpack_feedback(&data, scale).torque + 0.2).abs() < 1e-12);
    }

    #[test]
    fn torque_scale_applies_to_torque_and_motion_gains_only() {
        let ten = TorqueScale::from_exponent(1).unwrap();
        assert!(TorqueScale::from_exponent(4).is_err());
        assert!((ten.torque_max() - 327.67).abs() < 1e-9);
        let motion = pack_gains(MODE_MOTION, 3, 50.0, 9.0, 2.0, ten);
        assert_eq!(&motion[2..], &[0xF4, 0x01, 0, 0, 0xC8, 0x00]);
        let back = unpack_gains(&motion, ten);
        assert!((back.kp - 50.0).abs() < 1e-9 && back.ki == 0.0 && (back.kd - 2.0).abs() < 1e-9);
        let pos = pack_gains(MODE_POSITION, 4, 20.0, 0.5, 1.25, ten);
        assert_eq!(pos, pack_gains(MODE_POSITION, 4, 20.0, 0.5, 1.25, unit()));
        assert_eq!(pack_gains(MODE_VELOCITY, 5, 0.1, 0.2, 9.0, ten)[6..], [0, 0]);
    }

    #[test]
    fn direct_iq_uses_signed_milliamps_and_advertised_capability() {
        let mut config = CurrentConfig::default();
        config.apply_page(&unpack_current_config(&pack_config(0, 1, 2000, 4500, 500)).unwrap());
        assert!(pack_direct_iq(0.0, Some(&config)).is_err());
        for flags in [0, 2, 1] {
            config.apply_page(&unpack_current_config(&pack_config(2, 2, 0, 0, flags)).unwrap());
            assert_eq!(pack_direct_iq(0.0, Some(&config)).is_ok(), flags == 1);
        }
        assert_eq!(pack_direct_iq(-0.125, Some(&config)).unwrap(), [0x83, 0xff, 0, 0, 0, 0, 0, 0]);
        assert_eq!(pack_direct_iq(0.0, Some(&config)).unwrap(), [0; 8]);
        assert_eq!(&pack_direct_iq(2.0, Some(&config)).unwrap()[..2], &2000i16.to_le_bytes());
        for amps in [2.001, -2.001, f64::NAN, f64::INFINITY] {
            assert!(pack_direct_iq(amps, Some(&config)).is_err());
        }
        assert_eq!(ids(63).iq_cmd, 0x4ff);
        assert!(is_realtime(ids(1).iq_cmd));
    }

    #[test]
    fn unknown_invalid_config_and_limits() {
        for config in [None, Some(CurrentConfig::default())] {
            assert!(current_command_to_pu(1.0, config.as_ref()).is_err());
        }
        let mut bad = CurrentConfig {
            i_limit: Some(5.0),
            v_limit: Some(0.0),
            ..CurrentConfig::default()
        };
        assert!(current_command_to_pu(1.0, Some(&bad)).is_err());
        bad.i_limit = Some(f64::NAN);
        bad.v_limit = Some(0.5);
        assert!(current_command_to_pu(1.0, Some(&bad)).is_err());

        for (amps, limit) in [(2.001, 2.0), (10.001, 10.0), (f64::NAN, 5.0), (f64::INFINITY, 5.0)] {
            let config = CurrentConfig {
                i_limit: Some(limit),
                v_limit: Some(0.5),
                ..CurrentConfig::default()
            };
            assert!(current_command_to_pu(amps, Some(&config)).is_err());
        }
        let ten = CurrentConfig {
            i_limit: Some(10.0),
            v_limit: Some(0.5),
            ..CurrentConfig::default()
        };
        assert_eq!(current_command_to_pu(10.0, Some(&ten)).unwrap(), 0.5);
    }

    #[test]
    fn signed_current_telemetry() {
        let mut data = [0u8; 8];
        data[0..2].copy_from_slice(&(-1234i16).to_le_bytes());
        data[2..4].copy_from_slice(&2345i16.to_le_bytes());
        data[4..6].copy_from_slice(&(-5000i16).to_le_bytes());
        data[6..8].copy_from_slice(&(-1234i16).to_le_bytes());
        let result = unpack_current_state(&data);
        assert_eq!(result.id, -1.234);
        assert_eq!(result.iq, 2.345);
        assert_eq!(result.iq_ref, -5.0);
        assert!((result.vq - -0.1234).abs() < 1e-12);
    }

    #[test]
    fn command_lease_follows_send_rate() {
        assert_eq!(pack_cmd_timeout(7, 0x0123), [CMD_SET_CMD_TIMEOUT, 7, 0x23, 0x01, 0, 0, 0, 0]);
        assert_eq!(lease_ms_for_rate(200.0).unwrap(), 40);
        assert_eq!(lease_ms_for_rate(1000.0).unwrap(), CMD_LEASE_MS_MIN);
        assert_eq!(lease_ms_for_rate(8.0).unwrap(), CMD_LEASE_MS_MAX);
        assert!(lease_ms_for_rate(7.9).is_err());
        assert!(lease_ms_for_rate(f64::NAN).is_err());
        assert!(fault_name(FAULT_CMD_TIMEOUT).contains("COMMAND_TIMEOUT"));
    }

    #[test]
    fn device_info_pages() {
        let basic = unpack_device_info(&[9, 1, 0, 2, 1, 0xCB, 1, 9]);
        assert!(basic.current_loop && basic.temp_sensor && basic.commission && !basic.factory);
        assert_eq!(unpack_ext_caps(&[9, 1, 0, 2, 1, 0, 0, 0]), ExtCaps { sync: true });
        assert_eq!(unpack_ext_caps(&[9, 1, 0, 2, 0, 0, 0, 0]), ExtCaps { sync: false });
    }

    #[test]
    fn fault_and_warning_names() {
        assert!(fault_name(FAULT_CURRENT_SENSE).contains("CURRENT_SAMPLE_FAULT"));
        assert_eq!(fault_name(FAULT_OVER_CURRENT | 0x400), "OVER_CURRENT,0x0400");
        let mut frame = [0u8; 8];
        frame[0] = STATE_RUNNING;
        frame[7] = 0x80 | 0x20 | WARN_TEMP | WARN_ABS_UNKNOWN;
        let status = unpack_status(&frame);
        assert_eq!(status.warn, WARN_TEMP | WARN_ABS_UNKNOWN);
        assert_eq!(status.mode, MODE_VELOCITY);
        assert_eq!(status.inner_loop, INNER_LOOP_CURRENT);
        assert_eq!(warn_name(0), "NONE");
        assert_eq!(warn_name(status.warn), "MOTOR_TEMPERATURE_WARNING,ABS_POSITION_UNKNOWN");
        assert_eq!(warn_name(0x12), "BUS_VOLTAGE_WARNING,ABS_POSITION_UNKNOWN");
        assert_eq!(warn_name(WARN_CURRENT_LIMIT | 0x08), "CURRENT_LIMIT_ACTIVE");
    }

    #[test]
    fn node_id_mask_roundtrip() {
        for node in 1..=63u8 {
            let ids = ids(node);
            for id in [ids.motion, ids.vel, ids.gains, ids.pos, ids.mgmt, ids.ack, ids.fb, ids.status, ids.current, ids.current_config, ids.drive_diag] {
                assert_eq!(node_of(id), Some(node));
            }
            assert!(is_realtime(ids.motion) && is_realtime(ids.vel) && is_realtime(ids.pos));
            assert!(!is_realtime(ids.mgmt));
        }
    }

    /// 生成物与规格同步：规格改了却没重新生成时失败。
    #[test]
    fn generated_spec_is_current() {
        let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../..");
        let script = root.join("scripts/gen_protocol.py");
        if !script.exists() {
            return;
        }
        let status = ["python", "python3"].iter().find_map(|python| {
            std::process::Command::new(python).arg(&script).arg("--check").current_dir(&root).status().ok()
        });
        if let Some(status) = status {
            assert!(status.success(), "spec.rs 与 protocol/yfoc_protocol.toml 不同步，请运行 scripts/gen_protocol.py");
        }
    }
}
