//! Host-side fitting and supervised commissioning over Classic CAN.

mod fit;
mod hold;
mod zero_hold;
mod stability;
use stability::{HALF_POSITION_P, PositionFailure};
mod mechanics;
mod automatic;
mod pipeline;
mod frequency;
use automatic::*;
mod scan_diagnostics;
#[cfg(test)]
mod excitation_tests;
#[cfg(test)]
mod tests;
#[cfg(test)]
mod auto_encoder_tests;
#[cfg(test)]
mod adaptive_tune_tests;

use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU16, Ordering};
use std::thread;
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

use clap::ValueEnum;
use serde_json::{json, Value};
use yfoc_can::{CanBus, Frame};

use yfoc_protocol::commission::{
    AUTOTUNE_MAGIC, CAPS_ALL, HARMONIC_MAX_MRAD, INFO_CALIBRATED, INFO_CURRENT_LOOP, INFO_DUAL,
    INFO_EXCITATION, INFO_PAGE_AUTOTUNE, INFO_PAGE_BOARD, INFO_PAGE_ENCODER, INFO_PAGE_HARMONIC,
    INFO_PAGE_LIVE, INFO_PAGE_PIPE_OUTER, INFO_PAGE_RL, INFO_PAGE_TUNING, INFO_PAGE_VOLTAGES, INFO_PAGE_ZERO, KIND_COG as COG,
    KIND_COG_CHECK as COG_CHECK, KIND_CURRENT as CURRENT, KIND_DIR as DIR, KIND_ENC as ENC, KIND_LD as LD,
    KIND_LQ as LQ, KIND_PIPE as PIPE, KIND_POSITION as POSITION, KIND_RES as RES,
    KIND_VELOCITY as VELOCITY, OP_ERROR, OP_INFO as INFO, OP_PROFILE as PROFILE, OP_READ as READ,
    OP_SAMPLE as SAMPLE, OP_START as START, OP_STATUS as STATUS, OP_STOP as STOP, OP_WRITE as WRITE,
    PROFILE_COMMIT, PROFILE_DESIGN, WN_DECI_MAX, WN_DECI_MIN, ERR_DATA, ERR_FAULT, ERR_INVALID, ERR_LIMIT, ERR_NO_CALI,
    ST_DONE, ST_FAILED, ST_RUN, VERSION,
};
use yfoc_protocol::profile::{
    COG_POINTS as POINTS, EXT_MAGIC, FRICTION_MASK as FF_MASK, HARMONIC_MAGIC, HAS_AUX, HAS_COG,
    HAS_CURRENT, HAS_ENC, HAS_PID, HAS_RL, TABLE_END, W_B, W_BW, W_COS1, W_COULOMB, W_CUR_KI, W_CUR_KP,
    W_ECC, W_ENC, W_EXT_MAGIC, W_FLAGS, W_HARMONIC, W_J, W_KT, W_LD, W_LQ, W_MIT_KD, W_MIT_KP,
    W_NOTCH_DEPTH, W_NOTCH_HZ, W_OFFSET, W_POS_KD, W_POS_KI, W_POS_KP, W_PSI, W_RS, W_SIN1, W_SIN2,
    W_COS2, W_TABLE as TABLE, W_VEL_KI, W_VEL_KP, WORDS,
};
use yfoc_protocol::{board_name, BOARD_YH_ESC_G4, BOARD_YH_JM};

type Sample = [u16; 3];
type Words = [u32; WORDS];

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum Step {
    Inspect,
    Auto,
    Position,
    Encoder,
    EncoderAuto,
    EncoderCompAuto,
    EncoderComp,
    Rl,
    Pid,
    PidLowSpeed,
    Cog,
    Outer,
    Export,
}

impl Step {
    pub fn label(self) -> &'static str {
        match self {
            Self::Auto => "一键校准",
            Self::Position => "仅整定位置环",
            Self::Inspect => "读取节点",
            Self::Encoder => "编码器校准",
            Self::EncoderAuto => "编码器与二阶补偿自动校准",
            Self::EncoderCompAuto => "主编码器二阶补偿自动辨识",
            Self::EncoderComp => "主编码器二阶角度补偿",
            Self::Rl => "电机 R/L 辨识",
            Self::Pid => "自动 PID 整定",
            Self::PidLowSpeed => "自动 PID 整定（含更低速）",
            Self::Cog => "齿槽转矩补偿",
            Self::Outer => "重算外环",
            Self::Export => "导出参数",
        }
    }

    pub fn moves(self) -> bool {
        matches!(self, Self::Auto | Self::Position | Self::Encoder | Self::EncoderAuto | Self::EncoderCompAuto | Self::Rl | Self::Pid | Self::PidLowSpeed | Self::Cog)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct EncoderHarmonic {
    sin2_rad: f32,
    cos2_rad: f32,
}

impl EncoderHarmonic {
    pub fn new(sin2_rad: f32, cos2_rad: f32) -> Result<Self, String> {
        let radius = sin2_rad.hypot(cos2_rad);
        if !radius.is_finite() || radius > f32::from(HARMONIC_MAX_MRAD) / 1000.0 {
            return Err("二阶角度补偿系数须有限，矢量幅值须 ≤0.05 rad".into());
        }
        Ok(Self { sin2_rad, cos2_rad })
    }

    fn words(self) -> [u32; 3] {
        if self.sin2_rad == 0.0 && self.cos2_rad == 0.0 {
            [0; 3]
        } else {
            [self.sin2_rad.to_bits(), self.cos2_rad.to_bits(), HARMONIC_MAGIC]
        }
    }
}

#[derive(Clone, Copy, Debug, Default)]
pub struct EncoderExcitation {
    pub sweep_mv: Option<u16>,
    pub direction_mv: Option<u16>,
}

/** @brief 设备上报的试验激励与整定限值（INFO 第 0、4、7 页），上位机不保留副本。 */
#[derive(Clone, Copy, Debug)]
struct TrialLimits {
    sweep_mv: u16,
    direction_mv: u16,
    resistance_mv: i16,
    min_sweep_mv: u16,
    /** @brief 库仑摩擦前馈上限，mA。 */
    friction_max_ma: u16,
    /** @brief 激励电压按电机相电阻推导（INFO 第 0 页 `INFO_EXCITATION`）。 */
    motor_specific: bool,
}

impl TrialLimits {
    /** @brief 解析 INFO 第 4 页（激励电压）与第 7 页（最低扫频电压、试验 iq 上限、库仑摩擦上限）。 */
    fn from_info(voltages: &[u8; 6], tuning: &[u8; 6], motor_specific: bool) -> Result<Self, String> {
        let sweep_mv = word(voltages);
        let direction_mv = word(&voltages[2..]);
        let resistance_mv = word(&voltages[4..]);
        let min_sweep_mv = word(tuning);
        let friction_max_ma = word(&tuning[4..]);
        if !(150..=9000).contains(&min_sweep_mv)
            || !(min_sweep_mv..=9000).contains(&sweep_mv)
            || !(200..=3000).contains(&direction_mv)
            || !(188..=6000).contains(&resistance_mv)
        {
            return Err("设备上报的校准激励电压超出范围".into());
        }
        Ok(Self {
            sweep_mv,
            direction_mv,
            resistance_mv: resistance_mv as i16,
            min_sweep_mv,
            friction_max_ma,
            motor_specific,
        })
    }

    /** @brief 测试用：与各板卡固件 INFO 第 4、7 页一致的限值。 */
    #[cfg(test)]
    fn for_board(board: u8) -> Self {
        let (sweep_mv, direction_mv, resistance_mv, min_sweep_mv) = match board {
            BOARD_YH_ESC_G4 => (260, 200, 300, 150),
            BOARD_YH_JM => (4320, 2200, 4750, 500),
            _ => (2900, 1500, 2500, 500),
        };
        Self { sweep_mv, direction_mv, resistance_mv, min_sweep_mv, friction_max_ma: 250, motor_specific: false }
    }

    fn resistance_trial_mv(self, saved_rs: Option<f32>) -> i16 {
        if self.motor_specific {
            if let Some(rs) = saved_rs {
                return self.resistance_mv.min((900.0 * rs).round().max(188.0) as i16);
            }
        }
        self.resistance_mv
    }

    fn inductance_trial_mv(self, rs: f64) -> i16 {
        let nominal_mv = (rs * 275.0).clamp(450.0, 2200.0) as i16;
        if self.motor_specific {
            // Use the measured resistance to keep the open-loop pulse current modest.
            nominal_mv.min((1200.0 * rs).floor().max(150.0) as i16)
        } else {
            nominal_mv
        }
    }
}

impl EncoderExcitation {
    fn resolve(self, defaults: TrialLimits) -> Result<(i16, i16), String> {
        let sweep = self.sweep_mv.unwrap_or(defaults.sweep_mv);
        let direction = self.direction_mv.unwrap_or(defaults.direction_mv);
        let min_sweep = defaults.min_sweep_mv;
        if !(min_sweep..=9000).contains(&sweep) {
            return Err(format!("编码器扫转激励须在 {min_sweep}–9000 mV 内"));
        }
        if !(200..=3000).contains(&direction) {
            return Err("转矩方向验证激励须在 200–3000 mV 内".into());
        }
        Ok((sweep as i16, direction as i16))
    }

    fn sweep_trials(self, defaults: TrialLimits, sweep: i16, saved_rs: Option<f32>) -> Vec<i16> {
        if self.sweep_mv.is_some() || !defaults.motor_specific {
            return vec![sweep];
        }
        // The firmware recommends about 0.85 A from nominal R. Limit the
        // increase further when there is a measured resistance on the device.
        let reported = i32::from(sweep);
        let measured_cap = saved_rs.map_or(9000, |rs| (1650.0 * rs).floor() as i32);
        let limit = measured_cap.clamp(i32::from(defaults.min_sweep_mv), 9000);
        let mut trials = vec![
            reported.min(limit) as i16,
            ((reported * 4 + 1) / 3).min(limit) as i16,
            ((reported * 157 + 50) / 100).min(limit) as i16,
        ];
        trials.dedup();
        trials
    }
}

#[derive(Clone, Debug)]
struct Info {
    board: u8,
    limits: TrialLimits,
    calibrated: bool,
    dual: bool,
    current_loop: bool,
    pole_hint: u8,
    teeth: [u8; 2],
    cpr: f64,
    aux_dir: f64,
    aux_tol: f64,
    gear: f64,
    kt: f64,
    vbus: f64,
    stored_flags: u32,
    abs_unknown: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Geometry {
    gear: f64, pole_hint: u8, dual: bool, teeth: [u8; 2], cpr: f64, aux_dir: f64,
}

impl Info {
    fn geometry(&self) -> Geometry {
        Geometry { gear: self.gear, pole_hint: self.pole_hint, dual: self.dual,
            teeth: self.teeth, cpr: self.cpr, aux_dir: self.aux_dir }
    }
}

#[derive(Clone, Debug)]
pub struct Candidate {
    pub node: u8,
    pub step: Step,
    board: u8,
    geometry: Geometry,
    before: Words,
    after: Words,
    responses: Vec<ResponseCurve>,
}

#[derive(Clone, Debug)]
pub struct ResponseCurve {
    pub axis: &'static str,
    pub points: Vec<(u32, f64, f64)>,
}

#[derive(Clone, Debug)]
pub struct ResultView {
    pub responses: Vec<ResponseCurve>,
    pub summary: String,
    pub candidate: Option<Candidate>,
    /// Flags on the device before a candidate is committed.
    pub flags: u32,
    /// Returned parameter record: candidate when present, device values otherwise.
    pub profile: [u32; WORDS],
    pub board_name: String,
    pub bus_voltage: f64,
    pub gear_ratio: f64,
    pub calibrated: bool,
    pub outer_frequency_available: Option<bool>,
    pub outer_design: Option<OuterDesign>,
    pub import_preview: Option<Box<ImportPreview>>,
}

#[derive(Clone, Copy, Debug)]
pub struct OuterDesign {
    pub requested_hz: Option<f32>,
    pub designed_hz: f32,
}

mod backup;
pub use backup::ImportPreview;

#[derive(Clone, Debug)]
pub enum Action {
    Run {
        node: u8,
        step: Step,
        excitation: EncoderExcitation,
    },
    AutoWithFrequency { node: u8, hz: f32 },
    Save(Candidate),
    EncoderHarmonic { node: u8, correction: EncoderHarmonic },
    Export { node: u8, path: std::path::PathBuf },
    PreviewImport { node: u8, path: std::path::PathBuf },
    ApplyImport(Box<ImportPreview>),
    DisableCog { node: u8 },
    /// 用已保存的惯量、粘滞和转矩常数重算外环。`cog` 为真时接着重扫齿槽。
    RedesignOuter { node: u8, hz: f32, cog: bool },
}

impl Action {
    pub fn node(&self) -> u8 {
        match self {
            Self::Run { node, .. } | Self::AutoWithFrequency { node, .. } | Self::Export { node, .. }
            | Self::PreviewImport { node, .. } | Self::DisableCog { node }
            | Self::EncoderHarmonic { node, .. } | Self::RedesignOuter { node, .. } => *node,
            Self::Save(candidate) => candidate.node,
            Self::ApplyImport(preview) => preview.node(),
        }
    }

    pub fn moves(&self) -> bool {
        match self {
            Self::Run { step, .. } => step.moves(),
            Self::AutoWithFrequency { .. } => true,
            Self::RedesignOuter { cog, .. } => *cog,
            _ => false,
        }
    }

    fn is_auto(&self) -> bool {
        matches!(self, Self::AutoWithFrequency { .. } | Self::Run { step: Step::Auto, .. })
    }
}

struct Link<'a> {
    bus: &'a mut dyn CanBus,
    node: u8,
    cancel: &'a AtomicBool,
    seq: u8,
    token: [u8; 2],
    trace: Option<std::fs::File>,
}

/** @brief 测试桩：对 DISABLE 返回设备会发的 ACK 帧，其它帧返回 None。 */
#[cfg(test)]
fn disable_ack(frame: &Frame) -> Option<Frame> {
    (frame.data[0] == yfoc_protocol::CMD_DISABLE).then(|| Frame {
        id: frame.id - yfoc_protocol::CAN_MGMT + yfoc_protocol::CAN_ACK,
        data: [frame.data[0], frame.data[1], 0, 0, 0, 0, 0, 0],
    })
}

/**
 * @brief 测试桩：配套固件对 INFO 第 4～7 页的应答。第 4、7 页取自 `limits`。
 */
#[cfg(test)]
fn info_page(page: u8, limits: TrialLimits) -> [u8; 6] {
    fn words(values: [u16; 3]) -> [u8; 6] {
        let mut reply = [0; 6];
        for (dst, value) in reply.chunks_exact_mut(2).zip(values) {
            dst.copy_from_slice(&value.to_le_bytes());
        }
        reply
    }
    let magic = |magic: u32, value: u16| {
        let mut reply = [0; 6];
        reply[..4].copy_from_slice(&magic.to_le_bytes());
        reply[4..].copy_from_slice(&value.to_le_bytes());
        reply
    };
    match page {
        INFO_PAGE_VOLTAGES => words([limits.sweep_mv, limits.direction_mv, limits.resistance_mv as u16]),
        INFO_PAGE_HARMONIC => magic(HARMONIC_MAGIC, HARMONIC_MAX_MRAD),
        INFO_PAGE_AUTOTUNE => magic(AUTOTUNE_MAGIC, CAPS_ALL),
        INFO_PAGE_TUNING => words([limits.min_sweep_mv, 1000, limits.friction_max_ma]),
        _ => panic!("no standard reply for INFO page {page}"),
    }
}

/**
 * @brief 暂存前的统一合法性检查：按 f32 解释的字必须是有限数。
 *
 * 头部 1～5、7～12 恒为浮点；13、14 仅在第 15 字为二阶补偿标记时有效；
 * 扩展区仅在 PRF2 标记存在时检查。
 */
fn check_words(next: &Words) -> Result<(), String> {
    let mut floats: Vec<usize> = [W_RS, W_LD, W_LQ, W_CUR_KP, W_CUR_KI, W_OFFSET, W_VEL_KP, W_VEL_KI,
        W_POS_KP, W_POS_KI, W_POS_KD].into();
    if next[W_HARMONIC] == HARMONIC_MAGIC {
        floats.extend([W_SIN2, W_COS2]);
    }
    if next[W_EXT_MAGIC] == EXT_MAGIC {
        floats.extend(W_PSI..W_ECC);
    }
    match floats.into_iter().find(|&i| !f32::from_bits(next[i]).is_finite()) {
        Some(i) => Err(format!("参数字 {i} 不是有限数，拒绝写入")),
        None => Ok(()),
    }
}

fn word(p: &[u8]) -> u16 {
    u16::from_le_bytes([p[0], p[1]])
}

fn error_name(n: u8) -> String {
    use yfoc_protocol::commission::*;
    let name = match n {
        ERR_INVALID => "参数或 CRC 无效",
        ERR_BUSY => "设备忙",
        ERR_LIMIT => "超过试验电流、速度、行程或电压限制",
        ERR_NO_CALI => "缺少有效电角度标定",
        ERR_FAULT => "驱动故障或传感器未就绪",
        ERR_TIMEOUT => "心跳超时或已停止",
        ERR_DATA => "采样数据无效",
        ERR_STORAGE => "参数写入或回读校验失败",
        ERR_TRAVEL => "超过试验行程",
        ERR_SPEED => "超过试验速度",
        ERR_CURRENT_LIMIT => "超过试验相电流",
        ERR_SUPPLY => "试验母线电压无效",
        ERR_SETTLE_TIMEOUT => "等待电机静止或电流零点稳定超时",
        ERR_TEMPERATURE => "板温过高或温度读数无效",
        ERR_NOISE => "电流零偏噪声超出允许范围",
        ERR_SPIN => "编码器拖转圈数与极对数不符（强拖失步）",
        ERR_ECC => "偏心测量覆盖的分区不足",
        ERR_ZERO => "第 4 步电角度零点校验失败（各极对零点不一致，旧固件也可能是等待静止超时）",
        ERR_ZERO_SETTLE => "第 4 步电角度零点等待静止超时（1.2 秒内未连续判稳 50 ms）。请检查轴是否受力或编码器读数是否抖动",
        ERR_TDIR => "转矩方向测试时电机没有转动",
        ERR_CORRECTION => "求出的编码器修正超限，设备拒绝写入",
        other => return format!("未知错误 {other}"),
    };
    name.into()
}

enum RequestError {
    Cancelled,
    Rejected { op: u8, code: u8 },
    Transport(String),
}

impl std::fmt::Display for RequestError {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Cancelled => formatter.write_str("试验已停止"),
            Self::Rejected { op, code } => write!(formatter, "{}（操作码 0x{op:02X}，固件错误码 {code}）", error_name(*code)),
            Self::Transport(message) => formatter.write_str(message),
        }
    }
}

impl Link<'_> {
    fn request(&mut self, op: u8, payload: [u8; 6]) -> Result<[u8; 6], String> {
        self.request_with_outcome(op, payload).map_err(|error| error.to_string())
    }

    fn request_with_outcome(&mut self, op: u8, payload: [u8; 6]) -> Result<[u8; 6], RequestError> {
        if self.cancel.load(Ordering::Relaxed) {
            return Err(RequestError::Cancelled);
        }
        self.seq = self.seq.wrapping_add(1);
        let mut data = [0; 8];
        data[..2].copy_from_slice(&[op, self.seq]);
        data[2..].copy_from_slice(&payload);
        let frame = Frame {
            id: yfoc_protocol::ids(self.node).mgmt,
            data,
        };
        let commit = op == PROFILE && payload[0] == PROFILE_COMMIT;
        let retries = if op == START || commit {
            1
        } else {
            3
        };
        let timeout = if commit {
            1200
        } else {
            100
        };
        for _ in 0..retries {
            self.bus.send(&frame).map_err(|e| RequestError::Transport(e.to_string()))?;
            let end = Instant::now() + Duration::from_millis(timeout);
            while Instant::now() < end {
                if self.cancel.load(Ordering::Relaxed) && !commit {
                    return Err(RequestError::Cancelled);
                }
                let Some(reply) = self
                    .bus
                    .recv_timeout(Duration::from_millis(4))
                    .map_err(|e| RequestError::Transport(e.to_string()))?
                else {
                    continue;
                };
                if reply.id != yfoc_protocol::CAN_COMMISSION + u32::from(self.node) || reply.data[1] != self.seq {
                    continue;
                }
                if reply.data[0] == op | OP_ERROR {
                    return Err(RequestError::Rejected { op, code: reply.data[2] });
                }
                if reply.data[0] == op {
                    return Ok(reply.data[2..].try_into().expect("six bytes"));
                }
            }
        }
        if op == INFO {
            Err(RequestError::Transport(format!(
                "节点 {} 没有响应校准协议。请核对节点号与 CAN 连接",
                self.node
            )))
        } else {
            Err(RequestError::Transport(format!("校准通信超时（0x{op:02X}）")))
        }
    }

    /// 结束试验并关桥。关桥走 SDK 的统一停机路径，等到 ACK 才算成功。
    fn stop(&mut self) -> Result<(), String> {
        let stop = Frame {
            id: yfoc_protocol::ids(self.node).mgmt,
            data: [STOP, 0, 0, 0, 0, 0, 0, 0],
        };
        let sent = self.bus.send(&stop).map_err(|e| e.to_string());
        let disabled = yfoc_motor_sdk::Joint::new(&mut *self.bus, self.node)
            .and_then(|mut joint| joint.disable())
            .map_err(|e| format!("关桥未确认：{e}"));
        sent.and(disabled)
    }

    fn info_page(&mut self, page: u8) -> Result<[u8; 6], String> {
        self.request(INFO, [page, 0, 0, 0, 0, 0])
    }

    fn pipe_outer_page(&mut self) -> Result<Option<[u8; 6]>, String> {
        match self.request_with_outcome(INFO, [INFO_PAGE_PIPE_OUTER, 0, 0, 0, 0, 0]) {
            Ok(data) => Ok(Some(data)),
            Err(RequestError::Rejected { code: ERR_INVALID, .. }) => Ok(None),
            Err(error) => Err(error.to_string()),
        }
    }

    /**
     * @brief 辨识失败时读出已经接受的电阻和 d 轴电感。两项都还没有时返回空。
     */
    fn measured_rl(&mut self) -> Option<String> {
        let page = self.request(INFO, [INFO_PAGE_RL, 0, 0, 0, 0, 0]).ok()?;
        let rs_mohm = u16::from_le_bytes([page[0], page[1]]);
        let ld_uh = u32::from_le_bytes(page[2..6].try_into().ok()?);
        let mut parts = Vec::new();
        if rs_mohm > 0 {
            parts.push(format!("Rs {:.3} Ω", f64::from(rs_mohm) / 1000.0));
        }
        if ld_uh > 0 {
            parts.push(format!("Ld {:.3} mH", ld_uh as f64 / 1000.0));
        }
        if parts.is_empty() { None } else { Some(format!("。已测 {}", parts.join("，"))) }
    }

    /**
     * @brief 读取并核对设备信息。试验协议版本、二阶补偿格式和整定能力必须与本上位机一致。
     */
    fn info(&mut self) -> Result<Info, String> {
        let a = self.info_page(INFO_PAGE_BOARD)?;
        if a[0] != VERSION {
            return Err(format!("上位机不支持试验协议 v{}", a[0]));
        }
        let b = self.info_page(INFO_PAGE_ENCODER)?;
        let c = self.info_page(INFO_PAGE_LIVE)?;
        let vbus = f64::from(word(&c)) * 0.001;
        let gear = f64::from(word(&b[2..])) / 1000.0;
        if gear <= 0.0 {
            return Err("设备报告的减速比为 0，请先写入正确的减速比".into());
        }
        let harmonic = self.info_page(INFO_PAGE_HARMONIC)?;
        if harmonic[..4] != HARMONIC_MAGIC.to_le_bytes() || word(&harmonic[4..]) != HARMONIC_MAX_MRAD {
            return Err("设备的二阶角度补偿格式（INFO 5）与上位机不配套".into());
        }
        let autotune = self.info_page(INFO_PAGE_AUTOTUNE)?;
        if autotune[..4] != AUTOTUNE_MAGIC.to_le_bytes() || word(&autotune[4..]) != CAPS_ALL {
            return Err("设备的整定能力（INFO 6）与上位机不配套".into());
        }
        let limits = TrialLimits::from_info(
            &self.info_page(INFO_PAGE_VOLTAGES)?,
            &self.info_page(INFO_PAGE_TUNING)?,
            a[2] & INFO_EXCITATION != 0,
        )?;
        Ok(Info {
            board: a[1],
            limits,
            calibrated: a[2] & INFO_CALIBRATED != 0,
            dual: a[2] & INFO_DUAL != 0,
            current_loop: a[2] & INFO_CURRENT_LOOP != 0,
            pole_hint: a[3],
            teeth: [a[4], a[5]],
            cpr: match b[0] {
                14 => 16384.0,
                16 => 65536.0,
                _ => return Err("编码器分辨率未知".into()),
            },
            aux_dir: f64::from(b[1] as i8),
            aux_tol: f64::from(word(&b[4..])) * 0.001,
            gear,
            vbus,
            kt: f64::from(word(&c[2..])) * 0.001,
            stored_flags: u32::from(c[4]),
            abs_unknown: c[5] != 0,
        })
    }

    fn profile(&mut self) -> Result<Words, String> {
        self.request(PROFILE, [0; 6])?;
        let mut w = [0; WORDS];
        for (i, value) in w.iter_mut().enumerate() {
            // The device retains table words when a map is disabled, for round trips.
            let data = self.request(READ, [i as u8, 0, 0, 0, 0, 0])?;
            *value = u32::from_le_bytes(data[..4].try_into().expect("four bytes"));
        }
        Ok(w)
    }

    fn read_staged(&mut self) -> Result<Words, String> {
        let mut w = [0; WORDS];
        for (i, value) in w.iter_mut().enumerate() {
            let data = self.request(READ, [i as u8, 0, 0, 0, 0, 0])?;
            *value = u32::from_le_bytes(data[..4].try_into().expect("four bytes"));
        }
        Ok(w)
    }

    fn stage(&mut self, previous: &Words, next: &Words) -> Result<(), String> {
        check_words(next)?;
        for (i, (&old, &new)) in previous.iter().zip(next).enumerate() {
            if old == new {
                continue;
            }
            let mut data = [i as u8, 0, 0, 0, 0, 0];
            data[2..].copy_from_slice(&new.to_le_bytes());
            self.request(WRITE, data)?;
        }
        Ok(())
    }

    fn write_profile(&mut self, next: &Words) -> Result<(), RequestError> {
        let mut data = [PROFILE_COMMIT, 0, 0, 0, 0, 0];
        data[2..].copy_from_slice(&backup::profile_crc(next).to_le_bytes());
        self.request_with_outcome(PROFILE, data).map(|_| ())
    }

    fn trial(&mut self, kind: u8, variant: i8, arg: i16) -> Result<Vec<Sample>, String> {
        self.trial_for(kind, variant, arg, Duration::from_secs(20), |_| {})
    }

    fn trial_for(
        &mut self,
        kind: u8,
        variant: i8,
        arg: i16,
        limit: Duration,
        mut step: impl FnMut(u8),
    ) -> Result<Vec<Sample>, String> {
        let token = self.token;
        let [lo, hi] = arg.to_le_bytes();
        self.request(START, [kind, variant as u8, lo, hi, token[0], token[1]])?;
        let started = Instant::now();
        let count = loop {
            let state = self.request(STATUS, [token[0], token[1], 0, 0, 0, 0])?;
            if state[1] != kind {
                return Err("试验类型与请求不一致".into());
            }
            if state[0] == ST_RUN && (1..=8).contains(&state[5]) {
                step(state[5]);
            }
            if state[0] == ST_DONE && state[5] != 0 {
                break word(&state[2..]) as usize;
            }
            if state[0] == ST_FAILED {
                let mut message = format!("试验 {kind} 已停机。{}", error_name(state[4]));
                if kind == PIPE {
                    // 流水线只在全部完成后填充回读缓冲，失败时的点数不代表实际采样量。
                    if let Some(measured) = self.measured_rl() {
                        message.push_str(&measured);
                    }
                } else {
                    message.push_str(&format!("，已采集 {} 点", word(&state[2..])));
                }
                return Err(message);
            }
            if started.elapsed() > limit {
                return Err("试验超过最长允许时间".into());
            }
            thread::sleep(Duration::from_millis(38));
        };
        if !(8..=2048).contains(&count) {
            return Err(format!("试验 {kind} 样本数 {count} 无效"));
        }
        let mut samples = Vec::with_capacity(count);
        for i in 0..count {
            let [lo, hi] = (i as u16).to_le_bytes();
            let p = self.request(SAMPLE, [lo, hi, token[0], token[1], 0, 0])?;
            samples.push([word(&p), word(&p[2..]), word(&p[4..])]);
        }
        if let Some(file) = &mut self.trace {
            use std::io::Write;
            writeln!(file, "{}", json!({"kind":kind,"variant":variant,"goal":arg,"samples":samples}))
                .map_err(|e| format!("无法记录校准采样：{e}"))?;
        }
        Ok(samples)
    }

    /// 故障应答只给出校准错误码。再读一次节点状态，不清故障，也不影响后续参数回读。
    fn commit_fault_status(&mut self) -> String {
        match yfoc_motor_sdk::Joint::new(&mut *self.bus, self.node).and_then(|mut joint| joint.status()) {
            Ok(status) => {
                let hint = if status.fault & yfoc_protocol::FAULT_CMD_TIMEOUT != 0 {
                    "请检查运动指令发送间隔和超时设置（CMD_TIMEOUT）"
                } else {
                    "请检查驱动故障和编码器就绪状态"
                };
                format!("节点状态 {}，故障 {}（0x{:04X}）。{hint}", status.state_name, status.fault_name, status.fault)
            }
            Err(error) => format!("节点状态读取失败，请检查设备连接。{error}"),
        }
    }

    fn commit_exact(&mut self, previous: &Words, next: &Words) -> Result<(), String> {
        if self.cancel.load(Ordering::Relaxed) {
            return Err("操作已停止，参数尚未提交".into());
        }
        // Read back the complete device profile even if Stop is pressed after
        // commit starts. PROFILE snapshots persisted words plus live gains.
        // A lost reply leaves applying the saved settings unconfirmed.
        let finish_readback = AtomicBool::new(false);
        let mut committing = Link {
            bus: &mut *self.bus, node: self.node, cancel: &finish_readback,
            seq: self.seq, token: self.token, trace: None,
        };
        let reply = committing.write_profile(next);
        let fault = match reply {
            Err(RequestError::Rejected { code: ERR_FAULT, .. }) => Some(committing.commit_fault_status()),
            _ => None,
        };
        let readback = committing.profile();
        self.seq = committing.seq;
        let outcome = match readback {
            Ok(saved) if saved == *next => match reply {
                Ok(()) => return Ok(()),
                Err(RequestError::Transport(_)) if previous != next =>
                    "参数已保存并回读一致，但设备应用结果未确认。请重新读取节点后检查".into(),
                _ => "完整参数回读与提交值一致，但设备应用未确认".into(),
            },
            Ok(saved) if saved == *previous => "完整参数回读仍为原参数，未确认保存成功".into(),
            Ok(_) => "完整参数回读与提交值和原参数均不同，请检查设备参数".into(),
            Err(error) => format!("完整参数回读失败，保存结果无法确认。{error}"),
        };
        let message = match reply {
            Ok(()) => "已收到保存应答".into(),
            Err(error @ RequestError::Rejected { .. }) => format!("设备拒绝提交参数，{error}"),
            Err(error) => format!("未收到设备保存应答，{error}"),
        };
        Err(match fault {
            Some(status) => format!("{message}。{outcome}。{status}"),
            None => format!("{message}。{outcome}"),
        })
    }
}

pub fn execute_ui(
    bus: &mut dyn CanBus,
    action: Action,
    save: bool,
    cancel: &AtomicBool,
    mut progress: impl FnMut(String),
) -> Result<ResultView, String> {
    // 并行模拟同一节点时不向现场校准目录写入同名历史。
    #[cfg(test)]
    use self::offline::execute;

    if !save {
        return execute(bus, action, cancel, progress);
    }
    if !action.is_auto() {
        return Err("仅一键校准支持本次自动保存".into());
    }
    let verified = execute(bus, action, cancel, &mut progress)?;
    let candidate = verified.candidate.ok_or("没有完整的校准候选，未保存")?;
    progress("整套验证通过，正在复核设备和原参数".into());
    if cancel.load(Ordering::Acquire) {
        return Err("已取消自动保存，未写入参数".into());
    }
    // The first execute released the drive lease. Reuse manual save's live
    // device checks, non-retrying commit and exact readback.
    let mut saved = execute(bus, Action::Save(candidate), cancel, progress)?;
    saved.summary = format!("{}\n\n{}", saved.summary, verified.summary);
    saved.outer_design = verified.outer_design;
    Ok(saved)
}

/**
 * @brief 执行一项校准动作。一键校准的原始采样与参数备份写入校准历史目录，自动 PID 也从中读取本节点的振荡记录。
 */
pub fn execute(
    bus: &mut dyn CanBus,
    action: Action,
    cancel: &AtomicBool,
    progress: impl FnMut(String),
) -> Result<ResultView, String> {
    run(bus, action, cancel, Some(&stability::trace_dir()), progress)
}

/**
 * @brief 测试用入口：不读写校准历史目录。
 */
#[cfg(test)]
mod offline {
    pub(super) fn execute(
        bus: &mut dyn super::CanBus,
        action: super::Action,
        cancel: &super::AtomicBool,
        progress: impl FnMut(String),
    ) -> Result<super::ResultView, String> {
        super::run(bus, action, cancel, None, progress)
    }
}

fn run(
    bus: &mut dyn CanBus,
    action: Action,
    cancel: &AtomicBool,
    history: Option<&std::path::Path>,
    mut progress: impl FnMut(String),
) -> Result<ResultView, String> {
    if !(1..=63).contains(&action.node()) {
        return Err("节点号须为 1～63".into());
    }
    static NEXT_TOKEN: AtomicU16 = AtomicU16::new(1);
    let mut token = NEXT_TOKEN.fetch_add(1, Ordering::Relaxed);
    if token == 0 {
        token = NEXT_TOKEN.fetch_add(1, Ordering::Relaxed);
    }
    let mut link = Link {
        bus,
        node: action.node(),
        cancel,
        seq: 0,
        token: token.to_le_bytes(), trace: None,
    };
    let stop = action.moves();
    let result = execute_action(&mut link, action, history, &mut progress);
    if !stop {
        return result;
    }
    match (result, link.stop()) {
        (Ok(view), Ok(())) => Ok(view),
        (Ok(_), Err(stop)) => Err(stop),
        (Err(error), Ok(())) => Err(error),
        (Err(error), Err(stop)) => Err(format!("{error}；{stop}")),
    }
}

fn execute_action(
    link: &mut Link<'_>,
    action: Action,
    history: Option<&std::path::Path>,
    progress: &mut dyn FnMut(String),
) -> Result<ResultView, String> {
    let info = link.info()?;
    let (action, requested_outer_hz) = match action {
        Action::AutoWithFrequency { node, hz } => (
            Action::Run { node, step: Step::Auto, excitation: EncoderExcitation::default() },
            Some(hz),
        ),
        action => (action, None),
    };
    if action.moves() || matches!(&action, Action::ApplyImport(_)) {
        link.stop()?;
    }
    let live = link.profile()?;
    if let (Action::Run{step: Step::Auto,..}, Some(root)) = (&action, history) {
        use std::io::Write;
        let stamp=SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_millis();
        let path=root.join(format!("node{}-{stamp}.jsonl",link.node));
        std::fs::create_dir_all(&root).map_err(|e|e.to_string())?;
        let mut file=std::fs::File::create_new(&path).map_err(|e|e.to_string())?;
        writeln!(file,"{}",json!({"mode":match &action {Action::Run{step,..}=>step.label(),_=>""},"node":link.node,"board":info.board,"gear":info.gear,"before":live.as_slice()})).map_err(|e|e.to_string())?;
        progress(format!("原始采样与参数备份：{}",path.display()));
        link.trace=Some(file);
    }
    let mut after = live;
    let mut curves = Vec::new();
    let mut candidate = None;
    let mut outer_frequency_available = None;
    let mut outer_design = None;
    let mut import_preview = None;
    let summary = match action {
        Action::Run {
            step: Step::Inspect,
            ..
        } => {
            outer_frequency_available = link.pipe_outer_page().ok().map(|reply| reply.is_some());
            format!(
                "节点 {}，{}，母线 {:.2} V，减速比 {}，{}。{}",
                link.node,
                board_name(info.board),
                info.vbus,
                info.gear,
                if info.calibrated {
                    "已有电角度标定"
                } else {
                    "等待电角度标定"
                },
                if info.abs_unknown {
                    "多圈位置未建立。"
                } else {
                    ""
                }
            )
        }
        Action::Run {
            step, excitation, ..
        } => {
            let report = match step {
                Step::Encoder | Step::EncoderAuto | Step::EncoderCompAuto => encoder(
                    link, &info, &live, &mut after, excitation, step != Step::Encoder,
                    step == Step::EncoderCompAuto, progress,
                )?,
                Step::Auto => {
                    let (summary, design) = automatic::run(
                        link, &info, &mut after, requested_outer_hz, progress,
                    )?;
                    outer_design = design;
                    summary
                }
                Step::Position => {
                    if !info.calibrated || !info.current_loop || live[W_FLAGS] & (HAS_CURRENT | HAS_PID) != HAS_CURRENT | HAS_PID {
                        return Err("仅整定位置环需要已保存的电流和速度环、编码器标定及电流内环".into());
                    }
                    let mut reports = Vec::new();
                    let (pos, grade) = position_stage(link, &info, &mut live.clone(), &mut after, &mut reports, progress)?;
                    format!("位置 PID {:.1}/{:.2}/{:.2}，{grade}，保留原速度环与补偿\n{}",pos.1,pos.2,pos.3,reports.join("\n"))
                }
                Step::Rl => format!("{}保存后需重新整定 PID 并生成齿槽补偿表。", identify(link, &info, &mut after, progress)?),
                Step::Pid | Step::PidLowSpeed => tune(link, &info, &live, &mut after, step == Step::PidLowSpeed, &live, history, &mut curves, progress)?,
                Step::Cog => cogging(link, &info, &live, &mut after, progress)?,
                _ => return Err("无效的操作".into()),
            };
            if matches!(step, Step::EncoderAuto | Step::EncoderCompAuto) {
                // Completed trials retain the drive lease while samples are read.
                // Release it before the firmware permits profile snapshots/commit.
                link.stop()?;
                let current = link.profile()?;
                if current != live {
                    return Err("校准期间设备参数发生变化，请重新运行自动校准".into());
                }
                link.stage(&current, &after)?;
                progress("全部验证通过，正在保存编码器标定与二阶补偿并回读".into());
                link.commit_exact(&current, &after)?;
                format!("{report}。已自动保存，完整参数回读一致。旧齿槽补偿已关闭，可重新生成")
            } else {
                candidate = Some(Candidate {
                    node: link.node, step, board: info.board, geometry: info.geometry(), before: live, after, responses: curves.clone(),
                });
                report
            }
        }
        Action::RedesignOuter { hz, cog, .. } => {
            let report = redesign_outer(link, &info, &live, &mut after, hz, cog, progress)?;
            candidate = Some(Candidate {
                node: link.node, step: Step::Outer, board: info.board, geometry: info.geometry(),
                before: live, after, responses: curves.clone(),
            });
            report
        }
        Action::EncoderHarmonic { correction, .. } => {
            after[13..16].copy_from_slice(&correction.words());
            if after != live { after[W_FLAGS] &= !(HAS_COG | FF_MASK); }
            if after == live {
                "主编码器补偿已经是指定值".into()
            } else {
                candidate = Some(Candidate {
                    node: link.node, step: Step::EncoderComp, board: info.board, geometry: info.geometry(), before: live, after, responses: curves.clone(),
                });
                if after[W_HARMONIC] == 0 {
                    "候选操作为关闭主编码器二阶补偿，保存后生效".into()
                } else {
                    format!("候选二阶补偿 sin={:+.7} rad，cos={:+.7} rad，保存后生效",
                            correction.sin2_rad, correction.cos2_rad)
                }
            }
        }
        Action::Save(c) => {
            if matches!(c.step, Step::Auto | Step::Pid | Step::PidLowSpeed | Step::Position | Step::Cog | Step::Outer)
                && !info.current_loop {
                return Err("当前未使用电流内环，不能应用已验证的控制参数，未保存".into());
            }
            if c.board != info.board || c.geometry != info.geometry() || c.before != live {
                return Err("设备参数已变化，请重新运行该步骤".into());
            }
            progress("正在写入参数并回读校验".into());
            link.stage(&live, &c.after)?;
            link.commit_exact(&live, &c.after)?;
            after = c.after;
            curves = c.responses;
            format!("{}已保存，{} 字回读一致", c.step.label(), WORDS)
        }
        Action::Export { path, .. } => {
            let zero = link.info_page(INFO_PAGE_ZERO)?;
            let zero = f32::from_le_bytes(zero[..4].try_into().expect("four bytes"));
            export(&path, link.node, &info, &live, zero)?;
            format!("参数已导出到 {}", path.display())
        }
        Action::PreviewImport { path, .. } => {
            let preview = backup::preview(path, link.node, &info, live)?;
            import_preview = Some(Box::new(preview));
            "参数文件已校验，等待确认导入".into()
        }
        Action::ApplyImport(preview) => {
            let root = history.map_or_else(stability::trace_dir, Path::to_path_buf).join("backups");
            let (restored, saved_backup) = backup::apply(link, &info, &live, *preview, &root, progress)?;
            after = restored;
            format!("已写入 Flash，{WORDS} 字回读一致。导入前备份：{}", saved_backup.display())
        }
        Action::AutoWithFrequency { .. } => unreachable!(),
        Action::DisableCog { .. } => {
            if live[W_FLAGS] & HAS_COG == 0 {
                return Err("设备当前没有启用齿槽补偿".into());
            }
            after[W_FLAGS] &= !HAS_COG;
            link.stage(&live, &after)?;
            link.commit_exact(&live, &after)?;
            "齿槽补偿已关闭并保存".into()
        }
    };
    if let Some(file)=&mut link.trace {
        use std::io::Write;
        writeln!(file,"{}",json!({"candidate":candidate.as_ref().map(|c|c.after.as_slice()),"summary":summary,"frequency":curves.iter().map(|c|json!({"axis":c.axis,"hz_db_deg":c.points})).collect::<Vec<_>>() })).map_err(|e|e.to_string())?;
    }
    let flags = if candidate.is_some() {
        live[W_FLAGS]
    } else {
        after[W_FLAGS]
    };
    Ok(ResultView {
        responses: curves,
        summary,
        candidate,
        flags,
        profile: after,
        board_name: board_name(info.board),
        bus_voltage: info.vbus,
        gear_ratio: info.gear,
        calibrated: info.calibrated,
        outer_frequency_available,
        outer_design,
        import_preview,
    })
}

enum EncoderAttemptError {
    Fatal(String),
    Quality(String),
}

impl From<String> for EncoderAttemptError {
    fn from(reason: String) -> Self { Self::Fatal(reason) }
}

impl From<fit::HarmonicFitError> for EncoderAttemptError {
    fn from(error: fit::HarmonicFitError) -> Self {
        match error {
            fit::HarmonicFitError::Data(reason) => Self::Fatal(reason),
            fit::HarmonicFitError::Quality(reason) => Self::Quality(reason),
        }
    }
}

fn encoder_base_fit(
    info: &Info, sweeps: [&[Sample]; 2], stage: &str,
) -> Result<fit::Alignment, EncoderAttemptError> {
    // Validate raw words before base fitting: corrupt samples must never turn
    // into an apparent tracking error and trigger a higher-voltage retry.
    for (sweep, direction) in sweeps.into_iter().zip(["正向", "反向"]) {
        fit::validate_encoder_samples(info, sweep).map_err(|error| match error {
            fit::HarmonicFitError::Data(reason) | fit::HarmonicFitError::Quality(reason) =>
                EncoderAttemptError::Fatal(format!("{stage}{direction}：{reason}")),
        })?;
    }
    fit::encoder(info, sweeps).map_err(|error| match error {
        fit::EncoderFitError::Data(reason) => EncoderAttemptError::Fatal(format!("{stage}：{reason}")),
        fit::EncoderFitError::Sweep(reason) => EncoderAttemptError::Quality(format!("{stage}：{reason}")),
    })
}

fn encoder_attempt(
    link: &mut Link<'_>, info: &Info, live: &Words, mv: i16,
    auto_harmonic: bool, preserve_alignment: bool, progress: &mut dyn FnMut(String),
) -> Result<(fit::Alignment, Option<fit::HarmonicFit>, String), EncoderAttemptError> {
    progress(format!("编码器正向扫转，激励 {mv} mV"));
    let first = link.trial(ENC, 1, mv)?;
    progress(format!("编码器反向扫转，激励 {mv} mV"));
    let second = link.trial(ENC, -1, mv)?;
    let mut align = encoder_base_fit(info, [&first, &second], "初次基础标定")?;
    let [stored_poles, stored_direction, _, _] = live[W_ENC].to_le_bytes();
    if preserve_alignment && (align.poles != stored_poles || align.direction != stored_direction as i8) {
        return Err(EncoderAttemptError::Fatal(
            "主编码器实测极对数或方向与已保存标定不同，请重新完成基础编码器校准".into()));
    }
    if !auto_harmonic {
        if live[W_HARMONIC] == HARMONIC_MAGIC {
            align.offset = fit::encoder_offset_with_harmonic(
                info, &align, [&first, &second], f32::from_bits(live[W_SIN2]), f32::from_bits(live[W_COS2]),
            );
        }
        return Ok((align, None, String::new()));
    }
    let evidence = fit::encoder_harmonic(info, &align, [&first, &second])?;
    let correction = evidence.correction;
    progress(format!(
        "拟合方向共有二阶补偿 sin={:+.6} rad，cos={:+.6} rad，激励 {mv} mV 采集独立正反扫转验证（方向相关分量不写入补偿）",
        correction.sin2_rad, correction.cos2_rad,
    ));
    let repeat_positive = link.trial(ENC, 1, mv)?;
    let repeat_negative = link.trial(ENC, -1, mv)?;
    let repeat = [&repeat_positive[..], &repeat_negative[..]];
    let mut verified = encoder_base_fit(info, repeat, "独立基础标定")?;
    if verified.poles != align.poles || verified.direction != align.direction {
        return Err(EncoderAttemptError::Fatal("独立复测的极对数或编码器方向与辨识结果不一致".into()));
    }
    let phase_difference = (verified.offset - align.offset).sin()
        .atan2((verified.offset - align.offset).cos()).abs();
    if phase_difference > 0.20 {
        return Err(EncoderAttemptError::Quality(format!(
            "独立复测电角零偏变化 {phase_difference:.3} rad，超出 0.200 限制")));
    }
    let quality = fit::validate_encoder_harmonic(info, &verified, repeat, &evidence)?;
    verified.offset = fit::encoder_offset_with_harmonic(
        info, &verified, repeat, correction.sin2_rad, correction.cos2_rad,
    );
    let report = format!(
        "，二阶补偿 sin={:+.6} / cos={:+.6} rad，独立扫转机械角残差 RMS {:.3}° → {:.3}°（去除直流与一阶）",
        correction.sin2_rad, correction.cos2_rad,
        quality.baseline_rms_rad.to_degrees(), quality.corrected_rms_rad.to_degrees(),
    );
    Ok((verified, Some(correction), report))
}

fn encoder(
    link: &mut Link<'_>,
    info: &Info,
    live: &Words,
    next: &mut Words,
    excitation: EncoderExcitation,
    auto_harmonic: bool,
    preserve_alignment: bool,
    progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    let [stored_poles, stored_direction, stored_torque, stored_aux] = live[W_ENC].to_le_bytes();
    let mut fit_info = info.clone();
    if preserve_alignment {
        if !info.calibrated || live[W_FLAGS] & HAS_ENC == 0
            || (info.dual && live[W_FLAGS] & HAS_AUX == 0)
            || !(2..=30).contains(&stored_poles)
            || !matches!(stored_direction as i8, -1 | 1)
            || !matches!(stored_torque as i8, -1 | 1)
        {
            return Err("单独辨识主编码器补偿需要已保存的完整基础编码器标定".into());
        }
        // This explicit operation preserves the existing absolute-turn calibration.
        // Its raw auxiliary samples must not be mistaken for a new vernier validation.
        fit_info.dual = false;
        progress("保留已有极对数、方向和游标标定，仅重新辨识主编码器补偿与电角零偏".into());
    }
    let mut staged = *live;
    if auto_harmonic {
        staged[13..16].fill(0);
        link.stage(live, &staged)?;
    }
    let (voltage, direction_voltage) = excitation.resolve(info.limits)?;
    let trials = excitation.sweep_trials(info.limits, voltage, saved_phase_resistance(live));
    let mut trials = trials.into_iter().peekable();
    let mut rejected = Vec::new();
    let (mut align, sweep_voltage, correction, harmonic_report) = loop {
        let mv = trials.next().expect("at least one sweep voltage");
        match encoder_attempt(link, &fit_info, live, mv, auto_harmonic, preserve_alignment, progress) {
            Ok((alignment, correction, report)) => break (alignment, mv, correction, report),
            Err(EncoderAttemptError::Quality(reason)) => {
                rejected.push(format!("{mv} mV：{reason}"));
                if let Some(next_mv) = trials.peek() {
                    progress(format!("{mv} mV 校准质量未通过：{reason}。在既定电流预算内改用 {next_mv} mV，从新一组正反扫转重新辨识和独立验证"));
                } else {
                    return Err(format!("编码器校准已用尽有界激励档，未保存参数\n{}", rejected.join("\n")));
                }
            }
            Err(EncoderAttemptError::Fatal(reason)) => {
                return Err(format!("{mv} mV 编码器校准中止，未提高激励、未保存参数。{reason}"));
            }
        }
    };
    // Publish coefficients only after one complete voltage attempt passes all
    // checks. Failed attempts never alter next or provide data to a later fit.
    if let Some(correction) = correction {
        next[13..16].copy_from_slice(&EncoderHarmonic::new(
            correction.sin2_rad, correction.cos2_rad,
        )?.words());
    }
    if preserve_alignment && info.dual {
        align.aux = Some(stored_aux as i8);
    }
    next[W_FLAGS] = (live[W_FLAGS] | HAS_ENC) & !(HAS_AUX | HAS_COG | FF_MASK);
    if align.aux.is_some() {
        next[W_FLAGS] |= HAS_AUX;
    }
    next[W_ENC] = if preserve_alignment { live[W_ENC] } else { u32::from_le_bytes([
        align.poles,
        align.direction as u8,
        1,
        align.aux.unwrap_or(0) as u8,
    ]) };
    next[W_OFFSET] = (align.offset as f32).to_bits();
    link.stage(&staged, next)?;
    progress(format!("转矩方向验证，q 轴激励 {direction_voltage} mV"));
    let positive = link.trial(DIR, 0, direction_voltage)?;
    let d = positive.last().map_or(0, |s| s[0] as i16);
    if d.abs() < 45 {
        return Err(format!("闭环方向验证位移仅 {d} mrad，无法可靠判定"));
    }
    if preserve_alignment && d.signum() as i8 != stored_torque as i8 {
        return Err("主编码器补偿后的转矩方向与已保存标定不一致，未保存新补偿".into());
    }
    if !preserve_alignment {
        next[W_ENC] = (next[W_ENC] & !(255 << 16)) | (u32::from(d.signum() as u8) << 16);
    }
    let aux = match align.aux {
        Some(raw) => format!("，{}游标零偏 {raw}/256", if preserve_alignment { "保留原" } else { "" }),
        None => String::new(),
    };
    Ok(format!(
        "{} 极对，编码器方向 {:+}，转矩方向 {:+}，电角偏置 {:.4} rad，原始扫转残差 P95 {:.3} rad{aux}{harmonic_report}。扫转 {sweep_voltage} mV，方向验证 {direction_voltage} mV",
        align.poles,
        align.direction,
        d.signum(),
        align.offset,
        align.p95
    ))
}

fn saved_phase_resistance(profile: &Words) -> Option<f32> {
    let rs = f32::from_bits(profile[W_RS]);
    (profile[W_FLAGS] & HAS_RL != 0 && (0.03..=40.0).contains(&rs)).then_some(rs)
}

fn identify(
    link: &mut Link<'_>,
    info: &Info,
    next: &mut Words,
    progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    if !info.calibrated {
        return Err("请先完成编码器校准".into());
    }
    let amplitude = resistance_amplitude(link, info, next, progress)?;
    let repeat = (amplitude * 4 / 5).max(150);
    progress(format!("采集 d 轴稳态电压与电流，激励 {amplitude} / {repeat} mV"));
    let mut r1 = fit::resistance(&link.trial(RES, 0, amplitude)?)?;
    let r2 = fit::resistance(&link.trial(RES, 0, repeat)?)?;
    if info.limits.motor_specific && !resistance_agrees(r1, r2) {
        let midpoint = (amplitude + repeat) / 2;
        progress(format!(
            "相电阻在 {amplitude} / {repeat} mV 下差异过大（{r1:.3} / {r2:.3} Ω），用较低的 {midpoint} mV 复测"
        ));
        r1 = fit::resistance(&link.trial(RES, 0, midpoint)?)?;
    }
    let rs = (r1 + r2) * 0.5;
    if !resistance_agrees(r1, r2) {
        return Err(format!("两次相电阻辨识结果不一致（{r1:.3} / {r2:.3} Ω）"));
    }
    let mv = info.limits.inductance_trial_mv(rs);
    progress(format!("相电阻 {rs:.3} Ω，采集 d 轴电感，激励 {mv} mV"));
    let ld = fit::inductance(&link.trial(LD, 0, mv)?, rs)?;
    progress("采集 q 轴电感".into());
    let lq = fit::inductance(&link.trial(LQ, 0, mv)?, rs)?;
    set_motor_rl(next, rs, ld, lq);
    Ok(format!(
        "相电阻 Rs {:.4} Ω，Ld {:.3} mH，Lq {:.3} mH。",
        rs,
        ld * 1000.0,
        lq * 1000.0
    ))
}

fn resistance_agrees(a: f64, b: f64) -> bool {
    (a - b).abs() <= 0.18 * (a + b) * 0.5
}

fn set_motor_rl(profile: &mut Words, rs: f64, ld: f64, lq: f64) {
    profile[W_FLAGS] = (profile[W_FLAGS] | HAS_RL) & !(HAS_CURRENT | HAS_PID | HAS_COG | FF_MASK | HALF_POSITION_P);
    profile[W_RS] = (rs as f32).to_bits();
    profile[W_LD] = (ld as f32).to_bits();
    profile[W_LQ] = (lq as f32).to_bits();
}

fn current_bandwidths(board: u8) -> &'static [f32] {
    match board {
        BOARD_YH_JM => &[180.0, 260.0, 350.0, 425.0],
        _ => &[180.0, 260.0, 350.0],
    }
}

#[derive(Clone)]
struct CurrentCandidate {
    bandwidth: f32,
    kp: f32,
    ki: f32,
    scores: Vec<f64>,
}

impl CurrentCandidate {
    fn median_score(&mut self, rounds: usize) -> Option<f64> {
        if self.scores.len() != rounds {
            return None;
        }
        self.scores.sort_by(f64::total_cmp);
        Some(self.scores[rounds / 2])
    }
}

fn tune(
    link: &mut Link<'_>,
    info: &Info,
    live: &Words,
    next: &mut Words,
    low_speed: bool,
    saved: &Words,
    history: Option<&std::path::Path>,
    curves: &mut Vec<ResponseCurve>,
    progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    if !info.calibrated || live[W_FLAGS] & HAS_RL == 0 {
        return Err("请先保存编码器校准和 R/L 辨识结果".into());
    }
    if !info.current_loop {
        return Err("请在电机页切换到电流内环".into());
    }
    let mut stage = *live;
    next[W_FLAGS] = (live[W_FLAGS] | HAS_CURRENT | HAS_PID) & !(HAS_COG | FF_MASK | HALF_POSITION_P);
    let rs = f32::from_bits(live[W_RS]);
    let l = (f32::from_bits(live[W_LD]) + f32::from_bits(live[W_LQ])) * 0.5;
    let rounds = if info.board == BOARD_YH_JM { 3 } else { 1 };
    let mut candidates = Vec::new();
    for &bw in current_bandwidths(info.board) {
        let wc = std::f32::consts::TAU * bw;
        let (kp, ki) = (l * wc, rs * wc);
        // Firmware v1 checks these limits before arming a trial.
        if !(0.01..=40.0).contains(&kp) || !(1.0..=80000.0).contains(&ki) {
            progress(format!("跳过 {bw:.0} Hz，PI 增益超出固件试验范围"));
            continue;
        }
        candidates.push(CurrentCandidate {
            bandwidth: bw,
            kp,
            ki,
            scores: Vec::new(),
        });
    }
    let mut responses = Vec::new();
    for round in 0..rounds {
        for c in &mut candidates {
            if c.scores.len() != round {
                continue;
            }
            progress(format!(
                "电流 PI {:.0} Hz，第 {}/{rounds} 轮",
                c.bandwidth,
                round + 1
            ));
            next[W_CUR_KP] = c.kp.to_bits();
            next[W_CUR_KI] = c.ki.to_bits();
            link.stage(&stage, next)?;
            stage = *next;
            let first = if round % 2 == 0 { 280 } else { -280 };
            let pos = link.trial(CURRENT, 0, first)?;
            let neg = link.trial(CURRENT, 0, -first)?;
            if round == 0 {
                let mut curve = ResponseCurve {axis:"d", points:Vec::new()};
                let diag = frequency::estimate(&pos, &neg, &mut curve.points);
                responses.push((c.kp.to_bits(), diag, curve));
            }
            let a = fit::current_score(&pos);
            let b = fit::current_score(&neg);
            if let (Some(a), Some(b)) = (a, b) {
                c.scores.push(a + b);
            }
        }
        candidates.reverse();
    }
    let mut qualified: Vec<_> = candidates
        .into_iter()
        .filter_map(|mut c| c.median_score(rounds).map(|score| (score, c)))
        .collect();
    if qualified.is_empty() {
        return Err("电流 PI 候选都未通过正反阶跃验证".into());
    }
    // Step response alone does not predict velocity-feedback noise sensitivity.
    // Start with the lowest bandwidth that passed every current-loop check.
    qualified.sort_by(|(_, a), (_, b)| a.bandwidth.total_cmp(&b.bandwidth));
    let mut report = tune_adaptive(link, info, live, next, &mut stage, &qualified, low_speed, saved, history, curves, progress)?;
    if let Some((_, freq, curve)) = responses.into_iter().find(|(kp,_,_)| *kp == next[W_CUR_KP]) {
        curves.push(curve);
        report.push_str(&format!("\nd 轴 {freq}"));
    }
    Ok(report)
}

fn adaptive_velocity_goals(gear: f64, low_speed: bool) -> Result<[i16; 3], String> {
    if !gear.is_finite() || gear <= 0.0 { return Err("减速比无效".into()); }
    // Budget against the displacement acceptance peak (1.5x target plus
    // 0.1 motor rad/s), retaining 5% margin under the unchanged travel guard.
    let travel_output = (gear * 0.85).clamp(3.0, 26.0) / gear;
    let scale = ((0.95 * travel_output / 1.675 - 0.1 / gear) / 1.50).min(4.5 / gear).min(1.0);
    let targets = if low_speed { [350.0, 650.0, 1000.0] } else { [650.0, 800.0, 1000.0] };
    let goals = targets.map(|v| (v * scale).floor().max(100.0) as i16);
    if goals[0] + 10 >= goals[1] || goals[1] + 10 >= goals[2] {
        return Err("现有行程/速度保护范围不足以完成三档自动整定".into());
    }
    Ok(goals)
}

fn adaptive_velocity_kp_limit(board: u8) -> f32 {
    // JM low-speed breakaway needs more P damping on some geared motors.
    // This is a search bound, not an acceptance or trial-current exemption.
    if board == BOARD_YH_JM { 0.100 } else { 0.035 }
}

fn valid_adaptive_velocity_gains(board: u8, (kp, ki): (f32, f32)) -> bool {
    (0.0005..=adaptive_velocity_kp_limit(board)).contains(&kp) && (0.001..=0.30).contains(&ki)
}

fn saved_velocity_baseline(board: u8, live: &Words) -> Option<(f32, f32)> {
    let gains = (f32::from_bits(live[W_VEL_KP]), f32::from_bits(live[W_VEL_KI]));
    (live[W_FLAGS] & HAS_PID != 0 && valid_adaptive_velocity_gains(board, gains)).then_some(gains)
}

fn adaptive_velocity_seeds(board: u8, baseline: Option<(f32, f32)>) -> Vec<(f32, f32)> {
    let mut seeds = Vec::new();
    let mut add = |gains| {
        if valid_adaptive_velocity_gains(board, gains) && !seeds.contains(&gains) { seeds.push(gains); }
    };
    if let Some((kp, ki)) = baseline.filter(|g| valid_adaptive_velocity_gains(board, *g)) {
        // Preserve this device's exact saved gains first, then reduce one gain
        // at a time. A saved flag is a starting point, never an acceptance bypass.
        add((kp, ki));
        add((kp, ki * 0.5));
        add((kp * 0.75, ki));
    }
    let defaults = if board == BOARD_YH_ESC_G4 {
        [(0.012, 0.032), (0.016, 0.032), (0.012, 0.064), (0.016, 0.064)]
    } else {
        // Retain the JM-family nominal controller and bounded lower-I starts.
        // Gear ratio adjusts motion budgets, not these output-axis PI gains.
        [(0.008, 0.080), (0.008, 0.040), (0.012, 0.040), (0.012, 0.080)]
    };
    for gains in defaults { add(gains); }
    seeds
}

fn adaptive_bootstrap_seeds(board: u8, baseline: Option<(f32, f32)>) -> Vec<(f32, f32)> {
    let Some(baseline) = baseline.filter(|g| valid_adaptive_velocity_gains(board, *g)) else {
        return adaptive_velocity_seeds(board, None).into_iter().take(3).collect();
    };
    let mut seeds: Vec<_> = adaptive_velocity_seeds(board, Some(baseline)).into_iter().take(2).collect();
    // Reserve room for board defaults: a saved controller may no longer suit
    // the plant/filter, so all bootstrap slots must not surround that baseline.
    for gains in adaptive_velocity_seeds(board, None).into_iter().take(2) {
        if !seeds.contains(&gains) { seeds.push(gains); }
    }
    seeds
}

#[cfg(test)]
fn adaptive_velocity_search(board:u8, baseline:Option<(f32,f32)>, bootstrap:Option<(f32,f32)>,
    evaluate:impl FnMut(f32,f32)->Result<(f64,bool),String>) -> Result<Option<(f32,f32)>,String> {
    search_with_model(None,board,baseline,bootstrap,evaluate)
}

fn search_with_model(model_seed:Option<(f32,f32)>,
    board: u8, baseline: Option<(f32, f32)>, bootstrap: Option<(f32, f32)>,
    mut evaluate: impl FnMut(f32, f32) -> Result<(f64, bool), String>,
) -> Result<Option<(f32, f32)>, String> {
    let baseline = baseline.filter(|g| valid_adaptive_velocity_gains(board, *g));
    let bootstrap = bootstrap.filter(|g| valid_adaptive_velocity_gains(board, *g));
    let mut pending = adaptive_velocity_seeds(board, baseline);
    if let Some(gains) = bootstrap {
        if Some(gains) != baseline {
            pending.retain(|g| *g != gains);
            let priority = usize::from(baseline.is_some());
            pending.insert(priority, gains);
        }
    }
    if board == BOARD_YH_JM {
        // Reserve P-only probes before defaults/I variants consume the finite
        // budget. Retest local saved gains and the successful learning PI first;
        // then retain that learning controller's Ki while increasing damping.
        let anchor = bootstrap.or(baseline).unwrap_or(pending[0]);
        let mut priority = Vec::new();
        for gains in baseline.into_iter().chain(bootstrap) {
            if !priority.contains(&gains) { priority.push(gains); }
        }
        if priority.is_empty() { priority.push(pending[0]); }
        for kp in [0.040, 0.050, 0.065, 0.080, 0.100] {
            let gains = (kp, anchor.1);
            if kp > anchor.0 && !priority.contains(&gains) { priority.push(gains); }
        }
        // Do not require a P-only candidate to pass before probing more I at
        // the P ceiling: weak defaults could otherwise exhaust all 12 slots.
        let higher_i = (adaptive_velocity_kp_limit(board), (anchor.1 * 1.5).min(0.30));
        if !priority.contains(&higher_i) { priority.push(higher_i); }
        for gains in pending {
            if !priority.contains(&gains) { priority.push(gains); }
        }
        pending = priority;
    }
    if let Some(seed) = model_seed.filter(|g| valid_adaptive_velocity_gains(board,*g)) {
        pending.retain(|g| *g != seed);
        pending.insert(0, seed);
    }
    let mut tested = Vec::new();
    let mut best = (f64::INFINITY, pending[0]);
    while tested.len() < 12 {
        if pending.is_empty() {
            let (kp, ki) = best.1;
            // Change P and I independently around measured best performance.
            for mut pair in [(kp * 0.75, ki), (kp * 1.25, ki), (kp, ki * 0.5), (kp, ki * 1.5)] {
                // Generated JM neighbours may land exactly on the limits;
                // reject invalid saved inputs rather than silently clamping them.
                // Keep the non-JM search order and rejection policy unchanged.
                if board == BOARD_YH_JM {
                    pair = (pair.0.clamp(0.0005, adaptive_velocity_kp_limit(board)), pair.1.clamp(0.001, 0.30));
                }
                if valid_adaptive_velocity_gains(board, pair) && !tested.contains(&pair) && !pending.contains(&pair) { pending.push(pair); }
            }
            if pending.is_empty() { break; }
        }
        let gains = pending.remove(0);
        if tested.contains(&gains) { continue; }
        tested.push(gains);
        let (cost, passed) = evaluate(gains.0, gains.1)?;
        if passed {
            // A first passing JM controller can retain ripple or tracking bias.
            // Try P once, then I once at the selected P. Each still needs the
            // complete evaluation; this is not an iterative refinement loop.
            let mut selected = (cost, gains);
            if board == BOARD_YH_JM {
                for refine_p in [true, false] {
                    if tested.len() >= 12 { break; }
                    let refinement = if refine_p {
                        let limit = adaptive_velocity_kp_limit(board);
                        // Snap a mathematically boundary-reaching P to the
                        // exact bound: 0.080*1.25 rounds one ULP below 0.100.
                        let kp = if selected.1.0 >= limit / 1.25 { limit } else { selected.1.0 * 1.25 };
                        (kp, selected.1.1)
                    } else { (selected.1.0, (selected.1.1 * 1.5).min(0.30)) };
                    if !valid_adaptive_velocity_gains(board, refinement) || tested.contains(&refinement) { continue; }
                    tested.push(refinement);
                    let (refined_cost, refined_passed) = evaluate(refinement.0, refinement.1)?;
                    if refined_passed && refined_cost.is_finite()
                        && (!selected.0.is_finite() || refined_cost < selected.0) {
                        selected = (refined_cost, refinement);
                    }
                }
            }
            return Ok(Some(selected.1));
        }
        if cost.is_finite() && cost < best.0 { best = (cost, gains); }
    }
    Ok(None)
}

fn stage_gains(link: &mut Link<'_>, stage: &mut Words, next: &Words) -> Result<(), String> {
    link.stage(stage, next)?;
    *stage = *next;
    Ok(())
}

fn pack_cogging(next: &mut Words, map: &[i16; POINTS]) {
    next[W_FLAGS] |= HAS_COG;
    for (i, pair) in map.chunks_exact(2).enumerate() {
        next[TABLE + i] = u32::from(pair[0] as u16) | (u32::from(pair[1] as u16) << 16);
    }
}

fn check_cogging_improvement(off: (f64, f64), on: (f64, f64)) -> Result<String, String> {
    let detail = format!("速度纹波 RMS {:.4} → {:.4} rad/s，峰值电流 {:.3} → {:.3} A", off.0, on.0, off.1, on.1);
    if on.0 >= off.0 * 0.98 || on.1 > off.1 + 0.18 {
        Err(format!("补偿未通过复测，{detail}"))
    } else { Ok(detail) }
}

fn bootstrap_scan_quality(rms: f64, goal: i16) -> Result<String, String> {
    let limit = f64::from(goal) * 0.001 * 0.50;
    let detail = format!("预整定扫描 RMS {rms:.4} rad/s，临时采集上限 {limit:.4} rad/s；仅判定数据可用于学习，不代表最终整定通过");
    if goal <= 0 || !rms.is_finite() || rms < 0.0 || rms >= limit {
        Err(format!("拒绝预整定扫描：{detail}"))
    } else { Ok(detail) }
}

fn scan_velocity_all_angles(
    link: &mut Link<'_>, info: &Info, goal: i16, progress: &mut dyn FnMut(String),
) -> Result<Result<(f64, String), String>, String> {
    let mut runs = [Vec::new(), Vec::new()];
    for (index, sign) in [(0, 1), (1, -1)] {
        for round in 0..4 {
            progress(format!("全角速度验证 {:+} mrad/s，第 {} 段", sign * goal, round + 1));
            let samples = link.trial(COG_CHECK, 0, sign * goal)
                .map_err(|e| format!("全角验证 {:+} mrad/s：{e}；已终止整定，未保存参数", sign * goal))?;
            runs[index].push(samples);
            let (turns, count) = match fit::velocity_scan_progress(info, &runs[index], sign * goal) {
                Ok(value) => value,
                Err(reason) => return Ok(Err(reason)),
            };
            progress(format!("{:+} mrad/s 机械角覆盖 {count}/{POINTS}，有效段内行程 {turns:.3} 圈", sign * goal));
            if count >= POINTS * 15 / 16 && turns >= 1.0 { break; }
        }
    }
    let report = fit::velocity_segments_report(info, [&runs[0], &runs[1]], goal)?;
    progress(report.clone());
    Ok(fit::velocity_segments_score(info, [&runs[0], &runs[1]], goal).map(|score| (score, report)))
}

type CoggingSegments = [Vec<Vec<Sample>>; 2];

fn slow_cogging_plan(gear: f64) -> Result<(i16, usize), String> {
    cogging_plan_for_speed(gear, 0.8)
}

fn cogging_plan_for_speed(gear: f64, requested_motor_speed: f64) -> Result<(i16, usize), String> {
    if !gear.is_finite() || gear <= 0.0 { return Err("齿槽扫描减速比无效".into()); }
    if !requested_motor_speed.is_finite() || !(0.0..=4.5).contains(&requested_motor_speed) || requested_motor_speed == 0.0 {
        return Err("齿槽预整定电机轴速度无效".into());
    }
    let goal = (requested_motor_speed * 1000.0 / gear).round().clamp(70.0, 3500.0) as i16;
    let motor_speed = f64::from(goal) * 0.001 * gear;
    if motor_speed > 4.5 { return Err("减速比超出齿槽预整定扫描范围".into()); }
    let duration = (0.9 + 3.05 * std::f64::consts::TAU / motor_speed).clamp(2.6, 9.8);
    let count = (2.0 * std::f64::consts::TAU / (motor_speed * (duration - 0.65))).ceil() as usize;
    if !(1..=4).contains(&count) { return Err("慢速齿槽扫描所需段数超过自动试验预算".into()); }
    Ok((goal, count))
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct BootstrapCandidate {
    gains: (f32, f32),
    scan_goal: i16,
    minimum_segments: usize,
}

fn adaptive_bootstrap_plan(board: u8, gear: f64, baseline: Option<(f32, f32)>) -> Result<Vec<BootstrapCandidate>, String> {
    let slow = slow_cogging_plan(gear)?;
    let baseline = baseline.filter(|g| valid_adaptive_velocity_gains(board, *g));
    if board != 1 {
        return Ok(adaptive_bootstrap_seeds(board, baseline).into_iter().map(|gains|
            BootstrapCandidate { gains, scan_goal: slow.0, minimum_segments: slow.1 }).collect());
    }
    // At most five complete, independent attempts per current controller.
    // JM's slow scan can stick even when the final target range is reachable.
    // Keep the saved/nominal starts, reserving a higher-P and faster-scan option.
    let faster = cogging_plan_for_speed(gear, 1.6)?;
    // Some JM motors cannot traverse cogging smoothly at 0.8 or 1.6 rad/s.
    // This last resort remains below the 4.5 rad/s scan cap and 5 rad/s map
    // fade, and only changes the learning speed, never final acceptance.
    let fastest = cogging_plan_for_speed(gear, 3.0)?;
    let starts = match baseline {
        Some(saved) => [saved, (0.008, 0.080)],
        None => [(0.008, 0.080), (0.020, 0.080)],
    };
    let mut plan = Vec::new();
    for (gains, scan) in [(starts[0], slow), (starts[1], slow), ((0.030, 0.080), slow),
        ((0.030, 0.080), faster), ((0.030, 0.080), fastest)] {
        let candidate = BootstrapCandidate { gains, scan_goal: scan.0, minimum_segments: scan.1 };
        if !plan.contains(&candidate) { plan.push(candidate); }
    }
    Ok(plan)
}

fn adaptive_current_candidates(board: u8, current: &[(f64, CurrentCandidate)]) -> Vec<&CurrentCandidate> {
    if board != 1 {
        // Preserve the already-validated G4 and other-board trial ordering.
        return current.iter().take(2).map(|(_, candidate)| candidate).collect();
    }
    let mut qualified: Vec<_> = current.iter()
        .filter(|(score, candidate)| score.is_finite() && *score >= 0.0
            && candidate.bandwidth.is_finite() && candidate.bandwidth > 0.0)
        .collect();
    qualified.sort_by(|(_, a), (_, b)| a.bandwidth.total_cmp(&b.bandwidth));
    let Some((_, lowest)) = qualified.first().copied() else { return Vec::new(); };
    let mut selected = vec![lowest];
    // All inputs already passed the repeated bidirectional current steps.
    // Reserve the second attempt for measured response quality, not simply
    // the next-lowest bandwidth; never manufacture a model-specific winner.
    if let Some((_, best)) = qualified.into_iter().skip(1)
        .min_by(|(a, ca), (b, cb)| a.total_cmp(b).then(ca.bandwidth.total_cmp(&cb.bandwidth))) {
        selected.push(best);
    }
    selected
}

// Transport/device faults abort immediately (outer Err). Invalid measured
// tracking or coverage rejects this controller candidate (inner Err).
fn capture_cogging_segments(
    link: &mut Link<'_>, info: &Info, kind: u8, goal: i16, minimum: usize,
    fixed_counts: Option<[usize; 2]>, progress: &mut dyn FnMut(String),
) -> Result<Result<CoggingSegments, String>, String> {
    let mut data = [Vec::new(), Vec::new()];
    for (direction, sign) in [(0, 1), (1, -1)] {
        let required = fixed_counts.map_or(minimum, |counts| counts[direction]);
        let maximum = fixed_counts.map_or((minimum + 2).min(6), |counts| counts[direction]);
        let mut ready = false;
        for index in 0..maximum {
            progress(format!("{}齿槽扫描 {:+} mrad/s，第 {} 段", if kind == COG { "关闭补偿" } else { "暂存补偿复测" }, sign * goal, index + 1));
            data[direction].push(link.trial(kind, 0, sign * goal)
                .map_err(|e| format!("齿槽扫描 {:+} mrad/s 第{}段：{e}；未保存参数", sign * goal, index + 1))?);
            match fit::cogging_scan_progress(info, &data[direction], sign * goal) {
                Ok((turns, coverage, complete)) => {
                    progress(format!("{:+} mrad/s 有效分段行程 {turns:.3} 圈，角度覆盖 {coverage}/{POINTS}", sign * goal));
                    ready = complete;
                    if ready && index + 1 >= required { break; }
                }
                Err(reason) => {
                    let diagnostic = scan_diagnostics::report(data[direction].last().unwrap(), sign * goal, info.cpr, info.gear);
                    return Ok(Err(format!("{reason}\n{diagnostic}")));
                }
            }
        }
        if !ready { return Ok(Err(format!("{:+} mrad/s 分段扫描仍未满足两圈行程、角度覆盖和真实节点样本要求", sign * goal))); }
    }
    Ok(Ok(data))
}

fn validate_adaptive_velocity(
    link: &mut Link<'_>, info: &Info, order: [i16; 3], gains: (f32, f32),
    has_map: bool, progress: &mut dyn FnMut(String),
) -> Result<(f64, Vec<String>, Vec<String>), String> {
    let (kp, ki) = gains;
    let label = if has_map { "带表" } else { "无齿槽补偿" };
    let mut cost = 0.0;
    let mut tested_pairs = 0;
    let mut failures = Vec::new();
    let mut reports = Vec::new();
    for goal in order {
        for sign in [1, -1] {
            progress(format!("{label} PI {kp:.4}/{ki:.4}，斜坡速度 {:+} mrad/s", sign * goal));
            let samples = link.trial(VELOCITY, if has_map { 2 } else { 1 }, sign * goal)
                .map_err(|e| format!("速度 PI {kp:.5}/{ki:.5}，目标 {:+} mrad/s：{e}；已终止整定，未保存参数", sign * goal))?;
            if samples.len() != 359 {
                return Err(format!("速度斜坡 {:+} mrad/s 采样不完整，收到 {} / 359 点，未保存参数", sign * goal, samples.len()));
            }
            let report = fit::velocity_trial_report(info, &samples, sign * goal)?;
            progress(report.clone()); reports.push(report);
            cost += fit::velocity_search_cost(info, &samples, sign * goal);
            if let Err(reason) = fit::velocity_trial_score(info, &samples, sign * goal) {
                failures.push(format!("{:+} mrad/s：{reason}", sign * goal));
            }
        }
        tested_pairs += 1;
        // A rejected pair cannot qualify by passing another speed, and must
        // not be subjected to a longer scan. All three pairs are mandatory
        // before any accepted controller, with or without compensation.
        if !failures.is_empty() { break; }
    }
    if failures.is_empty() {
        for goal in order {
            match scan_velocity_all_angles(link, info, goal, progress)? {
                Ok((value, report)) => { cost += value; reports.push(report); }
                Err(reason) => { failures.push(format!("{goal} mrad/s 全角复测：{reason}")); break; }
            }
        }
    }
    if !failures.is_empty() { cost = cost / tested_pairs as f64 + 2.0 * failures.len() as f64; }
    Ok((cost, reports, failures))
}

enum FinalCoggingRejection { Benefit(String), Tracking(String) }

fn verify_final_cogging_benefit(
    link: &mut Link<'_>, info: &Info, goal: i16, minimum_segments: usize,
    validate_tracking: bool, progress: &mut dyn FnMut(String),
) -> Result<Result<String, FinalCoggingRejection>, String> {
    // Only a completed OFF/ON quality rejection is recoverable. Bad scans,
    // malformed data and device/transport errors remain terminal.
    let off = capture_cogging_segments(link, info, COG, goal, minimum_segments, None, progress)??;
    let on = capture_cogging_segments(link, info, COG_CHECK, goal, minimum_segments,
        Some([off[0].len(), off[1].len()]), progress)??;
    let benefit = fit::cogging_benefit(info, [&off[0], &off[1]], [&on[0], &on[1]], goal)?;
    if validate_tracking {
        progress(format!("最终补偿开启数据重新验收：{}", fit::velocity_segments_report(info, [&on[0], &on[1]], goal)?));
        if let Err(reason) = fit::velocity_segments_score(info, [&on[0], &on[1]], goal) {
            return Ok(Err(FinalCoggingRejection::Tracking(format!("最终补偿开启后的 {goal} mrad/s 跟踪未通过：{reason}"))));
        }
    }
    Ok(benefit.map_err(FinalCoggingRejection::Benefit))
}

fn tune_adaptive(
    link: &mut Link<'_>, info: &Info, live: &Words, next: &mut Words,
    stage: &mut Words, current: &[(f64, CurrentCandidate)], low_speed: bool, saved: &Words, history_dir: Option<&std::path::Path>, curves: &mut Vec<ResponseCurve>, progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    let baseline = saved_velocity_baseline(info.board, saved);
    let goals = adaptive_velocity_goals(info.gear, low_speed)?;
    let order = if low_speed { [goals[1], goals[0], goals[2]] } else { goals };
    let scope = if low_speed { "包含更低速度" } else { "标准低速" };
    progress(format!("ATN2 自动整定（{scope}）：暂存预整定→齿槽验证→{} / {} / {} mrad/s 多角度验证→位置验证；全部通过才生成可保存结果。仅验收选定的实际三档，不代表其他转速。电机需可连续正反转", goals[0], goals[1], goals[2]));
    progress("采用固定低速工程容差：反馈与20 ms位移差分分别验收，绝对容差按减速比缩放；均值/分角区均值仍为±20%，硬件保护不变".into());
    for goal in goals { progress(fit::velocity_policy_report(info, goal)?); }
    match baseline {
        Some((kp, ki)) => progress(format!("优先复测本节点已保存速度 PI {kp:.5}/{ki:.5}；预整定及精整定均须重新验证，不按减速比倍乘增益")),
        None => progress("本节点无有效且在搜索边界内的已保存速度 PI，使用对应板卡的初始候选；不复制其他电机的整定结果".into()),
    }
    progress(format!("速度 PI 搜索边界 Kp 0.0005～{:.3}、Ki 0.001～0.30，精整定最多12组；保护或通信错误立即终止", adaptive_velocity_kp_limit(info.board)));
    if info.board == BOARD_YH_JM {
        progress("JM 优先复测已保存/成功预整定 PI，再固定预整定 Ki 逐档探测更高 Kp 0.040/0.050/0.065/0.080/0.100，随后预留一组上限 Kp / Ki×1.5 候选；全部计入12组预算，试验电流及最终验收不变".into());
        progress("JM 首组完整通过后，在12组总预算内先试一次 Kp×1.25，再在选定 Kp 下试一次 Ki×1.5；增益夹紧去重，不迭代；仅同样完整通过且评分更优才采用，否则保留原通过值；保护/通信错误仍终止".into());
    }
    let bootstrap_plan = adaptive_bootstrap_plan(info.board, info.gear, baseline)?;
    if info.board == BOARD_YH_JM {
        progress("JM 预整定每档电流环最多5组：保留原慢扫和约1.6 rad/s备选，仍未通过时才追加约3.0 rad/s电机轴扫描；不同速度不混合，欠速/RMS及最终三档验收不变".into());
    }
    let mut bootstrap = None;
    let mut q_responses = Vec::new();
    let mut without_map = None;
    let mut rejected = Vec::new();
    let current_candidates = adaptive_current_candidates(info.board, current);
    let mut direct = None;
    if current_candidates.is_empty() { return Err("无有效的合格电流环评分，未保存参数".into()); }
    if info.board == BOARD_YH_JM {
        progress("JM 预整定最多两档合格电流环：先最低带宽，再选其余档中实测阶跃得分最佳者；不固定选择第二低带宽".into());
    }
    'bootstrap: for candidate in current_candidates {
        next[W_CUR_KP] = candidate.kp.to_bits();
        next[W_CUR_KI] = candidate.ki.to_bits();
        stage_gains(link, stage, next)?;
        progress(format!("电流环 {:.0} Hz，q 轴双向 180 mA 阶跃复核",candidate.bandwidth));
        let a=link.trial(CURRENT,1,180)?;
        let b=link.trial(CURRENT,1,-180)?;
        if a.len()<700 || b.len()<700 {return Err("q 轴采样不完整".into())}
        let mut curve = ResponseCurve {axis:"q", points:Vec::new()};
        let diag = frequency::estimate(&a, &b, &mut curve.points);
        q_responses.push((candidate.kp.to_bits(), diag, curve));
        if fit::current_score(&a).is_none() || fit::current_score(&b).is_none() {
            rejected.push(format!("{:.0} Hz q 轴阶跃未通过",candidate.bandwidth));
            continue;
        }
        for &plan in &bootstrap_plan {
            let (kp, ki) = plan.gains;
            let (scan_goal, minimum_segments) = (plan.scan_goal, plan.minimum_segments);
            next[W_FLAGS] &= !HAS_COG;
            next[W_VEL_KP] = kp.to_bits();
            next[W_VEL_KI] = ki.to_bits();
            stage_gains(link, stage, next)?;
            if direct.is_none() {
                direct=Some((candidate.clone(),*next,plan));
            }
            progress(format!("RAM 预整定：电流 {:.0} Hz，速度 PI {kp:.4}/{ki:.4}，双向扫描 {scan_goal} mrad/s", candidate.bandwidth));
            let off = match capture_cogging_segments(link, info, COG, scan_goal, minimum_segments, None, progress)? {
                Ok(data) => data,
                Err(reason) => { progress(reason.clone()); rejected.push(reason); continue; }
            };
            let off_refs = [&off[0][..], &off[1][..]];
            let fitted = fit::cogging_interpolated(info, off_refs, scan_goal)
                .and_then(|map| fit::ripple_segments(info, off_refs, off_refs, scan_goal).map(|r| (map, r.0)));
            let (map, off_ripple) = match fitted {
                Ok(value) => value,
                Err(reason) => { progress(reason.clone()); rejected.push(reason); continue; }
            };
            match bootstrap_scan_quality(off_ripple.0, scan_goal) {
                Ok(detail) => progress(detail),
                Err(reason) => {
                    let detail = format!("预整定 PI {kp:.4}/{ki:.4}：{reason}");
                    progress(detail.clone()); rejected.push(detail); continue;
                }
            }
            if without_map.is_none() {
                let mut fallback = *next;
                fallback[W_FLAGS] &= !HAS_COG;
                // Preserve inactive table data for parameter round trips.
                fallback[TABLE..].copy_from_slice(&live[TABLE..]);
                without_map = Some((candidate.clone(), fallback, plan));
            }
            pack_cogging(next, &map);
            stage_gains(link, stage, next)?;
            let on = match capture_cogging_segments(link, info, COG_CHECK, scan_goal, minimum_segments,
                Some([off[0].len(), off[1].len()]), progress)? {
                Ok(data) => data,
                Err(reason) => { progress(reason.clone()); rejected.push(reason); continue; }
            };
            let check = fit::cogging_benefit(info, off_refs, [&on[0], &on[1]], scan_goal)?;
            match check {
                Ok(detail) => {
                    progress(format!("暂存齿槽表通过：{detail}；继续低速验证，尚未保存"));
                    bootstrap = Some((candidate.clone(), plan));
                    break 'bootstrap;
                }
                Err(reason) => { progress(reason.clone()); rejected.push(reason); }
            }
        }
    }
    let (current, selected_plan) = match bootstrap {
        Some(selected) => selected,
        None => match without_map.or(direct) {
            Some((current, fallback, plan)) => {
                *next = fallback;
                stage_gains(link, stage, next)?;
                progress("未获得可靠齿槽表；关闭补偿继续同等标准的三档低速、全角和位置验证，尚未保存".into());
                (current, plan)
            }
            None => return Err(format!("无法建立稳定的暂存速度控制器，未保存参数\n{}", rejected.join("\n"))),
        },
    };
    let (scan_goal, minimum_segments) = (selected_plan.scan_goal, selected_plan.minimum_segments);
    progress(format!("已选预整定 PI {:.5}/{:.5}，齿槽采集速度 {scan_goal} mrad/s（电机轴 {:.3} rad/s）；最终增益复核沿用该扫描计划，尚未保存",
        selected_plan.gains.0, selected_plan.gains.1, f64::from(scan_goal) * 0.001 * info.gear));
    let has_map = next[W_FLAGS] & HAS_COG != 0;
    rejected.clear();
    let mut passed_velocity_reports = Vec::new();
    let successful_bootstrap = (info.board == BOARD_YH_JM).then_some(selected_plan.gains);
    let model = measure_mechanics(link, info, stage, next, goals, progress)?;
    let gains = search_with_model(model.as_ref().and_then(|m|m.seed), info.board, baseline, successful_bootstrap, |kp, ki| {
        next[W_VEL_KP] = kp.to_bits();
        next[W_VEL_KI] = ki.to_bits();
        stage_gains(link, stage, next)?;
        let (cost, reports, failures) = validate_adaptive_velocity(link, info, order, (kp, ki), has_map, progress)?;
        if failures.is_empty() { passed_velocity_reports.push(((kp, ki), reports)); return Ok((cost, true)); }
        let detail = format!("Kp {kp:.5} / Ki {ki:.5}，{}", failures.join("；"));
        progress(detail.clone());
        rejected.push(detail);
        Ok((cost, false))
    })?.ok_or_else(|| format!("速度 PI 未通过三档速度与多角度双向验证，未保存参数\n{}", rejected.join("\n")))?;
    let mut accepted_reports = passed_velocity_reports.into_iter().find(|(pair, _)| *pair == gains)
        .map(|(_, reports)| reports).ok_or_else(|| "所选速度 PI 缺少完整验收报告，未保存参数".to_string())?;
    let mut gains = gains;
    let mut history = Vec::new();
    let original = *next;
    let mut attempts = 0;
    let mut trigger = history_dir.and_then(|dir| stability::prior_failure(dir, link.node, info, saved, gains.0));
    let zero = info.gear > 1.0 && !info.abs_unknown
        && saved[W_FLAGS] & HAS_ENC != 0 && (saved[W_ENC] ^ next[W_ENC]) & 0xff00 == 0;
    loop {
        if let Some(reason) = trigger.take() {
            attempts += 1;
            if attempts > 2 {
                return Err(format!("降低速度 Kp 后位置保持振荡仍存在，未保存参数。{reason}"));
            }
            let reduced = (gains.0 * 0.5, gains.1);
            let note = format!("位置稳定性复核，速度 Kp {:.5} → {:.5}，Ki {:.5}，重验三档双向速度、补偿和位置。{reason}", gains.0,gains.0*0.5,gains.1);
            progress(note.clone()); history.push(note);
            if !valid_adaptive_velocity_gains(info.board, reduced) { return Err("速度 Kp 回退超出搜索边界，未保存参数".into()); }
            *next = original;
            next[W_VEL_KP] = reduced.0.to_bits(); next[W_VEL_KI] = reduced.1.to_bits();
            stage_gains(link, stage, next)?;
            let (_, reports, errors) = validate_adaptive_velocity(link,info,order,reduced,has_map,progress)?;
            if errors.is_empty() {
                gains = reduced;
                accepted_reports = reports;
            } else if attempts == 1 {
                let note = format!("共用低增益速度跟踪不达标，保留速度模式 Kp {:.5}，仅位置模式速度 Kp 减半至 {:.5}，重新验收。{}",gains.0,reduced.0,errors.join("；"));
                progress(note.clone()); history.push(note);
                next[W_FLAGS] |= HALF_POSITION_P;
                next[W_VEL_KP] = gains.0.to_bits();
                stage_gains(link,stage,next)?;
                let (_, reports, errors) = validate_adaptive_velocity(link,info,order,gains,has_map,progress)?;
                if !errors.is_empty() { return Err(format!("速度重新验证失败，未保存参数。{}",errors.join("；"))); }
                accepted_reports = reports;
            } else {
                return Err(format!("位置保持振荡降档后速度跟踪不达标，未保存参数。{}",errors.join("；")));
            }
        }
        next[W_VEL_KP] = gains.0.to_bits();
        next[W_VEL_KI] = gains.1.to_bits();
        // Changing the gains can change compensation effectiveness. Verify the map
        // with the final gains as well as the bootstrap gains used for fitting it.
        stage_gains(link, stage, next)?;
        let compensation = if has_map {
            progress(format!("用最终速度 PI 在 {scan_goal} mrad/s 复核齿槽开关效果"));
            let mut benefit_goal = scan_goal;
            let mut benefit = verify_final_cogging_benefit(link, info, scan_goal, minimum_segments, goals.contains(&scan_goal), progress)?;
            if let Err(FinalCoggingRejection::Benefit(reason)) = &benefit {
                if scan_goal != goals[0] {
                    // A faster learning scan need not show the same benefit as
                    // the low-speed range already validated with these exact gains
                    // and this table. Allow one comparison at its lowest goal.
                    let (goal, segments) = cogging_plan_for_speed(info.gear, f64::from(goals[0]) * 0.001 * info.gear)?;
                    if goal != goals[0] { return Err("齿槽收益复核速度与实际低速验收目标不一致，未保存参数".into()); }
                    progress(format!("学表速度 {scan_goal} mrad/s 的最终补偿收益不足：{reason}；保持同一 PI 和表，在已通过验收的最低档 {goal} mrad/s 追加一次双向开关复核，仍要求改善2%且峰值电流增量≤0.18 A"));
                    benefit_goal = goal;
                    benefit = verify_final_cogging_benefit(link, info, goal, segments, true, progress)?;
                }
            }
            match benefit {
                Ok(detail) => format!("启用256点齿槽表（学表 {scan_goal} mrad/s，最终收益复核 {benefit_goal} mrad/s）：{detail}"),
                Err(FinalCoggingRejection::Benefit(reason) | FinalCoggingRejection::Tracking(reason)) => {
                    progress(format!("最终齿槽收益复核未通过：{reason}；关闭补偿，固定已选 PI {:.5}/{:.5}，完整重做相同三档双向斜坡、原始角/全角及位置验证；尚未保存", gains.0, gains.1));
                    next[W_FLAGS] &= !HAS_COG;
                    next[TABLE..].copy_from_slice(&live[TABLE..]);
                    stage_gains(link, stage, next)?;
                    let (_, reports, failures) = validate_adaptive_velocity(link, info, order, gains, false, progress)?;
                    if !failures.is_empty() {
                        return Err(format!("关闭齿槽补偿后，同一速度 PI 未通过完整三档验证，未保存参数：{}", failures.join("；")));
                    }
                    accepted_reports = reports;
                    "最终补偿收益不足，已关闭齿槽表；同一 PI 重新通过全部三档验证".into()
                }
            }
        } else { "齿槽表未提供可验证改善，本次保持关闭".into() };
        if let Some(model) = &model {
            accepted_reports.push(model.report.clone());
            let outcome = verify_ff(link, info, stage, next, order, model.friction_ma, progress)?;
            progress(outcome.clone());
            accepted_reports.push(outcome);
        }
        let result = stability::qualify(link,info,stage,next,zero,&mut accepted_reports,progress)?;
        let (position, grade) = match result {
            Ok(v) => v,
            Err(PositionFailure::Oscillation(reason)) => {
                if next[W_FLAGS] & HALF_POSITION_P != 0 { gains.0 *= 0.5; }
                trigger = Some(reason);
                continue;
            }
            Err(PositionFailure::Tracking(reason)) => return Err(reason),
        };
        if let Some((_, freq, curve)) = q_responses.into_iter().find(|(kp,_,_)| *kp == next[W_CUR_KP]) {
            curves.push(curve);
            accepted_reports.push(format!("q 轴 {freq}"));
        }
        accepted_reports.splice(0..0,history);
        accepted_reports.push(format!("位置模式内层速度 Kp {:.5}，Ki {:.5}", stability::effective_kp(next),gains.1));
        return Ok(format!("电流 PI {:.5}/{:.2}（{:.0} Hz），速度 PI {:.5}/{:.5}，位置 PID {:.1}/{:.2}/{:.2}。选定范围：{scope}；实际 {} / {} / {} mrad/s 双向斜坡、位移差分、全角速度及±200/±20 mrad位置验证通过固定低速工程验收；{grade}，电机端折算位置末段平均残差绝对值≤10 mrad、范围≤3 mrad（采样分辨率1 mrad）。未验证其他速度，不代表全速度范围达标。{compensation}。全部增益和补偿设置作为一组保存\n{}",
            current.kp, current.ki, current.bandwidth, gains.0, gains.1,
            position.1, position.2, position.3, goals[0], goals[1], goals[2], accepted_reports.join("\n")));
    }
}

type PositionChoice = (f64, f32, f32, f32);

fn put_position_gains(next: &mut Words, kp: f32, ki: f32, kd: f32) {
    next[W_POS_KP] = kp.to_bits(); next[W_POS_KI] = ki.to_bits(); next[W_POS_KD] = kd.to_bits();
}
fn position_stage(link: &mut Link<'_>, info: &Info, stage: &mut Words, next: &mut Words,
    accepted_reports: &mut Vec<String>, progress: &mut dyn FnMut(String),
) -> Result<(PositionChoice, &'static str), String> {
    position_attempt(link, info, stage, next, false, accepted_reports, progress)?.map_err(PositionFailure::message)
}

fn position_attempt(link: &mut Link<'_>, info: &Info, stage: &mut Words, next: &mut Words, zero: bool,
    accepted_reports: &mut Vec<String>, progress: &mut dyn FnMut(String),
) -> Result<Result<(PositionChoice, &'static str), PositionFailure>, String> {
    let compensation_label = if next[W_FLAGS] & HAS_COG != 0 { "带表" } else { "无齿槽补偿" };
    let mut positions: Vec<(f64, f32, f32, f32)> = Vec::new();
    for index in 0..5 {
        let (kp, ki, kd): (f32, f32, f32) = match index {
            0..=2 => ([10.0, 20.0, 30.0][index], 0.0, 0.0),
            3 if !positions.is_empty() => (positions[0].1, 0.0, 0.12),
            4 if !positions.is_empty() => (positions[0].1, 0.4, 0.0),
            _ => break,
        };
        put_position_gains(next, kp, ki, kd);
        stage_gains(link, stage, next)?;
        progress(format!("{compensation_label}位置 PID {kp:.1}/{ki:.2}/{kd:.2}，往返80 mrad"));
        let a = link.trial(POSITION, 1, 80)?;
        let b = link.trial(POSITION, 1, -80)?;
        if a.len()!=359 || b.len()!=359 { return Err("位置候选采样不完整".into()); }
        for (samples,goal) in [(&a,80),(&b,-80)] {
            if let Err(reason) = fit::check_position_hold(samples,goal) {
                return Ok(Err(PositionFailure::Oscillation(reason)));
            }
        }
        match (fit::position_trial_score(&a, 80), fit::position_trial_score(&b, -80)) {
            (Ok(a), Ok(b)) => {
                let cost = (a + b) * if index < 3 { 1.0 } else { 1.08 };
                if cost.is_finite() {
                    positions.push((cost, kp, ki, kd));
                    positions.sort_by(|a, b| a.0.total_cmp(&b.0));
                }
            }
            (a, b) => {
                for (direction, result) in [("正向", a), ("反向", b)] {
                    if let Err(reason) = result { progress(format!("位置候选 {direction}未通过：{reason}")); }
                }
            }
        }
    }
    if positions.is_empty() { return Ok(Err(PositionFailure::Tracking(format!("{compensation_label}的位置 PID 候选均未通过，未保存参数")))); }
    // Only completed trials with poor tracking can fall back to another PID.
    let mut failures = Vec::new();
    let mut selected = None;
    'candidate: for position in positions.into_iter().take(3) {
        put_position_gains(next, position.1, position.2, position.3);
        stage_gains(link, stage, next)?;
        let mut preferred = true;
        let mut reports = Vec::new();
        for goal in [200_i16, -200, 20, -20] {
            progress(format!("最终{compensation_label}{}位置验证 {goal:+} mrad，PID {:.1}/{:.2}/{:.2}", if goal.abs() == 20 { "小步" } else { "" }, position.1, position.2, position.3));
            let samples = link.trial(POSITION, 1, goal)?;
            if samples.len() != 359 { return Err("位置验收采样不完整，未保存参数".into()); }
            let report = fit::position_trial_report(&samples, goal)?;
            progress(report.clone());
            reports.push(report);
            // A final hold oscillation is a failed stability check. Trying
            // another endpoint could mask it by moving off the bad angle.
            if let Err(reason) = fit::check_position_hold(&samples, goal) {
                return Ok(Err(PositionFailure::Oscillation(reason)));
            }
            match fit::position_accuracy(&samples, goal) {
                Ok(accurate) => preferred &= accurate,
                Err(reason) => {
                    let detail = format!("位置 PID {:.1}/{:.2}/{:.2} 未通过：{reason}", position.1, position.2, position.3);
                    progress(detail.clone());
                    failures.push(detail);
                    continue 'candidate;
                }
            }
        }
        for check_zero in [false, true] {
            if check_zero && !zero {
                reports.push("仅完成相对多角度保持，未验证上电零位".into());
                break;
            }
            let check = if check_zero { zero_hold::validate(link, progress)? }
                else { hold::validate(link, info, progress)? };
            match check {
                Ok(report) => reports.push(report),
                Err(PositionFailure::Tracking(reason)) => {
                    let detail = format!("位置 PID {:.1}/{:.2}/{:.2} 淘汰，下一组须从 ±200、±20 mrad 重新验证。{reason}", position.1, position.2, position.3);
                    progress(detail.clone());
                    failures.push(detail);
                    continue 'candidate;
                }
                Err(e) => return Ok(Err(e)),
            }
        }
        accepted_reports.extend(reports);
        selected = Some((position, preferred));
        break;
    }
    let Some((position, preferred)) = selected else {
        return Ok(Err(PositionFailure::Tracking(format!("最终位置验证失败，未保存参数：{}", failures.join("；")))));
    };
    let grade = if preferred { "达到优选精度" } else { "稳定可用，未达优选精度" };
    Ok(Ok((position, grade)))
}

/**
 * @brief 把自然频率打成参数操作子命令 2 的 6 字节载荷。频率单位 0.1 Hz。
 */
fn outer_frequency_deci_hz(hz: f32) -> Result<u16, String> {
    if !hz.is_finite() || !(4.0..=80.0).contains(&hz) {
        return Err("自然频率须在 4～80 Hz".into());
    }
    let deci = (hz * 10.0).round();
    if !(f32::from(WN_DECI_MIN)..=f32::from(WN_DECI_MAX)).contains(&deci) {
        return Err("自然频率须落在 4.0～80.0 Hz，步进 0.1 Hz".into());
    }
    Ok(deci as u16)
}

fn outer_frequency_payload(hz: f32) -> Result<[u8; 6], String> {
    let [lo, hi] = outer_frequency_deci_hz(hz)?.to_le_bytes();
    Ok([PROFILE_DESIGN, 0, lo, hi, 0, 0])
}

/**
 * @brief 让固件用暂存里的惯量、粘滞和转矩常数重算外环。可选接着重扫齿槽。
 *        结果留在候选里，不提交 Flash。
 */
fn redesign_outer(
    link: &mut Link<'_>,
    info: &Info,
    live: &Words,
    next: &mut Words,
    hz: f32,
    cog: bool,
    progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    if !info.current_loop || live[W_FLAGS] & HAS_PID == 0 {
        return Err("重算外环需要已保存的速度环，并且当前使用电流内环".into());
    }
    let plant = f32::from_bits(live[W_J]).is_finite()
        && f32::from_bits(live[W_KT]).is_finite()
        && f32::from_bits(live[W_B]).is_finite()
        && live[W_EXT_MAGIC] == EXT_MAGIC;
    if !plant {
        return Err("已保存参数里没有惯量、粘滞和转矩常数，请先完成一键校准".into());
    }
    let payload = outer_frequency_payload(hz)?;
    progress(format!("按 {hz:.1} Hz 重算速度环、位置环和运控刚度"));
    match link.request_with_outcome(PROFILE, payload) {
        Ok(_) => {}
        Err(RequestError::Rejected { code: ERR_INVALID, .. }) => {
            return Err("固件拒绝了外环重算。需要支持该命令的固件，且暂存参数完整、内环为电流环".into());
        }
        Err(RequestError::Rejected { code: ERR_LIMIT, .. }) => {
            return Err("自然频率超出 4.0～80.0 Hz".into());
        }
        Err(RequestError::Rejected { code: ERR_NO_CALI | ERR_DATA, .. }) => {
            return Err("暂存里的惯量、粘滞或转矩常数不能用来重算外环".into());
        }
        Err(error) => return Err(error.to_string()),
    }
    *next = link.read_staged()?;
    let cogging_report = if cog {
        cogging(link, info, live, next, progress)?
    } else {
        "齿槽表未重扫。".into()
    };
    let gain = |words: &Words, index| f32::from_bits(words[index]);
    let realized_hz = gain(next, W_POS_KP) * 4.0 / std::f32::consts::TAU;
    let limited = if (realized_hz - hz).abs() > 0.15 {
        format!("电流环带宽的 1/10 或增益上限把自然频率收到约 {realized_hz:.1} Hz。")
    } else {
        String::new()
    };
    Ok(format!(
        "按 {hz:.1} Hz 重算外环。速度环 Kp {:.4}、Ki {:.3}，位置环 Kp {:.2}，运控 Kp {:.3}、Kd {:.3}。{limited}{cogging_report}保存后生效。",
        gain(next, W_VEL_KP), gain(next, W_VEL_KI), gain(next, W_POS_KP),
        gain(next, W_MIT_KP), gain(next, W_MIT_KD),
    ))
}

fn cogging(
    link: &mut Link<'_>,
    info: &Info,
    live: &Words,
    next: &mut Words,
    progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    if !info.calibrated || !info.current_loop || live[W_FLAGS] & HAS_PID == 0 {
        return Err("请先保存电角度和 PID 整定结果，并使用电流内环".into());
    }
    let velocity = (3500.0 / info.gear).clamp(70.0, 3500.0) as i16;
    progress("关闭补偿，正转采集角度与 Iq".into());
    let fwd = link.trial(COG, 0, velocity)?;
    progress("关闭补偿，反转采集角度与 Iq".into());
    let rev = link.trial(COG, 0, -velocity)?;
    let map = fit::cogging(info, [&fwd, &rev], velocity)?;
    pack_cogging(next, &map);
    link.stage(live, next)?;
    progress("临时启用补偿，复测双向速度纹波".into());
    let on_fwd = link.trial(COG_CHECK, 0, velocity)?;
    let on_rev = link.trial(COG_CHECK, 0, -velocity)?;
    let off = fit::ripple(&fwd, &rev, velocity)?;
    let on = fit::ripple(&on_fwd, &on_rev, velocity)?;
    Ok(format!("{POINTS} 点补偿表，{}", check_cogging_improvement(off, on)?))
}

fn export(
    path: &Path,
    node: u8,
    info: &Info,
    w: &Words,
    zero_motor_rad: f32,
) -> Result<(), String> {
    let bytes = export_json(node, info, w, zero_motor_rad)?;
    std::fs::write(path, bytes).map_err(|e| format!("写入 {} 失败，{e}", path.display()))
}

fn export_json(
    node: u8,
    info: &Info,
    w: &Words,
    zero_motor_rad: f32,
) -> Result<Vec<u8>, String> {
    let f = |i: usize| f32::from_bits(w[i]);
    let enabled = |flag| w[W_FLAGS] & flag != 0;
    let [poles, dir, torque, aux] = w[W_ENC].to_le_bytes();
    let table: Vec<i16> = w[TABLE..TABLE_END]
        .iter()
        .flat_map(|item| [*item as i16, (item >> 16) as i16])
        .collect();
    let ecc: Vec<i16> = w[W_ECC..WORDS]
        .iter()
        .flat_map(|item| [*item as i16, (item >> 16) as i16])
        .collect();
    let plant = (w[W_EXT_MAGIC] == EXT_MAGIC).then(|| json!({
        "psi_wb": f(W_PSI),
        "kt_nm_per_a": f(W_KT),
        "j_kgm2": f(W_J),
        "b_nm_s_per_rad": f(W_B),
        "coulomb_a": f(W_COULOMB),
        "sin1_rad": f(W_SIN1),
        "cos1_rad": f(W_COS1),
        "mit_kp": f(W_MIT_KP),
        "mit_kd": f(W_MIT_KD),
        "current_bandwidth_hz": f(W_BW),
        "notch_hz": f(W_NOTCH_HZ),
        "notch_depth": f(W_NOTCH_DEPTH),
        "ecc_mrad": ecc,
    }));
    let profile = json!({
        "schema": "yfoc.motor-parameters", "version": 3,
        "created_unix_s": SystemTime::now().duration_since(UNIX_EPOCH).unwrap_or_default().as_secs(),
        "board": board_name(info.board), "node": node, "gear_ratio": info.gear,
        "motor_kt_nm_per_a": info.kt, "vbus_at_export_v": info.vbus,
        "stored_flags": info.stored_flags, "operating_inner_loop": if info.current_loop { "current" } else { "voltage" },
        "device_configuration": backup::configuration(info),
        "profile_words": w.as_slice(),
        "profile_crc32": backup::profile_crc(w),
        "encoder": if enabled(HAS_ENC) { json!({
            "pole_pairs": poles, "encoder_direction": dir as i8, "torque_direction": torque as i8,
            "electrical_offset_rad": f(W_OFFSET), "vernier_offset_turns": enabled(HAS_AUX).then_some(f64::from(aux as i8) / 256.0),
            "absolute_multiturn_ready": info.dual && !info.abs_unknown, "mechanical_zero_motor_rad": zero_motor_rad,
            "harmonic_correction": {
                "enabled": w[W_HARMONIC] == HARMONIC_MAGIC,
                "sin2_rad": if w[W_HARMONIC] == HARMONIC_MAGIC { f(W_SIN2) } else { 0.0 },
                "cos2_rad": if w[W_HARMONIC] == HARMONIC_MAGIC { f(W_COS2) } else { 0.0 },
                "angle_basis": "raw_motor_encoder_radians",
            },
        }) } else { Value::Null },
        "motor_rl": enabled(HAS_RL).then(|| json!({"phase_resistance_ohm": f(W_RS), "ld_h": f(W_LD), "lq_h": f(W_LQ)})),
        "current_pi": {"kp_v_per_a": f(W_CUR_KP), "ki_v_per_a_s": f(W_CUR_KI), "autotuned": enabled(HAS_CURRENT)},
        "velocity_pi": {"kp": f(W_VEL_KP), "ki": f(W_VEL_KI), "output_unit": "pu", "feedback_axis": "output", "autotuned": enabled(HAS_PID)},
        "position_pid": {"kp": f(W_POS_KP), "ki": f(W_POS_KI), "kd": f(W_POS_KD), "feedback_axis": "output", "autotuned": enabled(HAS_PID)},
        "position_velocity_kp": stability::effective_kp(w),
        "friction_feedforward_ma": ff_ma(w),
        "cogging": {"enabled": enabled(HAS_COG), "index": "raw_motor_encoder_single_turn",
                    "iq_ma": enabled(HAS_COG).then_some(table)},
        "plant": plant,
    });
    serde_json::to_vec_pretty(&profile).map_err(|e| e.to_string())
}
