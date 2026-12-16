use super::*;
pub(super) use yfoc_protocol::profile::HALF_POSITION_P;

#[derive(Debug)]
pub(super) enum PositionFailure {
    Tracking(String),
    Oscillation(String),
}
impl PositionFailure {
    pub(super) fn message(self) -> String {
        match self {
            Self::Tracking(s) | Self::Oscillation(s) => s,
        }
    }
}
pub(super) fn effective_kp(words: &Words) -> f32 {
    f32::from_bits(words[W_VEL_KP])
        * if words[W_FLAGS] & HALF_POSITION_P != 0 {
            0.5
        } else {
            1.0
        }
}

pub(super) fn trace_dir() -> std::path::PathBuf {
    std::env::var_os("YFOC_CALIBRATION_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| {
            std::env::var_os("LOCALAPPDATA")
                .map(std::path::PathBuf::from)
                .unwrap_or_else(std::env::temp_dir)
                .join("YFOC")
                .join("calibration")
        })
}

// Old versions could accept an oscillating final hold. Treat evidence from
// an exact matching profile only as a veto; never import gains from disk.
pub(super) fn prior_failure(dir: &std::path::Path, node: u8, info: &Info, saved: &Words, kp: f32) -> Option<String> {
    if saved[W_FLAGS] & HAS_PID == 0 || kp < effective_kp(saved) {
        return None;
    }
    if saved[W_FLAGS] & HALF_POSITION_P != 0 {
        return Some("保留已验证的位置内环降档约束".into());
    }
    let mut paths: Vec<_> = std::fs::read_dir(dir)
        .ok()?
        .flatten()
        .map(|f| f.path())
        .filter(|p| {
            p.file_name()
                .is_some_and(|n| n.to_string_lossy().starts_with(&format!("node{node}-")))
                && p.extension().is_some_and(|s| s == "jsonl")
        })
        .collect();
    paths.sort();
    for p in paths.iter().rev().take(6) {
        if !p.metadata().is_ok_and(|m| m.len() <= 16 * 1024 * 1024) {
            continue;
        }
        let Ok(text) = std::fs::read_to_string(p) else {
            continue;
        };
        if let Some(reason) = replay(&text, node, info.board, info.gear, saved) {
            return Some(format!(
                "原参数与历史记录完全一致，末段回放检出振荡。{reason}"
            ));
        }
    }
    None
}
fn replay(text: &str, node: u8, board: u8, gear: f64, saved: &Words) -> Option<String> {
    let mut lines = text.lines();
    let first: Value = serde_json::from_str(lines.next()?).ok()?;
    if first["node"] != node || first["board"] != board || first["gear"] != gear {
        return None;
    }
    let last: Value = serde_json::from_str(lines.next_back()?).ok()?;
    if last["candidate"] != json!(saved.as_slice()) {
        return None;
    }
    let mut rejected = None;
    for goal in [-20, 20, -200, 200] {
        let t: Value = serde_json::from_str(lines.next_back()?).ok()?;
        if t["kind"] != POSITION || t["variant"] != 1 || t["goal"] != goal {
            return None;
        }
        let samples: Vec<Sample> = serde_json::from_value(t["samples"].clone()).ok()?;
        if samples.len() != 359 {
            return None;
        }
        if let Err(e) = fit::check_position_hold(&samples, goal) {
            rejected = Some(e);
        }
    }
    rejected
}

pub(super) fn qualify(
    link: &mut Link<'_>,
    info: &Info,
    stage: &mut Words,
    next: &mut Words,
    zero: bool,
    reports: &mut Vec<String>,
    progress: &mut dyn FnMut(String),
) -> Result<Result<(PositionChoice, &'static str), PositionFailure>, String> {
    progress(format!(
        "整定位置 PID，位置模式实际速度 Kp {:.5}",
        effective_kp(next)
    ));
    loop {
        match position_attempt(link, info, stage, next, zero, reports, progress)? {
            Ok(value) => return Ok(Ok(value)),
            Err(PositionFailure::Tracking(reason)) if ff_ma(next) != 0 => {
                next[W_FLAGS] &= !FF_MASK;
                stage_gains(link, stage, next)?;
                let detail =
                    format!("{reason}。已关闭摩擦前馈，用通过三档验证的无前馈配置重新整定位置");
                progress(detail.clone());
                reports.push(detail);
            }
            Err(e) => return Ok(Err(e)),
        }
    }
}
