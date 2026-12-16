//! Failure-only diagnostics independent of the feedback-speed acceptance gate.
//! These observations never make a failed scan acceptable for fitting/saving.
use super::fit::{raw_path, span_rates};
use super::Sample;

struct Summary { mean: f64, stalled: usize, count: usize, longest: usize, limited: usize, total: usize }

fn summarize(samples: &[Sample], goal: i16, cpr: f64, gear: f64) -> Result<Summary, &'static str> {
    if goal == 0 || !cpr.is_finite() || cpr <= 0.0 || !gear.is_finite() || gear <= 0.0 {
        return Err("原始角度诊断参数无效");
    }
    let samples = samples.get(128..).filter(|s| s.len() >= 60).ok_or("原始角度诊断样本不足")?;
    if samples.iter().any(|s| f64::from(s[0]) >= cpr) { return Err("原始角度样本超出编码器范围"); }
    let path = raw_path(samples, cpr);
    if path.windows(2).any(|p| (p[1] - p[0]).abs() > 0.075) {
        return Err("原始角度存在跳变，不能据此解释速度反馈");
    }
    let travel = path[path.len() - 1] - path[0];
    if travel.abs() < 0.1 { return Err("原始角度净行程不足，存在停滞或往复"); }
    // Sensor direction is inferred only to describe travel along this scan's
    // net direction. The actual forward/reverse direction checks remain in fit.
    let direction = travel.signum();
    let threshold = f64::from(goal).abs() * 0.001 * 0.28;
    let mut sum = 0.0;
    let mut stalled = 0;
    let mut consecutive = 0;
    let mut longest = 0;
    for rate in span_rates(&path) {
        let velocity = rate * direction / gear;
        sum += velocity;
        if velocity < threshold { stalled += 1; consecutive += 1; longest = longest.max(consecutive); }
        else { consecutive = 0; }
    }
    let count = path.len() - 4;
    let limited = samples.iter().filter(|s| i32::from(s[2] as i16).abs() >= 980).count();
    Ok(Summary { mean: sum / count as f64, stalled, count, longest, limited, total: samples.len() })
}

pub(super) fn report(samples: &[Sample], goal: i16, cpr: f64, gear: f64) -> String {
    match summarize(samples, goal, cpr, gear) {
        Ok(s) => format!(
            "独立原始角诊断（沿本段净运动方向、20 ms差分，每5 ms更新）：均速 {:.1} mrad/s，低于目标28%的窗口 {}/{}（{:.2}%），最长连续欠速窗口序列 {} ms；实测|Iq|≥0.98 A {}/{}（{:.2}%）。仅用于定位，不替代扫描验收",
            s.mean * 1000.0, s.stalled, s.count, 100.0 * s.stalled as f64 / s.count as f64,
            s.longest * 5, s.limited, s.total, 100.0 * s.limited as f64 / s.total as f64),
        Err(reason) => format!("独立原始角诊断不可用：{reason}；不改变原扫描拒绝结果"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::TAU;
    fn run(pulsed_angle: bool, reverse: bool) -> Vec<Sample> {
        let mut angle = 2.0_f64;
        (0..1200).map(|i| {
            let speed = if pulsed_angle { if i % 100 < 75 { 0.0 } else { 3.2 } } else { 0.8 };
            angle += speed * 0.005 * if reverse { -1.0 } else { 1.0 };
            let raw = (angle.rem_euclid(TAU) * 16384.0 / TAU).round() as u16 % 16384;
            // Feedback pulses deliberately disagree with smooth raw movement.
            [raw, if i % 4 == 0 { 532 } else { 0 }, if i % 2 == 0 { 1000 } else { 0 }]
        }).collect()
    }
    #[test]
    fn raw_diagnostic_distinguishes_feedback_pulses_from_actual_stick_slip() {
        for reverse in [false, true] {
            let smooth = summarize(&run(false, reverse), 133, 16384.0, 6.0).unwrap();
            assert_eq!(smooth.stalled, 0);
            assert!((smooth.mean - 0.8 / 6.0).abs() < 0.001);
            assert_eq!(smooth.limited, smooth.total / 2);
            let sticks = summarize(&run(true, reverse), 133, 16384.0, 6.0).unwrap();
            assert!(sticks.stalled > sticks.count / 2);
            assert!(sticks.longest * 5 >= 300);
        }
    }
    #[test]
    fn short_stationary_and_invalid_angle_data_cannot_produce_reassuring_stats() {
        assert!(summarize(&run(false, false)[..128], 133, 16384.0, 6.0).is_err());
        assert!(summarize(&vec![[10, 133, 0]; 800], 133, 16384.0, 6.0).is_err());
        assert!(summarize(&vec![[65535, 133, 0]; 800], 133, 16384.0, 6.0).is_err());
        assert!(summarize(&run(false, false), 0, 16384.0, 6.0).is_err());
    }
}
