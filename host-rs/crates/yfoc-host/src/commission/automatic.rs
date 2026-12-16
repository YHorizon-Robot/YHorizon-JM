//! One-shot commissioning keeps the original profile live through every trial.
use super::*;
use yfoc_protocol::profile::{FRICTION_SHIFT, HAS_FRICTION};

/** @brief 已提交的库仑摩擦前馈，mA；未启用时为 0。 */
pub(super) fn ff_ma(w: &Words) -> u32 {
    if w[W_FLAGS] & HAS_FRICTION != 0 {
        w[W_FLAGS] >> FRICTION_SHIFT
    } else {
        0
    }
}

pub(super) fn run(
    link: &mut Link<'_>,
    info: &Info,
    next: &mut Words,
    outer_hz: Option<f32>,
    progress: &mut dyn FnMut(String),
) -> Result<(String, Option<OuterDesign>), String> {
    if !info.current_loop {
        return Err("一键校准需要电流内环，未启动试验".into());
    }
    pipeline::run(link, info, next, outer_hz, progress)
}

pub(super) fn resistance_amplitude(
    link: &mut Link<'_>,
    info: &Info,
    next: &Words,
    progress: &mut dyn FnMut(String),
) -> Result<i16, String> {
    let ceiling = info
        .limits
        .resistance_trial_mv(saved_phase_resistance(next));
    let pilot = (ceiling / 2).clamp(50, 500);
    progress(format!(
        "电阻小信号试探 {pilot} mV，按实测 d 轴电流限制下一档"
    ));
    let samples = link.trial(RES, 1, pilot)?;
    if samples.len() < 1500 {
        return Err("电阻试探采样不完整".into());
    }
    let peak = samples
        .iter()
        .map(|s| i32::from(s[0] as i16).abs())
        .max()
        .unwrap();
    if peak < 15 {
        return Err("电阻试探响应过小，请检查电流采样和绕组".into());
    }
    if peak >= 1800 {
        return Err(format!("试探峰值 {peak} mA 过高，停止增加电压"));
    }
    let minimum = if info.limits.motor_specific || info.board == BOARD_YH_ESC_G4 {
        188
    } else {
        625
    };
    let mv = resistance_level(pilot, peak, minimum, ceiling)?;
    progress(format!("试探峰值 {peak} mA，正式电阻激励 {mv} mV"));
    Ok(mv)
}

pub(super) fn measure_mechanics(
    link: &mut Link<'_>,
    info: &Info,
    stage: &mut Words,
    next: &Words,
    goals: [i16; 3],
    progress: &mut dyn FnMut(String),
) -> Result<Option<mechanics::Model>, String> {
    let mut off = *next;
    off[W_FLAGS] &= !(HAS_COG | FF_MASK);
    stage_gains(link, stage, &off)?;
    let mut runs = Vec::new();
    for goal in [goals[0], -goals[0], goals[2], -goals[2]] {
        progress(format!("无补偿机械辨识 {goal:+} mrad/s"));
        let data = link.trial(VELOCITY, 1, goal)?;
        if data.len() != 359 {
            return Err("机械辨识采样不完整".into());
        }
        runs.push((goal, data));
    }
    stage_gains(link, stage, next)?;
    match mechanics::identify(&runs, (next[W_ENC] >> 16) as i8, info.board, info.limits.friction_max_ma) {
        Ok(m) => {
            progress(m.report.clone());
            Ok(Some(m))
        }
        Err(e) => {
            progress(format!("{e}。机械模型置信度不足，保留实测搜索，前馈关闭"));
            Ok(None)
        }
    }
}

fn tracking(data: &[Sample], goal: i16) -> (f64, i32) {
    let tail = &data[100..];
    let mse = tail
        .iter()
        .map(|s| (f64::from(s[1] as i16) - f64::from(goal)).powi(2))
        .sum::<f64>()
        / tail.len() as f64;
    (
        mse.sqrt(),
        data.iter()
            .map(|s| i32::from(s[2] as i16).abs())
            .max()
            .unwrap(),
    )
}

pub(super) fn verify_ff(
    link: &mut Link<'_>,
    info: &Info,
    stage: &mut Words,
    next: &mut Words,
    order: [i16; 3],
    ma: u16,
    progress: &mut dyn FnMut(String),
) -> Result<String, String> {
    if ma == 0 {
        return Ok("摩擦前馈关闭，未得到可靠非零候选".into());
    }
    let off = *next;
    let mut on = off;
    on[W_FLAGS] = (off[W_FLAGS] & !FF_MASK) | HAS_FRICTION | (u32::from(ma) << FRICTION_SHIFT);
    let low = *order.iter().min().unwrap();
    let variant = if off[W_FLAGS] & HAS_COG != 0 { 2 } else { 1 };
    let mut total = [0.0; 2];
    let mut accepted = true;
    for goal in [low, -low] {
        let mut pair = [(0.0, 0); 2];
        for i in if goal > 0 { [0, 1] } else { [1, 0] } {
            stage_gains(link, stage, if i == 1 { &on } else { &off })?;
            progress(format!(
                "摩擦前馈对照 {} mA，{goal:+} mrad/s",
                if i == 1 { ma } else { 0 }
            ));
            let samples = link.trial(VELOCITY, variant, goal)?;
            if samples.len() != 359 {
                return Err("摩擦前馈复核采样不完整".into());
            }
            if let Err(reason) = fit::velocity_trial_score(info, &samples, goal) {
                if i == 0 {
                    return Err(format!("无前馈基线重复验证失败：{reason}"));
                }
                progress(reason);
                accepted = false;
            }
            pair[i] = tracking(&samples, goal);
            total[i] += pair[i].0;
        }
        accepted &= pair[1].0 <= pair[0].0 * 1.05 && pair[1].1 <= pair[0].1 + 100;
        progress(format!(
            "前馈 {goal:+} 跟踪 RMS {:.1} → {:.1} mrad/s，峰值电流 {} → {} mA",
            pair[0].0, pair[1].0, pair[0].1, pair[1].1
        ));
    }
    let label = format!(
        "摩擦前馈 {ma} mA 双向平均跟踪 RMS {:.1} → {:.1} mrad/s",
        total[0] / 2.,
        total[1] / 2.
    );
    if accepted && total[1] < total[0] * 0.97 {
        stage_gains(link, stage, &on)?;
        let gains = (f32::from_bits(on[W_VEL_KP]), f32::from_bits(on[W_VEL_KI]));
        let (_, reports, failed) =
            validate_adaptive_velocity(link, info, order, gains, variant == 2, progress)?;
        if failed.is_empty() {
            *next = on;
            return Ok(format!(
                "{label}，开启后重新通过三档双向全角验证\n{}",
                reports.join("\n")
            ));
        }
        progress(failed.join("；"));
    }
    stage_gains(link, stage, &off)?;
    Ok(format!("{label}，收益或跟踪未达标，保持关闭"))
}

// Keep the original nominal plan unless its 80% repeat would force the first
// level over budget. Both reduced levels remain valid RES variant 0 requests.
fn resistance_level(pilot: i16, peak: i32, minimum: i32, ceiling: i16) -> Result<i16, String> {
    let pilot = i32::from(pilot);
    let mut mv = (pilot * 1000 / peak).max(minimum).min(i32::from(ceiling));
    if minimum == 188 && mv * peak > 1500 * pilot {
        mv = mv.min(1400 * pilot / peak);
        if mv < 160 {
            return Err(format!(
                "试探峰值 {peak} mA，无法在电流预算内安排两档有效电阻激励"
            ));
        }
    } else if mv < minimum || mv * peak > 1500 * pilot {
        return Err(format!(
            "试探峰值 {peak} mA，建议激励 {mv} mV 超出正式辨识电流或电压预算"
        ));
    }
    Ok(mv as i16)
}
#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn res_pilot_never_forces_a_level_over_budget() {
        assert_eq!(resistance_level(94, 773, 188, 188).unwrap(), 170);
        assert_eq!(resistance_level(94, 740, 188, 188).unwrap(), 188);
        assert!(resistance_level(94, 920, 188, 188).is_err());
        assert!(resistance_level(312, 999, 625, 625).is_err());
    }
}
