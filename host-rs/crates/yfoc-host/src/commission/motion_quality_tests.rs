use super::*;
use crate::commission::TrialLimits;

fn movement(goal: i16, progress: impl Fn(i32) -> i32) -> Vec<Sample> {
    (1..360).map(|i| [((progress(i) as i16) * goal.signum()) as u16, 0, 0]).collect()
}

#[test]
fn clean_endpoint_does_not_hide_a_pause_or_repeated_backtracking() {
    for goal in [80_i16, -80] {
        let clean = movement(goal, |i| i.min(80));
        let paused = movement(goal, |i| (i - (i - 30).clamp(0, 55)).min(80));
        let hunting = movement(goal, |i| match i {
            25..=30 => 24 - (i - 24),
            48..=53 => 47 - (i - 47),
            _ => i.min(80),
        });
        let brief = movement(goal, |i| (i - (i - 30).clamp(0, 16)).min(80));
        let cost = position_trial_score(&clean, goal).unwrap();
        assert!(position_trial_score(&brief, goal).unwrap() > cost);
        assert!(position_trial_report(&clean, goal).unwrap().contains("到达90% 360 ms"));
        assert!(position_trial_score(&paused, goal).unwrap_err().contains("未推进"));
        assert!(position_trial_score(&hunting, goal).unwrap_err().contains("回退 2 次"));
        let reverse = movement(goal, |i| if i < 10 { -i } else { (i - 18).min(80) });
        assert!(position_trial_score(&reverse, goal).unwrap_err().contains("最大 9 mrad"));
    }
}

#[test]
fn quantized_hold_inside_tolerance_does_not_count_as_stall_or_reversal() {
    let samples = movement(20, |i| if i < 170 { i / 10 } else { 17 + i % 2 });
    assert!(position_trial_score(&samples, 20).is_ok());
    let short = movement(-20, |i| (i / 10).min(17));
    let report = position_trial_report(&short, -20).unwrap();
    assert!(report.contains("到达90% 未达到") && report.contains("稳定可用"));
}

fn scan(sign: i16, bias: i16, amplitude: i16, current: i16) -> Vec<Vec<Sample>> {
    // Three turns of a pure angular disturbance, with an independently
    // adjustable DC speed error and measured peak current.
    vec![(0..1664).map(|i| {
        let angle = (sign as i32 * 32 * i).rem_euclid(16384) as u16;
        let speed = 800 + bias + if angle < 8192 { amplitude } else { -amplitude };
        [angle, (sign * speed) as u16, (sign * current) as u16]
    }).collect()]
}

#[test]
fn map_requires_true_ripple_improvement_without_hiding_single_direction_regression() {
    let info = Info {
        board: 3, limits: TrialLimits::for_board(3), calibrated: true,
        dual: false, current_loop: true, pole_hint: 14, teeth: [0; 2], cpr: 16384.0,
        aux_dir: 0.0, aux_tol: 0.0, gear: 1.0, kt: 0.0, vbus: 24.0,
        stored_flags: 9, abs_unknown: false,
    };
    let a = scan(1, -90, 60, 700);
    let b = scan(-1, -90, 60, 300);
    let c = scan(1, 0, 10, 650);
    let d = scan(-1, 0, 40, 400);
    let check = |x: &[Vec<Sample>], y: &[Vec<Sample>]| cogging_benefit(&info, [&a, &b], [x, y], 800);
    let report = check(&c, &d).unwrap().unwrap();
    assert!(report.contains("正向速度偏差 -90.0") && report.contains("反向速度偏差 +90.0"));
    assert!(report.contains("角区均值 SD 60.0→40.0"));
    // Merely removing a large mean offset lowers RMSE but not ripple.
    assert!(check(&scan(1, 0, 60, 700), &scan(-1, 0, 60, 300)).unwrap().unwrap_err().contains("改善不足"));
    assert!(check(&c, &scan(-1, 0, 70, 300)).unwrap().unwrap_err().contains("反向去均值波动增大"));
    assert!(check(&c, &scan(-1, 0, 40, 481)).unwrap().unwrap_err().contains("反向峰值电流"));
    assert!(check(&c, &scan(-1, 120, 40, 300)).unwrap().unwrap_err().contains("反向平均偏差"));
    let mut inverted = d.clone();
    for sample in &mut inverted[0] { sample[0] = (16384 - sample[0]) % 16384; }
    assert!(check(&c, &inverted).unwrap_err().contains("原始角方向"));
}

#[test]
fn small_position_range_cannot_mask_6006_hold_oscillation() {
    // 6006, node1-1796614902069, final -200 mrad. 200 Hz position/velocity/Iq.
    let mut samples: Vec<Sample> = include_bytes!("fixtures/6006_hold_minus200.bin")
        .chunks_exact(6).map(|r| std::array::from_fn(|i| u16::from_le_bytes([r[2*i], r[2*i+1]]))).collect();
    let stats = position_tail_stats(&samples, -200).unwrap();
    assert_eq!(stats.range, 2.0);
    assert!(stats.velocity_sd > 220.0 && stats.iq_sd > 600.0);
    assert!(position_accuracy(&samples, -200).unwrap_err().contains("位置保持振荡"));
    assert!(check_position_hold(&samples, -200).is_err());
    for s in &mut samples[269..] { s[1] = 0; s[2] = (-700i16) as u16; }
    samples[300][1] = 600;
    samples[300][2] = 950;
    assert!(position_accuracy(&samples, -200).is_ok());
}

#[test]
fn intermediate_zero_travel_allows_one_settling_correction_only() {
    let mut samples = movement(-200, |i| i.min(200));
    for row in &mut samples[330..] { row[0] = (-205_i16) as u16; }
    assert!(position_accuracy(&samples, -200).is_err());
    assert!(position_transit(&samples, -200).is_ok());
    samples[358][0] = (-200_i16) as u16;
    assert!(position_transit(&samples, -200).is_err());
    samples[358][0] = (-211_i16) as u16;
    assert!(position_transit(&samples, -200).is_err());
    for (i, s) in samples[269..].iter_mut().enumerate() {
        let sign = if i%2==0 {1_i16} else {-1};
        *s = [(-200_i16) as u16,(220*sign) as u16,(600*sign) as u16];
    }
    assert!(position_transit(&samples,-200).unwrap_err().contains("振荡"));
}
