use super::*;
use crate::commission::TrialLimits;

fn info() -> Info {
    Info {
        board: 3, limits: TrialLimits::for_board(3), calibrated: true,
        dual: false, current_loop: true, pole_hint: 14, teeth: [0; 2], cpr: 16384.0,
        aux_dir: 0.0, aux_tol: 0.0, gear: 1.0, kt: 0.0, vbus: 24.0,
        stored_flags: 9, abs_unknown: false,
    }
}

fn disturbance(angle: f64) -> f64 {
    0.080 * (84.0 * angle + 0.37).sin() + 0.030 * (14.0 * angle - 0.2).sin()
}

#[test]
fn scan_rejection_explains_underspeed_even_when_the_directional_mean_passes() {
    for goal in [103_i16, -103] {
        let mut samples = vec![[0, 0, 0]; 128];
        samples.extend((0..160).map(|index| [0, if index < 20 { 0 } else { goal as u16 }, 0]));
        let message = steady_samples(&samples, goal).unwrap_err();
        assert!(message.contains("欠速比例超限"), "{message}");
        assert!(!message.contains("均值不合格"), "{message}");
        assert!(message.contains(&format!("目标 {goal:+} mrad/s")), "{message}");
        assert!(message.contains("同向均值 90.1 mrad/s（要求 82.4～123.6）"), "{message}");
        assert!(message.contains("低于 28.84 mrad/s（目标的28%，含反向）"), "{message}");
        assert!(message.contains("欠速样本 20/160（12.50%）"), "{message}");
        assert!(message.contains("允许最多 10/160（6.25%，floor(N/16)）"), "{message}");
    }
}

#[test]
fn scan_diagnostics_keep_the_exact_floor_count_and_count_reverse_samples() {
    for goal in [100_i16, -100] {
        // Startup samples remain excluded. With 159 steady samples only 9
        // underspeed samples are allowed, rather than rounding 6.25% upward.
        let mut samples = vec![[0, 0, 0]; 128];
        samples.extend((0..159).map(|index| [0, if index < 9 { 0 } else { goal as u16 }, 0]));
        assert_eq!(steady_samples(&samples, goal).unwrap().len(), 159);
        samples[128 + 9][1] = (-goal) as u16;
        let message = steady_samples(&samples, goal).unwrap_err();
        assert!(message.contains("欠速样本 10/159（6.29%）"), "{message}");
        assert!(message.contains("允许最多 9/159（5.66%，floor(N/16)）"), "{message}");
        assert!(!message.contains("均值不合格"), "{message}");
    }
}

#[test]
fn scan_diagnostics_distinguish_mean_only_and_combined_rejections_in_both_directions() {
    for goal in [100_i16, -100] {
        let mut samples = vec![[0, (goal / 2) as u16, 0]; 288];
        let message = steady_samples(&samples, goal).unwrap_err();
        assert!(message.contains("未稳定（均值不合格）"), "{message}");
        assert!(message.contains("同向均值 50.0 mrad/s（要求 80.0～120.0）"), "{message}");
        assert!(message.contains("欠速样本 0/160（0.00%）"), "{message}");
        samples[128..].fill([0, 0, 0]);
        let message = steady_samples(&samples, goal).unwrap_err();
        assert!(message.contains("均值不合格且欠速比例超限"), "{message}");
        assert!(message.contains("欠速样本 160/160（100.00%）"), "{message}");
    }
}

fn segment(direction: f64, start: f64, count: usize, irregular: bool, friction: f64) -> Vec<Sample> {
    let mut angle = start;
    (0..count).map(|index| {
        let speed = 0.8 * if irregular { 1.0 + 0.18 * (3.0 * angle + direction).sin() } else { 1.0 };
        angle += direction * speed * 0.005;
        let raw = (angle.rem_euclid(TAU) * 16384.0 / TAU).round() as u16 % 16384;
        let measured = f64::from(raw) * TAU / 16384.0;
        let noise = if irregular { ((index * 37 % 31) as f64 - 15.0) * 0.0002 } else { 0.0 };
        let current = disturbance(measured) + friction + noise;
        [raw, (direction * speed * 1000.0).round() as i16 as u16,
            (current * 1000.0).round() as i16 as u16]
    }).collect()
}

fn replay(table: &[i16; POINTS], angle: f64) -> f64 {
    let at = angle.rem_euclid(TAU) * POINTS as f64 / TAU;
    let index = at.floor() as usize;
    let f = at - index as f64;
    ((1.0 - f) * f64::from(table[index]) + f * f64::from(table[(index + 1) % POINTS])) * 0.001
}

fn metrics(table: &[i16; POINTS]) -> (f64, f64, f64) {
    let mut rms = 0.0;
    let mut sin = 0.0;
    let mut cos = 0.0;
    for i in 0..16384 {
        let angle = i as f64 * TAU / 16384.0;
        let value = replay(table, angle);
        rms += (value - 0.85 * disturbance(angle)).powi(2);
        sin += value * (84.0 * angle + 0.37).sin();
        cos += value * (84.0 * angle + 0.37).cos();
    }
    ((rms / 16384.0).sqrt(), 2.0 * sin.hypot(cos) / 16384.0, cos.atan2(sin))
}

#[test]
fn true_angle_fit_preserves_84th_harmonic_phase_and_improves_firmware_replay() {
    let fwd = vec![segment(1.0, 0.2, 1960, false, 0.31), segment(1.0, 2.1, 1960, false, 0.31)];
    let rev = vec![segment(-1.0, 1.7, 1960, false, -0.31), segment(-1.0, 0.3, 1960, false, -0.31)];
    let table = cogging_interpolated(&info(), [&fwd, &rev], 800).unwrap();
    let (rms, amplitude, phase) = metrics(&table);
    assert!(rms < 0.018, "RMS {rms}, amplitude {amplitude}, phase {phase}");
    assert!((0.060..0.074).contains(&amplitude), "84th amplitude {amplitude}");
    assert!(phase.abs() < 0.04, "84th phase error {phase} rad");
    assert!(table.iter().map(|v| i32::from(*v)).sum::<i32>().abs() <= POINTS as i32);

    // Legacy bin means represent cell centres; firmware interpolates nodes at
    // cell starts. The old spatial filter also suppresses this real harmonic.
    let a = segment(1.0, 0.2, 4000, false, 0.31);
    let b = segment(-1.0, 1.7, 4000, false, -0.31);
    let legacy = cogging(&info(), [&a, &b], 800).unwrap();
    let (old_rms, old_amplitude, old_phase) = metrics(&legacy);
    assert!(old_rms > rms * 2.5, "old {old_rms}, new {rms}");
    assert!(old_amplitude < 0.020, "legacy amplitude {old_amplitude}");
    assert!((0.8..1.25).contains(&old_phase.abs()), "legacy phase {old_phase}");
}

#[test]
fn nonuniform_sampling_and_asymmetric_constant_friction_do_not_shift_the_map() {
    let fwd = vec![segment(1.0, 0.1, 1960, true, 0.23), segment(1.0, 2.4, 1960, true, 0.23)];
    let rev = vec![segment(-1.0, 1.4, 1960, true, -0.41), segment(-1.0, 0.8, 1960, true, -0.41)];
    let table = cogging_interpolated(&info(), [&fwd, &rev], 800).unwrap();
    let (rms, amplitude, phase) = metrics(&table);
    assert!(rms < 0.019, "RMS {rms}, amplitude {amplitude}, phase {phase}");
    assert!(amplitude > 0.058);
    assert!(phase.abs() < 0.05);
}

#[test]
fn gaps_and_sparse_nodes_are_rejected_instead_of_fabricating_calibration() {
    let samples = segment(1.0, 0.2, 4000, false, 0.3);
    let missing: Vec<_> = samples.iter().copied().filter(|s| !(100..110).contains(&(s[0] / 64))).collect();
    assert!(fit_periodic_nodes(&info(), &missing).unwrap_err().contains("缺失"));
    assert!(fit_periodic_nodes(&info(), &samples[..500]).is_err());
    let fwd = vec![missing];
    let rev = vec![segment(-1.0, 0.8, 4000, false, -0.3)];
    assert!(cogging_interpolated(&info(), [&fwd, &rev], 800).is_err());
}

#[test]
fn segment_gaps_never_count_as_travel_and_every_segment_must_track() {
    // The start angles jump between captures, but only 0.43 rad per steady
    // segment was actually measured. Those jumps cannot satisfy two turns.
    let fwd = (0..4).map(|i| segment(1.0, i as f64 * 2.0, 240, false, 0.3)).collect::<Vec<_>>();
    let rev = (0..4).map(|i| segment(-1.0, i as f64 * 2.0, 240, false, -0.3)).collect::<Vec<_>>();
    assert!(cogging_interpolated(&info(), [&fwd, &rev], 800).unwrap_err().contains("有效分段行程"));
    let mut fwd = vec![segment(1.0, 0.1, 1960, false, 0.3), segment(1.0, 2.4, 1960, false, 0.3)];
    let rev = vec![segment(-1.0, 1.4, 1960, false, -0.3), segment(-1.0, 0.8, 1960, false, -0.3)];
    for sample in &mut fwd[1][128..] { sample[1] = 100; }
    assert!(cogging_interpolated(&info(), [&fwd, &rev], 800).unwrap_err().contains("第2段"));
}

#[test]
fn the_fitted_map_keeps_the_existing_current_limit() {
    let enlarge = |mut segment: Vec<Sample>| {
        for sample in &mut segment {
            let angle = f64::from(sample[0]) * TAU / 16384.0;
            sample[2] = (disturbance(angle) * 20000.0).round() as i16 as u16;
        }
        segment
    };
    let fwd = vec![enlarge(segment(1.0, 0.1, 4000, false, 0.0))];
    let rev = vec![enlarge(segment(-1.0, 1.1, 4000, false, 0.0))];
    let table = cogging_interpolated(&info(), [&fwd, &rev], 800).unwrap();
    assert!(table.iter().all(|v| v.abs() <= 400));
    assert!(table.iter().any(|v| v.abs() == 400));
}

#[test]
fn segmented_ripple_uses_identical_angle_cells_and_excludes_every_startup() {
    let make = |direction: f64, irregular: bool, start: f64| {
        let mut segments = vec![segment(direction, start, 1960, irregular, 0.3 * direction),
            segment(direction, start + 1.1, 1960, irregular, 0.3 * direction)];
        for run in &mut segments {
            for (index, s) in run.iter_mut().enumerate() {
                let angle = f64::from(s[0]) * TAU / 16384.0;
                s[1] = (if index < 128 { 4000.0 * direction }
                    else { direction * (800.0 + 80.0 * (14.0 * angle).sin()) }).round() as i16 as u16;
            }
        }
        segments
    };
    let off = [make(1.0, false, 0.1), make(-1.0, false, 1.7)];
    let on = [make(1.0, true, 2.1), make(-1.0, true, 0.7)];
    let (a, b) = ripple_segments(&info(), [&off[0], &off[1]], [&on[0], &on[1]], 800).unwrap();
    assert!((a.0 - 0.080 / 2.0_f64.sqrt()).abs() < 0.001);
    assert!((a.0 - b.0).abs() < 0.001, "angle aligned {a:?} / {b:?}");
    assert!(ripple_segments(&info(), [&off[0], &off[1]], [&on[0][..1], &on[1]], 800).is_err());
}

#[test]
fn full_angle_motion_requires_measured_travel_continuity_and_actual_reverse_direction() {
    let fwd = vec![segment(1.0, 0.1, 1960, false, 0.3)];
    let rev = vec![segment(-1.0, 1.1, 1960, false, -0.3)];
    assert!(velocity_segments_score(&info(), [&fwd, &rev], 800).is_ok());
    // A believable negative feedback column must not disguise same-direction raw motion.
    let mut wrong_reverse = fwd.clone();
    for s in &mut wrong_reverse[0] { s[1] = (-800_i16) as u16; }
    assert!(velocity_segments_score(&info(), [&fwd, &wrong_reverse], 800).unwrap_err().contains("方向相同"));
    let mut jump = fwd.clone();
    jump[0][300][0] = (jump[0][300][0] + 4096) % 16384;
    assert!(velocity_segments_score(&info(), [&jump, &rev], 800).unwrap_err().contains("跳变"));
    // Many disconnected angle snippets can cover bins, but are not a measured turn.
    let short_fwd: Vec<_> = (0..6).map(|i| segment(1.0, i as f64, 240, false, 0.3)).collect();
    let short_rev: Vec<_> = (0..6).map(|i| segment(-1.0, i as f64, 240, false, -0.3)).collect();
    assert!(velocity_segments_score(&info(), [&short_fwd, &short_rev], 800).unwrap_err().contains("段内净行程"));
}
