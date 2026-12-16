use super::*;
use crate::commission::TrialLimits;

fn info(gear: f64) -> Info {
    Info { board: 3, limits: TrialLimits::for_board(3), calibrated: true,
        dual: false, current_loop: true, pole_hint: 14, teeth: [0; 2], cpr: 16384.0,
        aux_dir: 0.0, aux_tol: 0.0, gear, kt: 0.0, vbus: 24.0, stored_flags: 9, abs_unknown: false }
}

#[test]
fn fixed_engineering_limits_have_explicit_boundaries_and_scale_absolute_allowances() {
    let a = velocity_limits(&info(1.0), 650).unwrap();
    assert!((a.feedback_sd - 227.5).abs() < 1e-9);
    assert_eq!(a.feedback_peak, 1320.0);
    assert_eq!(a.displacement_sd, 195.0);
    assert_eq!(a.displacement_peak, 1075.0);
    let low = velocity_limits(&info(1.0), 350).unwrap();
    assert_eq!(low.feedback_sd, 150.0);
    assert_eq!(low.feedback_peak, 780.0);
    assert_eq!(low.displacement_sd, 120.0);
    assert_eq!(low.displacement_peak, 625.0);
    let geared = velocity_limits(&info(10.0), 100).unwrap();
    assert_eq!(geared.feedback_sd, 35.0);
    assert_eq!(geared.feedback_peak, 195.0);
    assert_eq!(geared.displacement_sd, 30.0);
    assert_eq!(geared.displacement_peak, 160.0);
    assert!(velocity_limits(&info(0.0), 650).is_err());
    for sign in [1_i16, -1] {
        let goal = 650 * sign;
        for bound in [520_i16, 780] {
            let samples = vec![[0, (bound * sign) as u16, 0]; 360];
            assert!(engineering_velocity_score(&samples, goal, a.feedback_sd, a.feedback_peak, true).is_ok());
        }
        for rejected in [519_i16, 781] {
            let samples = vec![[0, (rejected * sign) as u16, 0]; 360];
            assert!(engineering_velocity_score(&samples, goal, a.feedback_sd, a.feedback_peak, true).is_err());
        }
        let mut exact_sd: Vec<Sample> = (0..360).map(|i|
            [0, ((if i % 2 == 0 { 422 } else { 877 }) * sign) as u16, 0]).collect();
        assert!(engineering_velocity_score(&exact_sd, goal, a.feedback_sd, a.feedback_peak, true).is_ok());
        for (i, s) in exact_sd.iter_mut().enumerate() { s[1] = ((650 + if i % 2 == 0 { 228 } else { -228 }) * sign) as u16; }
        assert!(engineering_velocity_score(&exact_sd, goal, a.feedback_sd, a.feedback_peak, true).unwrap_err().contains("标准差"));
        for (sd, peak) in [(a.feedback_sd, a.feedback_peak), (a.displacement_sd, a.displacement_peak)] {
            let mut samples = vec![[0, goal as u16, 0]; 360];
            samples[0][1] = (-(peak as i16) * sign) as u16;
            assert!(engineering_velocity_score(&samples, goal, sd, peak, true).is_ok());
            samples[0][1] = (-((peak + 1.0) as i16) * sign) as u16;
            assert!(engineering_velocity_score(&samples, goal, sd, peak, true).unwrap_err().contains("绝对峰值"));
        }
        let at_sd: Vec<Sample> = (0..360).map(|i|
            [0, ((650 + if i % 2 == 0 { 195 } else { -195 }) * sign) as u16, 0]).collect();
        assert!(engineering_velocity_score(&at_sd, goal, a.displacement_sd, a.displacement_peak, true).is_ok());
        assert!(engineering_velocity_score(&at_sd, goal, 194.0, a.displacement_peak, true).is_err());
    }
}

#[test]
fn moderate_feedback_noise_can_pass_but_high_gain_oscillation_and_hidden_motion_cannot() {
    let motor = info(1.0);
    let mut moderate: Vec<Sample> = (0..360).map(|i|
        [(i as f64 * 3.25).round() as u16, (650_i16 + if i % 2 == 0 { 150 } else { -150 }) as u16, 0]).collect();
    moderate[10][1] = 1050;
    assert!(velocity_trial_score(&motor, &moderate, 650).is_ok());
    let mut unstable = moderate.clone();
    for (i, sample) in unstable.iter_mut().enumerate() { sample[1] = (650_i16 + if i % 2 == 0 { 300 } else { -300 }) as u16; }
    unstable[10][1] = 1800;
    assert!(velocity_trial_score(&motor, &unstable, 650).is_err());
    let mut position = 0.0_f64;
    let physical: Vec<Sample> = (0..360).map(|i| {
        position += 0.005 * (650.0 + if i / 20 % 2 == 0 { 300.0 } else { -300.0 });
        [position.round() as u16, 650, 0]
    }).collect();
    let error = velocity_trial_score(&motor, &physical, 650).unwrap_err();
    assert!(error.contains("位移差分") && error.contains("标准差"));
    let report = velocity_trial_report(&motor, &moderate, 650).unwrap();
    assert!(report.contains("均值") && report.contains("SD") && report.contains("峰值1050.0"));
    assert!(report.contains("227.5") && report.contains("1320.0") && report.contains("195.0") && report.contains("1075.0"));
}

fn raw_scans(goal: i16, raw_direction: f64, oscillating: bool) -> Vec<Vec<Sample>> {
    (0..2).map(|segment| {
        let mut angle = 0.1 + segment as f64 * 2.1;
        (0..1960).map(|i| {
            let speed = 0.650 + if oscillating { if i / 20 % 2 == 0 { 0.300 } else { -0.300 } } else { 0.0 };
            angle += raw_direction * speed * 0.005;
            [(angle.rem_euclid(TAU) * 16384.0 / TAU).round() as u16 % 16384, goal as u16, 0]
        }).collect()
    }).collect()
}

#[test]
fn long_scans_check_raw_displacement_without_crossing_segments_or_confusing_encoder_direction() {
    let motor = info(1.0);
    // The encoder's raw direction is opposite to output velocity direction.
    let positive = raw_scans(650, -1.0, false);
    let negative = raw_scans(-650, 1.0, false);
    assert!(velocity_segments_score(&motor, [&positive, &negative], 650).is_ok());
    let report = velocity_segments_report(&motor, [&positive, &negative], 650).unwrap();
    assert!(report.contains("20 ms原始角位移") && report.contains("227.5") && report.contains("1075.0"));
    let hidden_positive = raw_scans(650, -1.0, true);
    let hidden_negative = raw_scans(-650, 1.0, true);
    let error = velocity_segments_score(&motor, [&hidden_positive, &hidden_negative], 650).unwrap_err();
    assert!(error.contains("原始角位移差分") && error.contains("标准差"));
}

#[test]
fn jm_instantaneous_peak_policy_has_a_fixed_boundary_without_changing_other_boards_or_gates() {
    let mut jm = info(6.0);
    jm.board = 1;
    let limits = velocity_limits(&jm, 201).unwrap();
    assert!((limits.feedback_peak - 406.9).abs() < 1e-9);
    assert!((limits.feedback_sd - 70.35).abs() < 1e-9);
    assert!((limits.displacement_sd - 60.3).abs() < 1e-9);
    assert!((limits.displacement_peak - (301.5 + 100.0 / 6.0)).abs() < 1e-9);
    for board in [0, 2, 3] {
        let mut other = info(6.0);
        other.board = board;
        let unchanged = velocity_limits(&other, 201).unwrap();
        assert!((unchanged.feedback_peak - 386.8).abs() < 1e-9);
        assert_eq!(unchanged.feedback_sd, limits.feedback_sd);
        assert_eq!(unchanged.displacement_sd, limits.displacement_sd);
        assert_eq!(unchanged.displacement_peak, limits.displacement_peak);
    }
    let report = velocity_policy_report(&jm, 201).unwrap();
    assert!(report.contains("406.9") && report.contains("70.3") && report.contains("60.3") && report.contains("318.2"), "{report}");
    for sign in [1_i16, -1] {
        let goal = 201 * sign;
        let mut samples: Vec<Sample> = (1..360).map(|i|
            [((f64::from(goal) * f64::from(i) * 0.005).round() as i16) as u16, goal as u16, 0]).collect();
        for spike_direction in [1_i16, -1] {
            samples[10][1] = (406 * spike_direction) as u16;
            assert!(velocity_trial_score(&jm, &samples, goal).is_ok());
            assert!(velocity_trial_score(&info(6.0), &samples, goal).unwrap_err().contains("绝对峰值"));
            samples[10][1] = (407 * spike_direction) as u16;
            assert!(velocity_trial_score(&jm, &samples, goal).unwrap_err().contains("绝对峰值"));
        }
        // A sustained feedback oscillation still fails even below the new peak.
        for (index, sample) in samples.iter_mut().enumerate() {
            sample[1] = ((201 + if index % 2 == 0 { 71 } else { -71 }) * sign) as u16;
        }
        assert!(velocity_trial_score(&jm, &samples, goal).unwrap_err().contains("标准差"));
        // Smooth-looking feedback must not hide actual motion with excessive
        // 20 ms displacement variation, even though its mean remains correct.
        let mut position = 0.0_f64;
        for (index, sample) in samples.iter_mut().enumerate() {
            position += f64::from(sign) * 0.005 * (201.0 + if index / 20 % 2 == 0 { 100.0 } else { -100.0 });
            sample[0] = (position.round() as i16) as u16;
            sample[1] = goal as u16;
        }
        let error = velocity_trial_score(&jm, &samples, goal).unwrap_err();
        assert!(error.contains("位移差分") && error.contains("标准差"), "{error}");
    }
}

fn jm_low_speed_scans(sign: i16, physical_stop_go: bool, feedback_stall: bool) -> Vec<Vec<Sample>> {
    (0..2).map(|segment| {
        let mut angle = 0.1 + f64::from(segment) * 2.1;
        (0..1960).map(|i| {
            let output_speed = if physical_stop_go {
                if i % 100 < 20 { 0.0 } else { 0.201 / 0.8 }
            } else { 0.201 };
            angle += f64::from(sign) * output_speed * 6.0 * 0.005;
            // Ten percent stalled samples can fit the unchanged SD allowance,
            // so the separate 6.25% underspeed gate must still reject them.
            let feedback = if feedback_stall { if i % 100 < 10 { 0 } else { 223 } } else { 201 };
            [(angle.rem_euclid(TAU) * 16384.0 / TAU).round() as u16 % 16384,
                (feedback * sign) as u16, 0]
        }).collect()
    }).collect()
}

#[test]
fn jm_long_scans_keep_raw_motion_and_stall_checks_after_the_peak_allowance_change() {
    let mut jm = info(6.0);
    jm.board = 1;
    let mut positive = jm_low_speed_scans(1, false, false);
    let negative = jm_low_speed_scans(-1, false, false);
    positive[0][200][1] = 406;
    assert!(velocity_segments_score(&jm, [&positive, &negative], 201).is_ok());
    positive[0][200][1] = 407;
    assert!(velocity_segments_score(&jm, [&positive, &negative], 201).unwrap_err().contains("绝对峰值"));
    let hidden_positive = jm_low_speed_scans(1, true, false);
    let hidden_negative = jm_low_speed_scans(-1, true, false);
    let error = velocity_segments_score(&jm, [&hidden_positive, &hidden_negative], 201).unwrap_err();
    assert!(error.contains("原始角位移差分") && error.contains("标准差"), "{error}");
    let stalled_positive = jm_low_speed_scans(1, false, true);
    let error = velocity_segments_score(&jm, [&stalled_positive, &negative], 201).unwrap_err();
    assert!(error.contains("欠速比例超限"), "{error}");
}
