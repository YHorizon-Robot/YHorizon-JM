use super::*;
use crate::commission::TrialLimits;

fn test_motor(direction: i8) -> (Info, Alignment) {
    let info = Info {
        board: 1, limits: TrialLimits::for_board(1), calibrated: true, dual: false,
        current_loop: true, pole_hint: 14, teeth: [0, 0], cpr: 16384.0,
        aux_dir: 0.0, aux_tol: 0.0, gear: 7.75, kt: 1.2, vbus: 24.0,
        stored_flags: 0, abs_unknown: false,
    };
    (info, Alignment { poles: 14, direction, offset: 0.4, p95: 0.0, aux: None })
}

fn sweep(direction: i8, forward: bool, start: f64, correction: [f64; 2]) -> Vec<Sample> {
    let sign = if forward { 1.0 } else { -1.0 };
    let pp = 14.0 * f64::from(direction);
    (0..740).map(|i| {
        let command = start + sign * i as f64 * 1.06 * TAU * 14.0 / 739.0;
        // Independently prescribe a uniform rotating field and synthesize the raw sensor.
        // Run-specific friction and first-order phase variation must not enter the saved map.
        let theta = (command - 0.4) / pp - 0.009 * sign;
        let mut raw = theta;
        for _ in 0..10 {
            raw = theta - correction[0] * (2.0 * raw).sin() - correction[1] * (2.0 * raw).cos()
                - 0.013 * raw.sin() - 0.003 * (14.0 * raw + start).cos();
        }
        let encode = |x: f64, cpr: f64| ((x.rem_euclid(TAU) * cpr / TAU).round() as u32
                                        % cpr as u32) as u16;
        [encode(raw, 16384.0), 0, encode(command, 65536.0)]
    }).collect()
}

#[test]
fn raw_phase_is_before_direction_and_frozen_on_both_holdouts() {
    for direction in [1, -1] {
        let (info, base) = test_motor(direction);
        let h = [-0.00457, 0.0275];
        let a = sweep(direction, true, 2.1, h);
        let b = sweep(direction, false, 19.0, h);
        let fit = encoder_harmonic(&info, &base, [&a, &b]).unwrap();
        assert!((f64::from(fit.correction.sin2_rad) - h[0]).abs() < 0.0015);
        assert!((f64::from(fit.correction.cos2_rad) - h[1]).abs() < 0.0015);
        let check_a = sweep(direction, true, 28.2, h);
        let check_b = sweep(direction, false, -4.7, h);
        let check = validate_encoder_harmonic(&info, &base, [&check_a, &check_b], &fit).unwrap();
        assert!(check.corrected_rms_rad < 0.004);
        assert!(check.baseline_rms_rad > 0.018);
        let corrected_offset = encoder_offset_with_harmonic(&info, &base, [&a, &b], fit.correction.sin2_rad, fit.correction.cos2_rad);
        assert!(wrap(corrected_offset - base.offset).abs() < 0.025);
    }
}

#[test]
fn negligible_signal_must_remain_negligible_on_independent_sweeps() {
    let (info, align) = test_motor(1);
    let f = sweep(1, true, 1.2, [0.0; 2]);
    let r = sweep(1, false, 5.7, [0.0; 2]);
    let none = encoder_harmonic(&info, &align, [&f, &r]).unwrap();
    assert_eq!([none.correction.sin2_rad, none.correction.cos2_rad], [0.0; 2]);
    let f2 = sweep(1, true, 8.2, [0.001, -0.001]);
    let r2 = sweep(1, false, 11.0, [0.001, -0.001]);
    assert!(validate_encoder_harmonic(&info, &align, [&f2, &r2], &none).is_ok());
    let changed = sweep(1, true, 4.1, [0.0, 0.025]);
    assert!(validate_encoder_harmonic(&info, &align, [&changed, &r2], &none).is_err());
}

#[test]
fn phase_disagreement_incomplete_coverage_and_damaged_repeats_are_rejected() {
    let (info, align) = test_motor(1);
    let f = sweep(1, true, 0.5, [-0.004, 0.026]);
    let r = sweep(1, false, 1.8, [-0.004, 0.026]);
    let fit = encoder_harmonic(&info, &align, [&f, &r]).unwrap();
    let wrong = sweep(1, false, 3.0, [0.016, -0.010]);
    assert!(encoder_harmonic(&info, &align, [&f, &wrong]).is_err());
    assert!(validate_encoder_harmonic(&info, &align, [&f, &wrong], &fit).is_err());
    let too_large = sweep(1, false, 2.6, [0.0, 0.06]);
    assert!(encoder_harmonic(&info, &align, [&f, &too_large]).is_err());
    assert!(encoder_harmonic(&info, &align, [&f, &r[..550]]).is_err());
    assert!(encoder_harmonic(&info, &align, [&r, &f]).is_err());
    let mut damaged = r.clone();
    damaged[225][0] = u16::MAX;
    assert!(validate_encoder_harmonic(&info, &align, [&f, &damaged], &fit).is_err());
    let mut invalid = encoder_harmonic(&info, &align, [&f, &r]).unwrap();
    invalid.correction.sin2_rad = f32::NAN;
    assert!(validate_encoder_harmonic(&info, &align, [&f, &r], &invalid).is_err());
}

#[test]
fn lower_pole_counts_accept_the_number_of_samples_the_firmware_actually_produces() {
    for poles in [2u8, 3] {
        let (mut info, _) = test_motor(1);
        info.pole_hint = poles;
        let make = |sign: f64| {
            (0..40 + 50 * usize::from(poles)).map(|i| {
                let e = 0.5 + sign * i as f64 * 0.02 * TAU;
                let raw = (e - 0.4) / f64::from(poles);
                [((raw.rem_euclid(TAU) / TAU) * 16384.0) as u16, 0,
                 ((e.rem_euclid(TAU) / TAU) * 65536.0) as u16]
            }).collect::<Vec<_>>()
        };
        let (f, r) = (make(1.0), make(-1.0));
        let base = encoder(&info, [&f, &r]).unwrap();
        assert_eq!(base.poles, poles);
        let fit = encoder_harmonic(&info, &base, [&f, &r]).unwrap();
        assert_eq!([fit.correction.sin2_rad, fit.correction.cos2_rad], [0.0; 2]);
    }
}

#[test]
fn substantial_unmodelled_tracking_error_rejects_a_reproducible_second_order() {
    let (info, align) = test_motor(1);
    let f = sweep(1, true, 1.2, [0.0, 0.027]);
    let r = sweep(1, false, 5.7, [0.0, 0.027]);
    let fit = encoder_harmonic(&info, &align, [&f, &r]).unwrap();
    let disturb = |mut s: Vec<Sample>| {
        for point in &mut s {
            let raw = f64::from(point[0]) * TAU / info.cpr;
            let delta = 14.0 * 0.043 * (5.0 * raw).sin();
            point[2] = point[2].wrapping_add((delta / TAU * 65536.0).round() as i16 as u16);
        }
        s
    };
    let (noisy_f, noisy_r) = (disturb(f), disturb(r));
    assert!(validate_encoder_harmonic(&info, &align, [&noisy_f, &noisy_r], &fit).is_err());
}

fn directional_pair(common: [f64; 2], odd: [f64; 2], start: f64) -> [Vec<Sample>; 2] {
    [sweep(1, true, start, [common[0]+odd[0], common[1]+odd[1]]),
     sweep(1, false, start+2.1, [common[0]-odd[0], common[1]-odd[1]])]
}

#[test]
fn repeated_directional_tracking_is_separated_from_the_saved_geometric_correction() {
    let (info, align) = test_motor(1);
    let common = [0.0006, 0.0313];
    let odd = [-0.0075, -0.0004];
    let train = directional_pair(common, odd, 0.7);
    let repeat = directional_pair([0.00065, 0.03135], [-0.00745,-0.00035], 10.4);
    let fit = encoder_harmonic(&info, &align, [&train[0], &train[1]]).unwrap();
    // The old pairwise rule rejects the repeatable directional difference.
    assert!(agreement(fit.observed[0], fit.observed[1], "旧正反比较").is_err());
    assert!((f64::from(fit.correction.sin2_rad)-common[0]).abs() < 0.0015);
    assert!((f64::from(fit.correction.cos2_rad)-common[1]).abs() < 0.0015);
    assert!((fit.directional[0]-odd[0]).abs() < 0.0015);
    let validation = validate_encoder_harmonic(&info, &align, [&repeat[0],&repeat[1]], &fit).unwrap();
    assert!(validation.corrected_rms_rad < 0.008);
    assert!(validation.corrected_rms_rad < 0.5*validation.baseline_rms_rad);
    let words = crate::commission::EncoderHarmonic::new(fit.correction.sin2_rad, fit.correction.cos2_rad)
        .unwrap().words();
    assert_eq!(words[0], fit.correction.sin2_rad.to_bits());
    assert_eq!(words[1], fit.correction.cos2_rad.to_bits());
    assert!((f64::from(f32::from_bits(words[0]))-fit.directional[0]).abs() > 0.006);
}

#[test]
fn antisymmetric_cancellation_and_excessive_directional_contamination_are_rejected() {
    let (info, align) = test_motor(1);
    for (common, odd) in [([0.0,0.0], [0.0075,0.0]),
        ([0.04,0.0], [0.0,0.013]), ([0.014,0.0], [0.0,0.009])] {
        let pair = directional_pair(common, odd, 1.3);
        let error = encoder_harmonic(&info, &align, [&pair[0],&pair[1]]).unwrap_err();
        assert!(matches!(error, HarmonicFitError::Quality(ref reason) if reason.contains("方向相关二阶分量")), "{error:?}");
    }
}

#[test]
fn a_stable_common_coefficient_cannot_hide_a_changed_directional_component() {
    let (info, align) = test_motor(1);
    let common = [0.0006, 0.0313];
    let train = directional_pair(common, [-0.004,0.0], 1.6);
    let repeat = directional_pair(common, [-0.009,0.0], 9.5);
    let fit = encoder_harmonic(&info, &align, [&train[0],&train[1]]).unwrap();
    let error = validate_encoder_harmonic(&info, &align, [&repeat[0],&repeat[1]], &fit).unwrap_err();
    assert!(matches!(error, HarmonicFitError::Quality(ref reason) if reason.contains("方向奇分量独立重复性")), "{error:?}");
}

#[test]
fn improvement_in_only_one_direction_does_not_validate_the_common_correction() {
    let (info, align) = test_motor(1);
    // Directional amplitude is below both bounds, but in the reverse sweep the
    // fixed common correction barely improves (or worsens) the small baseline.
    let pair = directional_pair([0.0,0.020], [0.0,0.0098], 1.8);
    let error = encoder_harmonic(&info, &align, [&pair[0],&pair[1]]).unwrap_err();
    assert!(matches!(error, HarmonicFitError::Quality(ref reason)
        if reason.contains("初次反向") && reason.contains("改善不足")), "{error:?}");
}

#[test]
fn malformed_samples_and_invalid_fixed_coefficients_are_fatal_data_errors() {
    let (info, align) = test_motor(1);
    let mut pair = directional_pair([0.0,0.03], [0.0,0.0], 1.0);
    let mut fit = encoder_harmonic(&info, &align, [&pair[0],&pair[1]]).unwrap();
    pair[1][100][0] = u16::MAX;
    assert!(matches!(encoder_harmonic(&info, &align, [&pair[0],&pair[1]]), Err(HarmonicFitError::Data(_))));
    pair[1] = sweep(1, false, 3.1, [0.0,0.03]);
    fit.correction.sin2_rad = f32::NAN;
    assert!(matches!(validate_encoder_harmonic(&info, &align, [&pair[0],&pair[1]], &fit), Err(HarmonicFitError::Data(_))));
}

#[test]
fn measured_4310_sweeps_validate_common_correction_on_an_independent_pair() {
    let bytes = include_bytes!("fixtures/4310_867mv_20261207.bin");
    assert_eq!(bytes.len(), 4*740*6);
    let points: Vec<Sample> = bytes.chunks_exact(6).map(|bytes|
        std::array::from_fn(|i| u16::from_le_bytes([bytes[i*2],bytes[i*2+1]]))).collect();
    let sweeps: Vec<&[Sample]> = points.chunks_exact(740).collect();
    let (mut info, _) = test_motor(-1);
    info.gear = 10.0;
    let align = encoder(&info, [sweeps[0],sweeps[1]]).unwrap();
    assert_eq!((align.poles,align.direction), (14,-1));
    let fit = encoder_harmonic(&info, &align, [sweeps[0],sweeps[1]]).unwrap();
    let difference = (fit.observed[0][0]-fit.observed[1][0]).hypot(fit.observed[0][1]-fit.observed[1][1]);
    assert!((0.014..0.016).contains(&difference));
    assert!(agreement(fit.observed[0],fit.observed[1],"旧正反比较").is_err());
    assert!((f64::from(fit.correction.sin2_rad)-0.000558).abs() < 0.0005);
    assert!((f64::from(fit.correction.cos2_rad)-0.031352).abs() < 0.0005);
    let verified = encoder(&info, [sweeps[2],sweeps[3]]).unwrap();
    let quality = validate_encoder_harmonic(&info, &verified, [sweeps[2],sweeps[3]], &fit).unwrap();
    assert!(quality.corrected_rms_rad < 0.007);
    assert!(quality.corrected_rms_rad < quality.baseline_rms_rad*0.35);
}
