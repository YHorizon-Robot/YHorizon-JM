use super::*;
use super::offline::execute;

/**
 * @brief PI 搜索前的无补偿机械辨识固定占用最先的四次速度试验；返回其后第一条试验的下标。
 */
fn after_mechanics(trials: &[(u8, u8)]) -> usize {
    trials.iter().enumerate().filter(|(_, (kind, _))| *kind == VELOCITY).nth(3).map_or(0, |(i, _)| i + 1)
}

fn info_for_tests() -> Info {
    Info {
        board: 3, limits: TrialLimits::for_board(3), calibrated: true,
        dual: false, current_loop: true, pole_hint: 14, teeth: [0; 2], cpr: 16384.0,
        aux_dir: 0.0, aux_tol: 0.0, gear: 1.0, kt: 0.0, vbus: 24.0,
        stored_flags: 9, abs_unknown: false,
    }
}

#[test]
fn adaptive_goals_preserve_g4_failure_speed_and_respect_geared_travel() {
    assert_eq!(error_name(13), "等待电机静止或电流零点稳定超时");
    assert_eq!(adaptive_velocity_goals(1.0, false).unwrap(), [650, 800, 1000]);
    assert_eq!(adaptive_velocity_goals(1.0, true).unwrap(), [350, 650, 1000]);
    for gear in [6.0, 7.75, 10.0, 16.0] {
        let goals = adaptive_velocity_goals(gear, false).unwrap();
        let lower = adaptive_velocity_goals(gear, true).unwrap();
        assert_eq!(goals[0], lower[1]);
        assert_eq!(goals[2], lower[2]);
        assert!(goals.windows(2).all(|g| g[0] < g[1]));
        for goal in goals {
            let travel = (f64::from(goal) * 0.001 * 1.5 * gear + 0.1) * 1.675;
            assert!(travel <= (gear * 0.85).clamp(3.0, 26.0) * 0.95 + 0.001);
            assert!((100..=1200).contains(&goal));
            assert!(f64::from(goal) * gear <= 4500.0);
        }
    }
    assert!(adaptive_velocity_goals(f64::NAN, false).is_err());
    assert!(adaptive_velocity_goals(0.0, false).is_err());
    // 50:1 cannot satisfy both the 100 mrad/s velocity minimum and the
    // 4.5 rad/s motor-axis scan maximum. Refuse instead of silently overspeeding.
    assert!(adaptive_velocity_goals(50.0, false).is_err());
    assert_eq!(slow_cogging_plan(1.0).unwrap(), (800, 2));
    for gear in [6.0, 7.75, 10.0, 16.0] {
        let (goal, segments) = slow_cogging_plan(gear).unwrap();
        assert!(goal >= 70 && f64::from(goal) * gear <= 4500.0);
        assert!((1..=4).contains(&segments));
    }
    assert!(slow_cogging_plan(100.0).is_err());
}

#[test]
fn adaptive_search_varies_gains_independently_and_never_retries_device_faults() {
    let mut seen = Vec::new();
    let found = adaptive_velocity_search(3, None, None, |kp, ki| {
        assert!(!seen.contains(&(kp, ki)));
        seen.push((kp, ki));
        Ok(((kp - 0.012).abs() as f64 + (ki - 0.016).abs() as f64,
            (kp - 0.012).abs() < 1e-6 && (ki - 0.016).abs() < 1e-6))
    }).unwrap().unwrap();
    assert!((found.0 - 0.012).abs() < 1e-6 && (found.1 - 0.016).abs() < 1e-6);
    assert!(seen.len() <= 12);
    let mut count = 0;
    assert!(adaptive_velocity_search(3, None, None, |_, _| {
        count += 1;
        Err("超过试验速度".into())
    }).unwrap_err().contains("超过试验速度"));
    assert_eq!(count, 1);
    let mut count = 0;
    assert!(adaptive_velocity_search(3, None, None, |_, _| {
        count += 1; Ok((1.0, false))
    }).unwrap().is_none());
    assert!(count <= 12);
}

#[test]
fn adaptive_saved_baseline_requires_valid_flag_and_keeps_the_exact_local_gains() {
    let mut profile = [0; WORDS];
    profile[8] = 0.01352_f32.to_bits(); profile[9] = 0.1352_f32.to_bits();
    assert_eq!(saved_velocity_baseline(1, &profile), None);
    profile[0] = HAS_PID;
    let baseline = Some((0.01352_f32, 0.1352_f32));
    assert_eq!(saved_velocity_baseline(1, &profile), baseline);
    assert_eq!(adaptive_velocity_seeds(1, baseline)[0], baseline.unwrap());
    assert_eq!(adaptive_bootstrap_seeds(1, baseline)[0], baseline.unwrap());
    assert!(adaptive_bootstrap_seeds(1, baseline).contains(&(0.008, 0.080)));
    assert!(adaptive_bootstrap_seeds(1, baseline).len() <= 4);
    let mut seen = Vec::new();
    let result = adaptive_velocity_search(1, baseline, None, |kp, ki| {
        seen.push((kp, ki)); Ok((0.0, true))
    }).unwrap();
    assert_eq!(result, baseline);
    assert_eq!(seen, vec![baseline.unwrap(), (baseline.unwrap().0 * 1.25, baseline.unwrap().1),
        (baseline.unwrap().0, baseline.unwrap().1 * 1.5)]);
    for (kp, ki) in [(f32::NAN, 0.08), (0.008, f32::INFINITY), (0.0, 0.08),
        (0.008, 0.0), (0.1001, 0.08), (0.008, 0.301)] {
        profile[8] = kp.to_bits(); profile[9] = ki.to_bits();
        assert_eq!(saved_velocity_baseline(1, &profile), None);
    }
    for (kp, ki) in [(0.0005_f32, 0.001_f32), (0.035, 0.30), (0.080, 0.080), (0.100, 0.080)] {
        profile[8] = kp.to_bits(); profile[9] = ki.to_bits();
        assert_eq!(saved_velocity_baseline(1, &profile), Some((kp, ki)));
        for board in [2, 3] {
            assert_eq!(saved_velocity_baseline(board, &profile), (kp <= 0.035).then_some((kp, ki)));
        }
    }
    assert_eq!(adaptive_velocity_seeds(1, None)[0], (0.008, 0.080));
    assert_eq!(adaptive_velocity_seeds(3, None)[0], (0.012, 0.032));
    for board in [1, 2, 3] {
        let nominal = adaptive_velocity_seeds(board, None)[0];
        for saved in [None, baseline, Some((f32::NAN, 0.08)), Some((0.035, 0.30)), Some((0.100, 0.080)), Some(nominal)] {
            let bootstrap = adaptive_bootstrap_seeds(board, saved);
            assert!(bootstrap.contains(&nominal));
            let valid_saved = saved.is_some_and(|g| valid_adaptive_velocity_gains(board, g));
            assert!(bootstrap.len() <= if valid_saved { 4 } else { 3 });
            // At most two qualified current-loop candidates use these seeds.
            assert!(bootstrap.len() * 2 <= 8);
            for (index, pair) in bootstrap.iter().enumerate() {
                assert!(valid_adaptive_velocity_gains(board, *pair));
                assert!(!bootstrap[..index].contains(pair));
            }
        }
    }
    let mut tested = Vec::new();
    assert_eq!(adaptive_velocity_search(1, baseline, None, |kp, ki| {
        assert!(valid_adaptive_velocity_gains(1, (kp, ki)));
        assert!(!tested.contains(&(kp, ki)));
        tested.push((kp, ki)); Ok((f64::from(kp + ki), false))
    }).unwrap(), None);
    assert!(tested.len() <= 12);
}

#[test]
fn jm_bootstrap_reserves_bounded_higher_p_and_speed_attempts_without_changing_g4() {
    for gear in [6.0, 7.75, 8.0, 10.0] {
        let slow = slow_cogging_plan(gear).unwrap();
        let faster = cogging_plan_for_speed(gear, 1.6).unwrap();
        let fastest = cogging_plan_for_speed(gear, 3.0).unwrap();
        for saved in [None, Some((0.01352, 0.1352)), Some((0.030, 0.080))] {
            let plan = adaptive_bootstrap_plan(1, gear, saved).unwrap();
            assert!(plan.len() <= 5 && plan.len() * 2 <= 10);
            assert_eq!(plan[0].gains, saved.unwrap_or((0.008, 0.080)));
            assert_eq!((plan[0].scan_goal, plan[0].minimum_segments), slow);
            for (index, candidate) in plan.iter().enumerate() {
                assert!(valid_adaptive_velocity_gains(1, candidate.gains));
                assert!(!plan[..index].contains(candidate));
            }
            for scan in [slow, faster, fastest] {
                assert!(plan.contains(&BootstrapCandidate {
                    gains: (0.030, 0.080), scan_goal: scan.0, minimum_segments: scan.1,
                }));
            }
            assert_eq!(plan.last().unwrap(), &BootstrapCandidate {
                gains: (0.030, 0.080), scan_goal: fastest.0, minimum_segments: fastest.1,
            });
        }
    }
    assert_eq!(slow_cogging_plan(7.75).unwrap(), (103, 2));
    assert_eq!(cogging_plan_for_speed(7.75, 1.6).unwrap(), (206, 1));
    assert_eq!(cogging_plan_for_speed(6.0, 3.0).unwrap(), (500, 1));
    assert_eq!(cogging_plan_for_speed(10.0, 3.0).unwrap(), (300, 1));
    for saved in [None, Some((0.012, 0.032)), Some((0.01352, 0.1352))] {
        let old = adaptive_bootstrap_seeds(3, saved);
        let plan = adaptive_bootstrap_plan(3, 1.0, saved).unwrap();
        assert_eq!(plan.iter().map(|c| c.gains).collect::<Vec<_>>(), old);
        assert!(plan.iter().all(|c| c.scan_goal == 800 && c.minimum_segments == 2));
    }
}

#[test]
fn adaptive_current_budget_keeps_lowest_then_best_measured_remaining_candidate() {
    let make = |score, bandwidth| (score, CurrentCandidate {
        bandwidth, kp: 0.1, ki: 100.0, scores: vec![score; 3],
    });
    let bandwidths = |candidates: &[(f64, CurrentCandidate)]| adaptive_current_candidates(1, candidates)
        .iter().map(|c| c.bandwidth).collect::<Vec<_>>();
    let candidates = vec![make(4.0, 260.0), make(1.0, 425.0), make(2.0, 350.0), make(3.0, 180.0)];
    assert_eq!(bandwidths(&candidates), [180.0, 425.0]);
    // If the lowest bandwidth is also best overall, still compare a different
    // qualified plant response. Equal scores prefer the lower bandwidth.
    let candidates = vec![make(2.0, 425.0), make(0.5, 180.0), make(2.0, 350.0), make(3.0, 260.0)];
    assert_eq!(bandwidths(&candidates), [180.0, 350.0]);
    assert_eq!(bandwidths(&[make(1.0, 260.0)]), [260.0]);
    assert!(bandwidths(&[]).is_empty());
    let candidates = vec![make(f64::NAN, 180.0), make(f64::INFINITY, 260.0),
        make(-1.0, 350.0), make(0.5, 425.0), make(0.0, f32::NAN)];
    assert_eq!(bandwidths(&candidates), [425.0]);
    // Non-JM boards retain the original input order and first-two selection;
    // a better 350 Hz current score must not change the G4 bootstrap here.
    let g4 = vec![make(3.0, 180.0), make(2.0, 260.0), make(1.0, 350.0)];
    for board in [2, 3] {
        assert_eq!(adaptive_current_candidates(board, &g4).iter()
            .map(|c| c.bandwidth).collect::<Vec<_>>(), [180.0, 260.0]);
    }
}

#[test]
fn successful_bootstrap_is_retested_after_saved_gains_within_the_twelve_candidate_budget() {
    let bootstrap = (0.030, 0.080);
    for saved in [None, Some((0.01352, 0.1352)), Some(bootstrap)] {
        let mut seen = Vec::new();
        let found = adaptive_velocity_search(1, saved, Some(bootstrap), |kp, ki| {
            seen.push((kp, ki)); Ok((1.0, (kp, ki) == bootstrap))
        }).unwrap();
        assert_eq!(found, Some(bootstrap));
        let mut expected = if let Some(saved) = saved.filter(|g| *g != bootstrap) {
            vec![saved, bootstrap]
        } else { vec![bootstrap] };
        expected.push((bootstrap.0 * 1.25, bootstrap.1));
        expected.push((bootstrap.0, bootstrap.1 * 1.5));
        assert_eq!(seen, expected);
    }
    let mut count = 0;
    assert_eq!(adaptive_velocity_search(1, Some((0.01352, 0.1352)), Some(bootstrap), |_, _| {
        count += 1; Ok((1.0, false))
    }).unwrap(), None);
    assert!(count <= 12);
}

#[test]
fn jm_search_reserves_progressive_p_probes_with_fixed_local_i_inside_twelve_attempts() {
    for saved in [None, Some((0.01352, 0.1352)), Some((0.100, 0.080)), Some((f32::NAN, 0.08))] {
        for ki in [0.080, 0.1352] {
            let bootstrap = (0.030, ki);
            let mut seen = Vec::new();
            assert_eq!(adaptive_velocity_search(1, saved, Some(bootstrap), |kp, ki| {
                assert!(valid_adaptive_velocity_gains(1, (kp, ki)));
                assert!(!seen.contains(&(kp, ki)));
                seen.push((kp, ki));
                // Even zero cost cannot override a real tracking rejection.
                Ok((0.0, false))
            }).unwrap(), None);
            let mut expected = Vec::new();
            if let Some(gains) = saved.filter(|g| valid_adaptive_velocity_gains(1, *g)) { expected.push(gains); }
            if !expected.contains(&bootstrap) { expected.push(bootstrap); }
            for kp in [0.040, 0.050, 0.065, 0.080, 0.100] {
                if !expected.contains(&(kp, ki)) { expected.push((kp, ki)); }
                assert!(seen.contains(&(kp, ki)), "high-P probe was lost: {seen:?}");
            }
            let higher_i = (0.100, (ki * 1.5).min(0.30));
            if !expected.contains(&higher_i) { expected.push(higher_i); }
            assert_eq!(&seen[..expected.len()], expected);
            assert!(seen.len() <= 12);
            if saved == Some((0.01352, 0.1352)) { assert_eq!(seen.len(), 12); }
        }
    }
    for accept_kp in [0.040, 0.050, 0.065, 0.080, 0.100] {
        let mut seen = Vec::new();
        let found = adaptive_velocity_search(1, None, Some((0.030, 0.080)), |kp, ki| {
            seen.push((kp, ki)); Ok((f64::from((kp - accept_kp).abs()), kp == accept_kp))
        }).unwrap();
        assert_eq!(found, Some((accept_kp, 0.080)));
        assert!(seen.len() <= 8);
        assert_eq!(seen.last(), Some(&(accept_kp, 0.080 * 1.5)));
        assert!(seen[..seen.len() - 1].iter().all(|g| g.1 == 0.080));
    }
}

#[test]
fn jm_generated_neighbours_clamp_to_bounds_without_duplicates_or_fault_retries() {
    let mut seen = Vec::new();
    let baseline = (0.090, 0.250);
    assert_eq!(adaptive_velocity_search(1, Some(baseline), None, |kp, ki| {
        assert!(valid_adaptive_velocity_gains(1, (kp, ki)));
        assert!(!seen.contains(&(kp, ki)));
        seen.push((kp, ki)); Ok((if (kp, ki) == baseline { 0.0 } else { 1.0 }, false))
    }).unwrap(), None);
    assert!(seen.contains(&(0.100, 0.250)));
    assert!(seen.contains(&(0.090, 0.300)), "upper-I neighbour was discarded instead of clamped: {seen:?}");
    assert!(seen.len() <= 12);
    let mut count = 0;
    assert!(adaptive_velocity_search(1, None, Some((0.030, 0.080)), |kp, _| {
        count += 1;
        if kp >= 0.040 { Err("超过试验相电流".into()) } else { Ok((1.0, false)) }
    }).unwrap_err().contains("超过试验相电流"));
    assert_eq!(count, 2, "a protection error must not trigger another P probe");
}

#[test]
fn non_jm_search_keeps_its_existing_order_and_rejects_jm_high_p_baselines() {
    for board in [2, 3] {
        for high in [None, Some((0.080, 0.080)), Some((0.100, 0.080))] {
            let mut seen = Vec::new();
            assert_eq!(adaptive_velocity_search(board, high, high, |kp, ki| {
                assert!(kp <= 0.035);
                seen.push((kp, ki)); Ok((0.0, false))
            }).unwrap(), None);
            let mut expected = adaptive_velocity_seeds(board, None);
            let (kp, ki) = expected[0];
            for pair in [(kp * 0.75, ki), (kp * 1.25, ki), (kp, ki * 0.5), (kp, ki * 1.5)] {
                if !expected.contains(&pair) { expected.push(pair); }
            }
            assert_eq!(seen, expected, "board {board} search order changed");
        }
    }
}

#[test]
fn jm_first_pass_refines_p_then_i_once_and_retains_only_better_fully_valid_results() {
    let original = (0.030, 0.080);
    let higher_p = (original.0 * 1.25, original.1);
    for p_outcome in 0..4 {
        for i_outcome in 0..4 {
            let mut seen = Vec::new();
            let mut expected = original;
            if p_outcome == 0 { expected = higher_p; }
            let higher_i = (expected.0, expected.1 * 1.5);
            if i_outcome == 0 { expected = higher_i; }
            let result = adaptive_velocity_search(1, None, Some(original), |kp, ki| {
                seen.push((kp, ki));
                let (outcome, incumbent) = match seen.len() {
                    1 => return Ok((10.0, true)),
                    2 => (p_outcome, 10.0),
                    3 => (i_outcome, if p_outcome == 0 { 5.0 } else { 10.0 }),
                    _ => panic!("refinement must not iterate"),
                };
                Ok(match outcome {
                    0 => (incumbent - 5.0, true),
                    1 => (incumbent, true),
                    2 => (incumbent + 5.0, true),
                    _ => (0.0, false),
                })
            }).unwrap();
            assert_eq!(seen, [original, higher_p, higher_i]);
            assert_eq!(result, Some(expected));
        }
    }
    for fault_at in [2, 3] {
        let mut seen = Vec::new();
        let result = adaptive_velocity_search(1, None, Some(original), |kp, ki| {
            seen.push((kp, ki));
            if seen.len() == fault_at { Err("超过试验相电流".into()) }
            else { Ok((10.0 - seen.len() as f64, true)) }
        });
        assert!(result.unwrap_err().contains("超过试验相电流"));
        assert_eq!(seen.len(), fault_at, "protection must abort even after a valid controller");
    }
}

#[test]
fn jm_post_pass_refinement_obeys_clamps_uniqueness_and_the_shared_twelve_budget() {
    let original = (0.030, 0.080);
    let refined = (original.0, original.1 * 1.5);
    let mut count = 0;
    assert_eq!(adaptive_velocity_search(1, Some((0.100, 0.30)), None, |_, _| {
        count += 1; Ok((0.0, true))
    }).unwrap(), Some((0.100, 0.30)));
    assert_eq!(count, 1, "clamped P/I refinements duplicated evaluated pairs");
    let mut seen = Vec::new();
    assert_eq!(adaptive_velocity_search(1, Some((0.090, 0.250)), None, |kp, ki| {
        assert!(valid_adaptive_velocity_gains(1, (kp, ki)));
        seen.push((kp, ki)); Ok((10.0 - seen.len() as f64, true))
    }).unwrap(), Some((0.100, 0.30)));
    assert_eq!(seen, [(0.090, 0.250), (0.100, 0.250), (0.100, 0.30)]);
    let mut seen = Vec::new();
    assert_eq!(adaptive_velocity_search(1, Some(refined), Some(original), |kp, ki| {
        seen.push((kp, ki)); Ok((0.0, (kp, ki) == original))
    }).unwrap(), Some(original));
    assert_eq!(seen, [refined, original, (original.0 * 1.25, original.1)],
        "a previously rejected I refinement was retried");
    let higher_p = (original.0 * 1.25, original.1);
    let mut seen = Vec::new();
    assert_eq!(adaptive_velocity_search(1, Some(higher_p), Some(original), |kp, ki| {
        seen.push((kp, ki)); Ok((0.0, (kp, ki) == original))
    }).unwrap(), Some(original));
    assert_eq!(seen, [higher_p, original, refined], "a previously rejected P refinement was retried");
    let mut seen = Vec::new();
    assert_eq!(adaptive_velocity_search(1, Some((0.100, 0.080)), Some((0.080, 0.080)), |kp, ki| {
        seen.push((kp, ki)); Ok((0.0, (kp, ki) == (0.080, 0.080)))
    }).unwrap(), Some((0.080, 0.080)));
    assert_eq!(seen, [(0.100, 0.080), (0.080, 0.080), (0.080, 0.080 * 1.5)],
        "boundary P must not retry an already rejected 0.100 one ULP below it");
    for first_pass in [11, 12] {
        let mut seen = Vec::new();
        let result = adaptive_velocity_search(1, Some((0.01352, 0.1352)), Some(original), |kp, ki| {
            assert!(!seen.contains(&(kp, ki)));
            seen.push((kp, ki)); Ok((0.0, seen.len() >= first_pass))
        }).unwrap();
        assert_eq!(seen.len(), 12);
        assert_eq!(result, seen.get(first_pass - 1).copied(), "refinement exceeded budget or selected equal cost");
    }
    let mut count = 0;
    assert_eq!(adaptive_velocity_search(3, None, None, |_, _| {
        count += 1; Ok((0.0, true))
    }).unwrap(), Some((0.012, 0.032)));
    assert_eq!(count, 1, "G4 gained an unrequested refinement");
}

#[test]
fn jm_reserved_i_probe_is_reachable_even_when_every_p_only_candidate_fails() {
    for anchor_i in [0.080_f32, 0.250, 0.300] {
        let anchor = (0.030, anchor_i);
        let higher_i = (0.100, (anchor_i * 1.5).min(0.30));
        for saved in [None, Some((0.01352, 0.1352)), Some(higher_i)] {
            let mut seen = Vec::new();
            let found = adaptive_velocity_search(1, saved, Some(anchor), |kp, ki| {
                assert!(!seen.contains(&(kp, ki)));
                assert!(valid_adaptive_velocity_gains(1, (kp, ki)));
                seen.push((kp, ki));
                Ok((0.0, (kp, ki) == higher_i))
            }).unwrap();
            assert_eq!(found, Some(higher_i));
            assert_eq!(seen.iter().filter(|gains| **gains == higher_i).count(), 1);
            assert!(seen.len() <= 9 && seen.len() <= 12, "reserved candidate lost budget: {seen:?}");
            if saved != Some(higher_i) && anchor_i < 0.30 {
                let high_p = seen.iter().position(|gains| *gains == (0.100, anchor_i)).unwrap();
                assert_eq!(seen[high_p + 1], higher_i, "weak defaults preceded the reserved I probe");
            }
            if let Some(last) = seen.last() {
                assert!(*last == higher_i || *last == (0.100, (higher_i.1 * 1.5).min(0.30)),
                    "post-pass refinement continued recursively: {seen:?}");
            }
        }
    }
    let reserved = (0.100, 0.080 * 1.5);
    let mut seen = Vec::new();
    assert!(adaptive_velocity_search(1, None, Some((0.030, 0.080)), |kp, ki| {
        seen.push((kp, ki));
        if (kp, ki) == reserved { Err("模拟CAN断线".into()) } else { Ok((0.0, false)) }
    }).unwrap_err().contains("模拟CAN断线"));
    assert_eq!(seen.last(), Some(&reserved));
    assert_eq!(seen.len(), 7);
}

#[test]
fn full_angle_validation_rejects_missing_sectors_and_local_tracking_bias() {
    let info = info_for_tests();
    let make = |sign: i16| (0..1024).map(|i| {
        [((i % 256) * 64) as u16, (sign * 650) as u16, 0]
    }).collect::<Vec<Sample>>();
    let a = make(1);
    let mut b = make(-1);
    assert!(fit::velocity_scan_score(&info, [&a, &b], 650).is_ok());
    assert!(fit::velocity_scan_score(&info, [&a, &b[..200]], 650).is_err());
    let missing: Vec<_> = b.iter().copied().filter(|s| s[0] < 12000).collect();
    assert!(fit::velocity_scan_score(&info, [&a, &missing], 650).unwrap_err().contains("共同覆盖"));
    // Global mean and standard deviation pass, but one angle sector is slow.
    for s in &mut b { if s[0] < 2048 { s[1] = (-480_i16) as u16; } }
    assert!(fit::velocity_scan_score(&info, [&a, &b], 650).unwrap_err().contains("机械角区"));
    for s in &mut b { s[1] = (-1400_i16) as u16; }
    assert!(fit::velocity_scan_score(&info, [&a, &b], 650).unwrap_err().contains("峰值"));
}

#[test]
fn smoothing_velocity_does_not_hide_bad_displacement_response() {
    let mut samples: Vec<Sample> = (1..360).map(|i| {
        [((i as f64 * 0.005 * 650.0).round() as i16) as u16, 650, 0]
    }).collect();
    assert!(fit::velocity_trial_score(&info_for_tests(), &samples, 650).is_ok());
    for (i, s) in samples.iter_mut().enumerate() {
        s[0] = ((i as f64 * 0.005 * 1000.0).round() as i16) as u16;
    }
    assert!(fit::velocity_trial_score(&info_for_tests(), &samples, 650).unwrap_err().contains("位移差分"));
}

#[test]
fn adaptive_motion_checks_reject_early_reverse_spikes() {
    let mut velocity: Vec<Sample> = (1..360).map(|i|
        [((i as f64 * 3.25).round() as i16) as u16, 650, 0]).collect();
    velocity[10][1] = (-1400_i16) as u16;
    assert!(fit::velocity_trial_score(&info_for_tests(), &velocity, 650).unwrap_err().contains("绝对峰值"));
    let mut position = vec![[80, 0, 0]; 359];
    position[10][0] = (-121_i16) as u16;
    assert!(fit::position_score(&position, 80).is_ok());
    assert!(fit::position_trial_score(&position, 80).unwrap_err().contains("绝对峰值"));
}

fn settled_position_samples(goal: i16, residual: i16) -> Vec<Sample> {
    // Match the actual 1.8 s / 5 ms firmware capture: 359 signed, integer-mrad
    // samples, with a one-second approach followed by holding the endpoint.
    (1..360).map(|i| {
        let position = (f64::from(goal + residual) * (f64::from(i) * 0.005).min(1.0)).round() as i16;
        [position as u16, 0, 0]
    }).collect()
}

#[test]
fn position_acceptance_uses_absolute_ten_mrad_for_all_steps() {
    for goal in [20, -20, 80, -80, 200, -200] {
        for error in [-10, -4, 4, 10] {
            assert!(fit::position_trial_score(&settled_position_samples(goal,error),goal).is_ok());
        }
        for error in [-11, 11] {
            let samples = settled_position_samples(goal, error);
            let reason = fit::position_trial_score(&samples, goal).unwrap_err();
            assert!(reason.contains("平均残差") || reason.contains("绝对峰值"), "{reason}");
        }
    }
}

#[test]
fn position_grade_keeps_stable_quantized_offset_but_rejects_error_above_ten() {
    for goal in [-20_i16, 20] {
        let sign = -goal.signum();
        let mut samples = settled_position_samples(goal, 2 * sign);
        let preferred = fit::position_trial_score(&samples, goal).unwrap();
        assert!(fit::position_accuracy(&samples, goal).unwrap());
        // Reproduce the 6006's 2.01 mrad average and 2 mrad span at rest.
        for (row, delta) in samples[269..272].iter_mut().zip([1, 3, 3]) {
            row[0] = (goal + delta * sign) as u16;
        }
        assert!(!fit::position_accuracy(&samples, goal).unwrap());
        assert!(fit::position_trial_score(&samples, goal).unwrap() > preferred);
        let report = fit::position_trial_report(&samples, goal).unwrap();
        assert!(report.contains("2.01 mrad") && report.contains("稳定可用"), "{report}");
        samples = settled_position_samples(goal, 10 * sign);
        assert!(!fit::position_accuracy(&samples, goal).unwrap());
        samples[269][0] = (goal + 11 * sign) as u16;
        assert!(fit::position_trial_score(&samples, goal).unwrap_err().contains("10.01 mrad"));
        assert!(fit::position_trial_report(&samples, goal).unwrap().contains("未通过"));
    }
}

#[test]
fn position_acceptance_rejects_tail_hunting_with_zero_mean_error() {
    for goal in [20, -20, 200, -200] {
        let mut samples = settled_position_samples(goal, 0);
        for (index, sample) in samples[269..].iter_mut().enumerate() {
            sample[0] = (goal + if index < 45 { -2 } else { 2 }) as u16;
        }
        assert!(fit::position_score(&samples, goal).is_ok());
        let reason = fit::position_trial_score(&samples, goal).unwrap_err();
        assert!(reason.contains("位置范围 4.0") && !reason.contains("平均残差"), "{reason}");
    }
}

#[test]
fn position_acceptance_respects_integer_mrad_boundaries_and_complete_hold_window() {
    for goal in [20, -20, 80, -80, 200, -200] {
        for residual in [-2, 2] {
            assert!(fit::position_trial_score(&settled_position_samples(goal, residual), goal).is_ok());
        }
        let mut samples = settled_position_samples(goal, 0);
        for (index, sample) in samples[269..].iter_mut().enumerate() {
            sample[0] = (goal + if index % 2 == 0 { -1 } else { 2 }) as u16;
        }
        assert!(fit::position_trial_score(&samples, goal).is_ok());
        let report = fit::position_trial_report(&samples, goal).unwrap();
        assert!(report.contains("+0.50 mrad") && report.contains("范围 3.0") && report.contains("采样分辨率1 mrad"), "{report}");
        assert!(fit::position_trial_score(&samples[..358], goal).unwrap_err().contains("359 点"));

        // One excursion at the first sample of the final 90 must not be hidden
        // by later perfect holding or an average-only acceptance policy.
        samples.fill([goal as u16, 0, 0]);
        samples[268][0] = (goal + 4) as u16;
        assert!(fit::position_trial_score(&samples, goal).is_ok());
        samples[269][0] = (goal + 4) as u16;
        assert!(fit::position_trial_score(&samples, goal).unwrap_err().contains("位置范围 4.0"));
    }
    assert!(fit::position_trial_score(&vec![[0; 3]; 359], 0).unwrap_err().contains("非零目标"));
}

struct PipelineBus {
    info: Info, raw_direction: f64,
    saved: Words, staged: Words, reply: Option<Frame>, improves: bool,
    fault: u8, kind: u8, goal: i16, count: u16, phase: f64, origin: f64, bad_velocity: bool,
    bootstrap_ripple_fraction: f64, final_ripple_fraction: f64,
    tracking_only_gains: Option<(f32, f32)>,
    minimum_final_velocity_kp: f32,
    final_velocity_only_ki: Option<f32>,
    velocity_bias_without_ki: Option<(f32, f64)>,
    velocity_bias_without_kp: Option<(f32, f64)>,
    minimum_scan_motor_speed: f64, fault_at_scan_goal: Option<i16>,
    scan_stall_cured_by_map: bool,
    bad_small_position: Option<i16>,
    fail_first_final_position: bool,
    position_runs: Vec<(i16, [u32; 3])>,
    trials: Vec<(u8, u8)>, trial_goals: Vec<i16>, trial_gains: Vec<(f32, f32)>, commits: usize, stops: usize,
}

impl PipelineBus {
    fn new(improves: bool, fault: u8) -> Self {
        let mut saved = [0; WORDS];
        saved[0] = HAS_RL | HAS_ENC;
        saved[1] = 0.1517_f32.to_bits(); saved[2] = 0.000075_f32.to_bits();
        saved[3] = 0.000086_f32.to_bits(); saved[6] = u32::from_le_bytes([14, 1, 1, 0]);
        saved[10] = 3.0_f32.to_bits(); saved[TABLE..].fill(42);
        // Zero revisits are covered by zero_hold's own bus; this one does not answer feedback.
        let info = Info { abs_unknown: true, ..info_for_tests() };
        Self { info, raw_direction: 1.0,
            saved, staged: saved, reply: None, improves, fault, kind: 0, goal: 0,
            count: 0, phase: 0.4, origin: 0.4, bad_velocity: false,
            bootstrap_ripple_fraction: 0.04, final_ripple_fraction: 0.0,
            tracking_only_gains: None,
            minimum_final_velocity_kp: 0.0,
            final_velocity_only_ki: None, velocity_bias_without_ki: None, velocity_bias_without_kp: None,
            minimum_scan_motor_speed: 0.0, fault_at_scan_goal: None,
            scan_stall_cured_by_map: false,
            bad_small_position: None,
            fail_first_final_position: false, position_runs: Vec::new(),
            trials: vec![], trial_goals: vec![], trial_gains: vec![], commits: 0, stops: 0 }
    }

    fn tracking_scale(&self) -> f64 {
        let gains = (f32::from_bits(self.staged[8]), f32::from_bits(self.staged[9]));
        if (matches!(self.kind, VELOCITY | COG | COG_CHECK)
            && self.tracking_only_gains.is_some_and(|allowed| allowed != gains))
            || (self.kind == VELOCITY && (gains.0 < self.minimum_final_velocity_kp
                || self.final_velocity_only_ki.is_some_and(|allowed| gains.1 != allowed))) { return 0.5; }
        if self.kind == VELOCITY {
            let mut measured_scale = 1.0;
            if let Some((preferred, scale)) = self.velocity_bias_without_kp {
                if gains.0 != preferred { measured_scale *= scale; }
            }
            if let Some((preferred, scale)) = self.velocity_bias_without_ki {
                if gains.1 != preferred { measured_scale *= scale; }
            }
            return measured_scale;
        }
        1.0
    }

    fn scan_motion(&self, elapsed: f64) -> (f64, f64) {
        if f64::from(self.goal).abs() * 0.001 * self.info.gear >= self.minimum_scan_motor_speed
            || (self.scan_stall_cured_by_map && self.improves && self.kind == COG_CHECK
                && self.staged[0] & HAS_COG != 0) {
            return (elapsed, 1.0);
        }
        // Real stop/go displacement: mean speed remains near the command, but
        // 15% of each half-second cycle is stationary. The old stall gate must
        // reject this scan even when its mean and total travel look acceptable.
        let cycles = (elapsed / 0.5).floor();
        let phase = elapsed - cycles * 0.5;
        (cycles * 0.5 + (phase - 0.075).max(0.0) / 0.85, if phase < 0.075 { 0.0 } else { 1.0 / 0.85 })
    }

    fn scan_fault(&self) -> u8 {
        if self.kind >= COG && self.fault_at_scan_goal.is_none_or(|goal| self.goal.abs() == goal) { self.fault } else { 0 }
    }

    fn sample(&self, index: u16) -> Sample {
        let t = f64::from(index + 1) * 0.005;
        let goal = f64::from(self.goal);
        let signed = |v: f64| (v.round() as i16) as u16;
        match self.kind {
            CURRENT => {
                let v = if index >= 200 { self.goal as u16 } else { 0 };
                [v, 0, v]
            }
            VELOCITY => {
                let integral = if t < 0.25 { t * t / 0.5 } else { t - 0.125 };
                let scale = self.tracking_scale();
                let velocity = if self.bad_velocity && index == 100 { goal * 2.1 }
                    else { goal * scale * (t / 0.25).min(1.0) * (1.0 + self.final_ripple_fraction * if index % 2 == 0 { 1.0 } else { -1.0 }) };
                [signed(goal * scale * integral), signed(velocity), signed(goal.signum() * 300.0)]
            }
            POSITION => {
                let first_final = self.fail_first_final_position && self.goal == 200
                    && self.position_runs.iter().filter(|(target, _)| *target == 200).count() == 1;
                let residual = if first_final || self.bad_small_position == Some(self.goal) { -11.0 * goal.signum() } else { 0.0 };
                [signed((goal + residual) * t.min(1.0)), 0, 0]
            }
            COG | COG_CHECK => {
                let scale = self.tracking_scale();
                let (elapsed, speed) = self.scan_motion(t);
                let angle = self.origin + self.raw_direction * goal * 0.001 * self.info.gear * elapsed * scale;
                let amplitude = if self.kind == COG_CHECK && self.improves { 0.005 } else { self.bootstrap_ripple_fraction };
                [(angle.rem_euclid(std::f64::consts::TAU) * self.info.cpr / std::f64::consts::TAU) as u16,
                    signed(goal * scale * speed * (1.0 + amplitude * angle.sin())),
                    signed(300.0 * goal.signum() + 120.0 * angle.sin())]
            }
            _ => panic!("unexpected trial {}", self.kind),
        }
    }
}

impl CanBus for PipelineBus {
    fn send(&mut self, frame: &Frame) -> Result<(), yfoc_can::CanError> {
        let [op, seq, a, b, c, d, e, f] = frame.data;
        let mut reply = [op, seq, 0, 0, 0, 0, 0, 0];
        match (op, a) {
            (INFO, 0) => reply[2..].copy_from_slice(&[1, self.info.board,
                5 | if self.info.dual { 2 } else { 0 }, self.info.pole_hint, self.info.teeth[0], self.info.teeth[1]]),
            (INFO, 1) => {
                reply[2] = if self.info.cpr == 16384.0 { 14 } else { 16 };
                reply[3] = self.info.aux_dir as i8 as u8;
                reply[4..6].copy_from_slice(&((self.info.gear * 1000.0).round() as u16).to_le_bytes());
                reply[6..].copy_from_slice(&((self.info.aux_tol * 1000.0).round() as u16).to_le_bytes());
            }
            (INFO, 2) => {
                reply[2..4].copy_from_slice(&24000_u16.to_le_bytes());
                reply[6] = self.saved[0] as u8;
                reply[7] = u8::from(self.info.abs_unknown);
            }
            (INFO, page @ 4..=7) => reply[2..].copy_from_slice(&info_page(page, self.info.limits)),
            (INFO, INFO_PAGE_RL) => {}
            (INFO, INFO_PAGE_ZERO) => {}
            (INFO, INFO_PAGE_PIPE_OUTER) => {
                reply[0] |= OP_ERROR;
                reply[2] = ERR_INVALID;
            }
            (PROFILE, 0) => self.staged = self.saved,
            (PROFILE, 1) => {
                let bytes: Vec<_> = self.staged.iter().flat_map(|w| w.to_le_bytes()).collect();
                assert_eq!(u32::from_le_bytes([c, d, e, f]), crc32fast::hash(&bytes));
                self.commits += 1; self.saved = self.staged;
            }
            (READ, index) => reply[2..6].copy_from_slice(&self.staged[usize::from(index)].to_le_bytes()),
            (WRITE, index) => self.staged[usize::from(index)] = u32::from_le_bytes([c, d, e, f]),
            (START, kind) => {
                self.kind = kind; self.goal = i16::from_le_bytes([c, d]); self.trials.push((kind, b));
                self.trial_goals.push(self.goal);
                if kind == POSITION {
                    self.position_runs.push((self.goal, self.staged[10..13].try_into().unwrap()));
                }
                self.trial_gains.push((f32::from_bits(self.staged[8]), f32::from_bits(self.staged[9])));
                self.origin = self.phase;
                self.count = match kind {
                    CURRENT => 839,
                    VELOCITY | POSITION => 359,
                    _ => ((900.0 + 3.05 * std::f64::consts::TAU / (f64::from(self.goal).abs() * 0.001 * self.info.gear) * 1000.0)
                        .clamp(2600.0, 9800.0) / 5.0).floor() as u16 - 1,
                };
                self.phase += self.raw_direction * self.info.gear * match kind {
                    CURRENT => 0.0,
                    VELOCITY => f64::from(self.goal) * 0.001 * 1.675 * self.tracking_scale(),
                    POSITION => f64::from(self.goal) * 0.001,
                    _ => f64::from(self.goal) * 0.001 * self.scan_motion(f64::from(self.count) * 0.005).0 * self.tracking_scale(),
                };
            }
            (STATUS, _) if self.scan_fault() == 2 => return Err(yfoc_can::CanError::new("模拟CAN断线")),
            (STATUS, _) => {
                let failed = self.scan_fault() == 1;
                reply[2..].copy_from_slice(&[if failed { 4 } else { 3 }, self.kind,
                    self.count as u8, (self.count >> 8) as u8, if failed { 11 } else { 0 }, 1]);
            }
            (SAMPLE, _) => {
                for (dst, value) in reply[2..].chunks_exact_mut(2).zip(self.sample(u16::from_le_bytes([a, b]))) {
                    dst.copy_from_slice(&value.to_le_bytes());
                }
            }
            (STOP, _) => { self.stops += 1; return Ok(()); }
            _ if op < INFO => {
                self.reply = disable_ack(frame);
                return Ok(());
            }
            _ => panic!("unexpected command {op:x}/{a}"),
        }
        self.reply = Some(Frame { id: 0x481, data: reply });
        Ok(())
    }
    fn recv_timeout(&mut self, _: Duration) -> Result<Option<Frame>, yfoc_can::CanError> { Ok(self.reply.take()) }
    fn shutdown(&mut self) -> Result<(), yfoc_can::CanError> { Ok(()) }
}

// Exercise the entire public Auto action without a pre-existing alignment.
// Keep real host fitting, RAM writes, CRC/readback, and trial sequencing.
struct AutoPipelineBus {
    inner: PipelineBus,
    truncate_ff: bool,
    stall_with_ff: bool,
    oscillating_hold: bool,
    oscillate_once: bool,
    miss_first_hold: bool,
    voltage_loop: bool,
    improves_ff: bool,
    pipe: Option<u8>,
    pipe_error: Option<u8>,
    outer_page: bool,
    outer_reply: [u16; 3],
    reject_commit: bool,
    status_queries: usize,
    readback_words: usize,
    runs: Vec<(u8, u8, i16, u32)>,
}

impl AutoPipelineBus {
    fn fresh() -> Self {
        let mut inner = PipelineBus::new(true, 0);
        inner.info.board = 1;
        inner.info.gear = 7.75;
        inner.saved = [0; WORDS];
        inner.staged = inner.saved;
        Self {
            inner,
            truncate_ff: false, stall_with_ff: false, oscillating_hold: false, oscillate_once: false, miss_first_hold: false, voltage_loop: false, improves_ff: true, pipe: None,
            pipe_error: None, outer_page: false, outer_reply: [0; 3], runs: Vec::new(),
            reject_commit: false, status_queries: 0, readback_words: 0,
        }
    }

    fn stage_pipeline(&mut self) {
        let mut w = [0; WORDS];
        w[0] = HAS_RL | HAS_CURRENT | HAS_PID | HAS_ENC | HAS_COG;
        w[1] = 0.5f32.to_bits();
        w[2] = 0.00025f32.to_bits();
        w[3] = 0.00030f32.to_bits();
        w[4] = 1.0f32.to_bits();
        w[5] = 200.0f32.to_bits();
        w[6] = u32::from_le_bytes([14, 1, 255, 0]);
        w[7] = 0.2f32.to_bits();
        w[8] = 0.008f32.to_bits();
        w[9] = 0.080f32.to_bits();
        w[10] = 2.0f32.to_bits();
        w[11] = 0.05f32.to_bits();
        w[W_EXT_MAGIC] = EXT_MAGIC;
        w[W_PSI] = 0.02f32.to_bits();
        w[W_KT] = 0.23f32.to_bits();
        w[W_J] = 0.00012f32.to_bits();
        w[W_B] = 0.0004f32.to_bits();
        w[W_COULOMB] = 0.012f32.to_bits();
        w[W_BW] = 1000.0f32.to_bits();
        self.inner.staged = w;
    }

    fn electrical_sample(&self, index: u16) -> Sample {
        let &(kind, variant, mv, _) = self.runs.last().unwrap();
        let tau = std::f64::consts::TAU;
        let signed = |value: f64| value.round() as i16 as u16;
        match kind {
            ENC => {
                let origin = if self.runs.len() > 2 { 5200.0 } else { 3100.0 };
                let raw = (origin + f64::from(variant as i8) * f64::from(index) * 24.0).rem_euclid(16384.0);
                let theta = raw * tau / 16384.0;
                let elec = 14.0 * (theta + 0.010 * (2.0 * theta).sin()) + 0.55;
                [raw as u16, 0, (elec.rem_euclid(tau) * 65536.0 / tau).round() as u32 as u16]
            }
            // The verified sign must replace the provisional positive sign in
            // the staged alignment before the first electrical trial.
            DIR => [(-10 * index as i16) as u16, 0, 0],
            RES => {
                let tick = (index + 1) * 10;
                let voltage = f64::from(mv) * [0.35, 0.65, 1.0, 0.5][usize::from(tick / 4000)];
                [signed(voltage / 0.5), signed(voltage), tick]
            }
            LD | LQ => {
                let tick = index + 1;
                let period = if tick < 600 { 16.0 } else { 28.0 };
                let omega = tau / (period * 0.00005);
                let reactance = omega * if kind == LD { 0.00025 } else { 0.00030 };
                let phase = tau * f64::from(tick) / period;
                let current = f64::from(mv) * (phase - reactance.atan2(0.5)).sin() / reactance.hypot(0.5);
                [signed(current), signed(f64::from(mv) * phase.sin()), tick]
            }
            _ => unreachable!(),
        }
    }

    fn run(&mut self) -> Result<ResultView, String> {
        execute(self, Action::Run { node: 1, step: Step::Auto, excitation: EncoderExcitation::default() },
            &AtomicBool::new(false), |_| {})
    }
}

impl CanBus for AutoPipelineBus {
    fn send(&mut self, frame: &Frame) -> Result<(), yfoc_can::CanError> {
        let [op, seq, a, b, lo, hi, token_lo, token_hi] = frame.data;
        let mut reply = [op, seq, 0, 0, 0, 0, 0, 0];
        if op == START {
            let goal = i16::from_le_bytes([lo, hi]);
            assert_eq!(self.inner.commits, 0, "Auto must not commit an intermediate profile");
            if a == PIPE {
                self.outer_reply[0] = u16::from_le_bytes([token_lo, token_hi]);
                self.outer_reply[1] = goal as u16;
                self.pipe = Some(self.pipe_error.unwrap_or(if self.truncate_ff {
                    ERR_DATA
                } else if self.oscillating_hold {
                    yfoc_protocol::commission::ERR_NOISE
                } else {
                    0
                }));
                if self.pipe == Some(0) { self.stage_pipeline(); }
            } else {
                self.pipe = None;
                let w = self.inner.staged;
                if a == DIR {
                    assert_eq!(w[6].to_le_bytes(), [14, 1, 1, 0]);
                    assert_eq!(w[15], HARMONIC_MAGIC);
                }
                if a >= RES {
                    assert_eq!(w[6].to_le_bytes(), [14, 1, 255, 0]);
                    assert_eq!(w[0] & HAS_ENC, HAS_ENC);
                }
                if a >= CURRENT {
                    assert_ne!(w[0] & HAS_RL, 0);
                    assert!((f32::from_bits(w[1]) - 0.5).abs() < 0.01);
                }
            }
            self.runs.push((a, b, goal, ff_ma(&self.inner.staged)));
        }
        if op == READ && self.inner.commits > 0 { self.readback_words += 1; }
        match (op, a) {
            (INFO, 0) => {
                let info = &self.inner.info;
                let caps = (if self.voltage_loop { 8 } else { 12 })
                    | u8::from(self.inner.saved[0] & HAS_ENC != 0)
                    | if info.dual { INFO_DUAL } else { 0 };
                reply[2..].copy_from_slice(&[1, info.board, caps, info.pole_hint, info.teeth[0], info.teeth[1]]);
            }
            (PROFILE, PROFILE_COMMIT) if self.reject_commit => {
                assert_ne!(self.inner.staged, self.inner.saved);
                self.inner.commits += 1;
                reply[0] |= OP_ERROR;
                reply[2] = ERR_FAULT;
            }
            (yfoc_protocol::CMD_GET_STATUS, _) => {
                assert!(self.reject_commit && self.inner.commits == 1);
                self.status_queries += 1;
                let [lo, hi] = yfoc_protocol::FAULT_CMD_TIMEOUT.to_le_bytes();
                self.inner.reply = Some(Frame {
                    id: yfoc_protocol::ids(1).status,
                    data: [yfoc_protocol::STATE_FAULT, lo, hi, 0, 0, 0, 0, 0],
                });
                return Ok(());
            }
            (INFO, 4) => {
                for (slot, mv) in reply[2..].chunks_exact_mut(2).zip([550_u16, 350, 700]) {
                    slot.copy_from_slice(&mv.to_le_bytes());
                }
            }
            (INFO, INFO_PAGE_PIPE_OUTER) if self.outer_page => {
                for (bytes, value) in reply[2..].chunks_exact_mut(2).zip(self.outer_reply) {
                    bytes.copy_from_slice(&value.to_le_bytes());
                }
            }
            (INFO, INFO_PAGE_RL) if self.pipe_error.is_some() => {
                reply[2..4].copy_from_slice(&3156_u16.to_le_bytes());
                reply[4..].copy_from_slice(&327_u32.to_le_bytes());
            }
            (STATUS, _) if self.pipe.is_some() => {
                let failed = self.pipe.unwrap();
                reply[2..].copy_from_slice(&[if failed == 0 { 3 } else { 4 }, PIPE,
                    if failed == 0 { 8 } else { 0 }, 0, failed, 1]);
            }
            (SAMPLE, _) if self.pipe == Some(0) => {}
            (START, PIPE) => {}
            (SAMPLE, _) if self.inner.kind <= LQ => {
                for (dst, word) in reply[2..].chunks_exact_mut(2).zip(self.electrical_sample(u16::from_le_bytes([a, b]))) {
                    dst.copy_from_slice(&word.to_le_bytes());
                }
            }
            _ => {
                self.inner.send(frame)?;
                if op == START {
                    self.inner.count = match a {
                        ENC => 740, DIR => 16, RES => 1599, LD | LQ => 1199,
                        VELOCITY if self.truncate_ff && ff_ma(&self.inner.staged) > 0 => 358,
                        _ => self.inner.count,
                    };
                }
                if op == SAMPLE && self.inner.kind == POSITION && self.miss_first_hold && self.inner.goal == 71
                    && self.inner.position_runs.iter().filter(|(goal,_)|*goal==71).count()==1 {
                    self.inner.reply.as_mut().unwrap().data[2..4].copy_from_slice(&60_i16.to_le_bytes());
                }
                if op == SAMPLE && self.inner.kind == POSITION && (self.oscillating_hold || (self.oscillate_once && self.inner.position_runs.iter().filter(|(g,_)|*g==-200).count()==1)) && self.inner.goal == -200 {
                    let offset = usize::from(u16::from_le_bytes([a, b])) * 6;
                    let capture = include_bytes!("fixtures/6006_hold_minus200.bin");
                    self.inner.reply.as_mut().unwrap().data[2..].copy_from_slice(&capture[offset..offset + 6]);
                }
                if op == SAMPLE && self.inner.kind == POSITION && self.stall_with_ff && ff_ma(&self.inner.staged) > 0 {
                    self.inner.reply.as_mut().unwrap().data[2..].fill(0);
                }
                if op == SAMPLE && self.inner.kind == VELOCITY {
                    let data = &mut self.inner.reply.as_mut().unwrap().data;
                    // Physical q current has opposite sign to output-axis effort.
                    let iq = -self.inner.goal.signum() * 300;
                    data[6..].copy_from_slice(&iq.to_le_bytes());
                    if !self.improves_ff || ff_ma(&self.inner.staged) == 0 {
                        for field in data[2..6].chunks_exact_mut(2) {
                            let x = i16::from_le_bytes([field[0], field[1]]);
                            field.copy_from_slice(&((f64::from(x) * 0.95).round() as i16).to_le_bytes());
                        }
                    }
                }
                return Ok(());
            }
        }
        self.inner.reply = Some(Frame { id: 0x481, data: reply });
        Ok(())
    }
    fn recv_timeout(&mut self, wait: Duration) -> Result<Option<Frame>, yfoc_can::CanError> {
        self.inner.recv_timeout(wait)
    }
    fn shutdown(&mut self) -> Result<(), yfoc_can::CanError> { self.inner.shutdown() }
}

#[test]
fn one_shot_auto_stages_verified_alignment_then_commits_only_the_validated_bundle() {
    let mut bus = AutoPipelineBus::fresh();
    let before = bus.inner.saved;
    let result = bus.run().unwrap();
    assert!(result.responses.is_empty());
    let candidate = result.candidate.unwrap();
    assert_eq!(candidate.before, before);
    assert_eq!(bus.inner.saved, before);
    assert_eq!(bus.inner.commits, 0);
    assert_eq!(candidate.after, bus.inner.staged);
    assert_eq!(candidate.after[6].to_le_bytes(), [14, 1, 255, 0]);
    assert_eq!(candidate.after[0] & 63, HAS_ENC | HAS_RL | HAS_CURRENT | HAS_PID | HAS_COG);
    assert_eq!(bus.runs, vec![(PIPE, 0, 0, 0)]);
    assert!(result.summary.contains("一键校准完成") && result.summary.contains("电机轴约 6 RPM"));
    let expected = candidate.after;
    execute(&mut bus, Action::Save(candidate), &AtomicBool::new(false), |_| {}).unwrap();
    assert_eq!(bus.inner.commits, 1);
    assert_eq!(bus.inner.saved, expected);
}

#[test]
fn pipeline_zero_timeout_distinguishes_legacy_error_and_keeps_measured_rl() {
    use yfoc_protocol::commission::{ERR_ZERO, ERR_ZERO_SETTLE};
    for code in [ERR_ZERO_SETTLE, ERR_ZERO] {
        let mut bus = AutoPipelineBus::fresh();
        bus.pipe_error = Some(code);
        let error = bus.run().unwrap_err();
        assert!(error.contains("第 4 步电角度零点"), "{error}");
        assert!(error.contains("已测 Rs 3.156 Ω，Ld 0.327 mH"), "{error}");
        assert!(!error.contains("已采集"), "{error}");
        if code == ERR_ZERO_SETTLE {
            assert!(error.contains("等待静止超时") && !error.contains("各极对"), "{error}");
        } else {
            assert!(error.contains("各极对") && error.contains("旧固件"), "{error}");
        }
        assert_eq!(bus.runs, [(PIPE, 0, 0, 0)]);
        assert_eq!(bus.inner.commits, 0);
    }
}

#[test]
fn one_shot_auto_never_commits_partial_results() {
    let mut bus = AutoPipelineBus::fresh();
    bus.truncate_ff = true;
    let before = bus.inner.saved;
    let error = bus.run().unwrap_err();
    assert!(error.contains("采样数据无效"), "{error}");
    assert!(!error.contains("已采集") && !error.contains("已测 Rs"), "{error}");
    assert!(bus.runs.last().is_some_and(|&(kind, _, _, _)| kind == PIPE));
    assert_eq!(bus.inner.commits, 0);
    assert_eq!(bus.inner.saved, before);
    assert!(bus.inner.stops >= 2);
}

fn jm_pipeline_cases() -> Vec<(&'static str, PipelineBus)> {
    let specs = [
        ("YH-JM", 8.0, true, [30, 31], 3.01_f32, 0.00045_f32, Some((0.008_f32, 0.080_f32))),
        ("YH-JM-4310", 10.0, false, [0, 0], 0.95, 0.000334, None),
        ("YH-JM-6006", 6.0, false, [0, 0], 0.165, 0.0001525, Some((0.008, 0.080))),
        ("YH-JM-6012", 7.75, false, [32, 31], 0.29, 0.0001695, Some((0.01352, 0.1352))),
    ];
    specs.into_iter().enumerate().map(|(index, (name, gear, dual, teeth, rs, inductance, gains))| {
        let mut bus = PipelineBus::new(true, 0);
        bus.info.board = 1; bus.info.gear = gear; bus.info.dual = dual;
        bus.info.teeth = teeth; bus.info.aux_dir = if dual { -1.0 } else { 0.0 };
        bus.info.aux_tol = if dual { 0.25 } else { 0.0 };
        bus.raw_direction = if index % 2 == 0 { 1.0 } else { -1.0 };
        bus.saved[0] |= if dual { HAS_AUX } else { 0 };
        bus.saved[1] = rs.to_bits(); bus.saved[2] = inductance.to_bits(); bus.saved[3] = inductance.to_bits();
        bus.saved[6] = u32::from_le_bytes([14, bus.raw_direction as i8 as u8, 1, 0]);
        bus.saved[7] = 0.37_f32.to_bits();
        // Real per-device harmonic coefficients must survive every PID/table
        // stage and the complete profile commit, for single and dual encoders.
        bus.saved[13] = (0.003 + index as f32 * 0.001).to_bits();
        bus.saved[14] = (-0.002_f32).to_bits(); bus.saved[15] = HARMONIC_MAGIC;
        if let Some((kp, ki)) = gains {
            bus.saved[0] |= HAS_PID | HAS_CURRENT;
            bus.saved[8] = kp.to_bits(); bus.saved[9] = ki.to_bits();
        } else {
            // Stale nonzero words without HAS_PID must not become a baseline.
            bus.saved[8] = 0.020_f32.to_bits(); bus.saved[9] = 0.200_f32.to_bits();
        }
        (name, bus)
    }).collect()
}

#[test]
fn jm_models_run_both_scopes_with_real_gear_and_preserve_their_own_calibration() {
    for low_speed in [false, true] {
        for (name, mut bus) in jm_pipeline_cases() {
            // Cover both improved-map and no-map paths for every model.
            bus.improves = !low_speed;
            if low_speed { bus.saved[0] |= HAS_COG; }
            let before = bus.saved;
            let baseline = saved_velocity_baseline(bus.info.board, &before).unwrap_or((0.008, 0.080));
            bus.tracking_only_gains = Some(baseline);
            let goals = adaptive_velocity_goals(bus.info.gear, low_speed).unwrap();
            let scan_goal = slow_cogging_plan(bus.info.gear).unwrap().0;
            let step = if low_speed { Step::PidLowSpeed } else { Step::Pid };
            let cancel = AtomicBool::new(false);
            let result = execute(&mut bus, Action::Run { node: 1, step,
                excitation: EncoderExcitation::default() }, &cancel, |_| {})
                .unwrap_or_else(|e| panic!("{name} low_speed={low_speed}: {e}"));
            let candidate = result.candidate.unwrap();
            assert_eq!(bus.commits, 0, "{name}: trial wrote NV");
            assert_eq!(bus.saved, before);
            assert_eq!(candidate.before, before);
            assert_eq!(candidate.board, 1);
            assert_eq!(&candidate.after[6..8], &before[6..8]);
            assert_eq!(&candidate.after[13..16], &before[13..16], "{name}: lost harmonic calibration");
            assert_eq!(candidate.after[0] & (HAS_ENC | HAS_AUX), before[0] & (HAS_ENC | HAS_AUX));
            assert_eq!(candidate.after[0] & HAS_COG != 0, bus.improves);
            for goal in [200, -200, 20, -20] {
                assert!(bus.trials.iter().zip(&bus.trial_goals).any(|((kind, variant), value)|
                    *kind == POSITION && *variant == 1 && *value == goal), "{name}: missing position validation {goal}");
            }
            if !bus.improves { assert_eq!(&candidate.after[TABLE..], &before[TABLE..]); }
            let first_cog = bus.trials.iter().position(|(kind, _)| *kind == COG).unwrap();
            let first_velocity = bus.trials.iter().position(|(kind, _)| *kind == VELOCITY).unwrap();
            assert_eq!(bus.trial_gains[first_cog], baseline, "{name}: bootstrap discarded local baseline");
            assert_eq!(bus.trial_gains[first_velocity], baseline, "{name}: fine tune discarded local baseline");
            assert_eq!(bus.trial_goals[first_cog], scan_goal);
            for goal in goals {
                for signed in [goal, -goal] {
                    assert!(bus.trials.iter().zip(&bus.trial_goals).any(|((kind, _), target)|
                        *kind == VELOCITY && *target == signed), "{name}: missing velocity {signed}");
                    assert!(bus.trials.iter().zip(&bus.trial_goals).any(|((kind, _), target)|
                        *kind == COG_CHECK && *target == signed), "{name}: missing full-angle {signed}");
                }
            }
            assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), baseline);
            let current_scale = 2.0 * std::f32::consts::PI * 180.0;
            assert!((f32::from_bits(candidate.after[4]) / (f32::from_bits(before[2]) * current_scale) - 1.0).abs() < 1e-5);
            assert!((f32::from_bits(candidate.after[5]) / (f32::from_bits(before[1]) * current_scale) - 1.0).abs() < 1e-5);
            let expected = candidate.after;
            execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
            assert_eq!(bus.commits, 1); assert_eq!(bus.saved, expected);
        }
    }
}

#[test]
fn failed_final_position_switches_gains_and_revalidates_all_steps_before_save() {
    let (_, mut bus) = jm_pipeline_cases().remove(2);
    bus.fail_first_final_position = true;
    let before = bus.saved;
    let cancel = AtomicBool::new(false);
    let candidate = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &cancel, |_| {}).unwrap().candidate.unwrap();
    let first = bus.position_runs.iter().position(|(goal, _)| *goal == 200).unwrap();
    let failed = bus.position_runs[first].1;
    let selected = bus.position_runs[first + 1].1;
    assert_ne!(failed, selected);
    for pid in [failed, selected] {
        for goal in [80, -80] {
            assert!(bus.position_runs[..first].contains(&(goal, pid)));
        }
    }
    assert_eq!(bus.position_runs.len(),first+5+8);
    assert!(bus.position_runs[first+5..].iter().all(|(_,pid)|*pid==selected));
    assert_eq!(&bus.position_runs[first..first+5], &[(200, failed), (200, selected),
        (-200, selected), (20, selected), (-20, selected)]);
    assert_eq!(bus.saved, before);
    assert_eq!(bus.commits, 0);
    assert_eq!(&candidate.after[10..13], &selected);
    execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
    assert_eq!(bus.commits, 1);
    assert_eq!(&bus.saved[10..13], &selected);
}

#[test]
fn final_small_position_failure_returns_no_candidate_and_never_saves() {
    for goal in [20, -20] {
        let (_, mut bus) = jm_pipeline_cases().pop().unwrap();
        bus.bad_small_position = Some(goal);
        let before = bus.saved;
        let mut log = Vec::new();
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |line| log.push(line));
        let reason = result.unwrap_err();
        assert!(reason.contains("最终位置验证失败") && reason.contains("未保存参数")
            && reason.contains("平均残差") && reason.contains("电机端折算位置"), "{reason}");
        let position_goals: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
            .filter_map(|((kind, _), value)| (*kind == POSITION).then_some(*value)).collect();
        assert_eq!(&position_goals[position_goals.len() - if goal > 0 { 3 } else { 4 }..],
            if goal > 0 { &[200, -200, 20][..] } else { &[200, -200, 20, -20][..] });
        assert!(log.iter().any(|line| line.contains("采样分辨率1 mrad")));
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
        assert!(bus.stops > 0);
    }
}

#[test]
fn jm_bootstrap_can_leave_unsuitable_saved_gains_without_saving_early() {
    let (_, mut bus) = jm_pipeline_cases().pop().unwrap();
    let before = bus.saved;
    bus.tracking_only_gains = Some((0.008, 0.080));
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {}).unwrap();
    let candidate = result.candidate.unwrap();
    let cog_gains: Vec<_> = bus.trials.iter().zip(&bus.trial_gains)
        .filter_map(|((kind, _), gains)| (*kind == COG).then_some(*gains)).collect();
    assert_eq!(cog_gains[0], (0.01352, 0.1352));
    assert!(cog_gains.contains(&(0.008, 0.080)), "JM default was never tried after saved gains failed");
    assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), (0.008, 0.080));
    assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
    assert_eq!(&candidate.after[13..16], &before[13..16]);
}

fn jm_faster_scan_bus(has_saved_pi: bool) -> PipelineBus {
    let (_, mut bus) = jm_pipeline_cases().pop().unwrap();
    if !has_saved_pi { bus.saved[0] &= !(HAS_PID | HAS_CURRENT); }
    bus.tracking_only_gains = Some((0.030, 0.080));
    bus.minimum_scan_motor_speed = 1.5;
    bus
}

#[test]
fn jm_faster_bootstrap_keeps_its_plan_for_final_recheck_and_no_map_fallback() {
    for has_saved_pi in [false, true] {
        for improves in [false, true] {
            let mut bus = jm_faster_scan_bus(has_saved_pi);
            bus.improves = improves;
            bus.saved[0] |= HAS_COG;
            let before = bus.saved;
            let mut log = Vec::new();
            let cancel = AtomicBool::new(false);
            let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
                excitation: EncoderExcitation::default() }, &cancel, |line| log.push(line)).unwrap();
            assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
            let candidate = result.candidate.unwrap();
            assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), (0.030, 0.080));
            assert_eq!(&candidate.after[13..16], &before[13..16]);
            assert_eq!(candidate.after[0] & HAS_COG != 0, improves);
            if !improves { assert_eq!(&candidate.after[TABLE..], &before[TABLE..]); }
            assert!(log.iter().any(|line| line.contains("欠速比例超限")), "slow-scan stall gate was bypassed");
            assert!(log.iter().any(|line| line.contains("齿槽采集速度 206 mrad/s")));
            let attempts = log.iter().filter(|line| line.starts_with("RAM 预整定")).count();
            assert_eq!(attempts, if improves { 4 } else { 10 });

            let first_cog = bus.trials.iter().position(|(kind, _)| *kind == COG).unwrap();
            assert_eq!(&bus.trial_goals[first_cog..first_cog + 5], &[103, 103, 103, 206, -206]);
            assert_eq!(bus.trial_gains[first_cog], saved_velocity_baseline(bus.info.board, &before).unwrap_or((0.008, 0.080)));
            let searched = after_mechanics(&bus.trials);
            let mut velocity_gains = Vec::new();
            for ((kind, _), gains) in bus.trials.iter().zip(&bus.trial_gains).skip(searched) {
                if *kind == VELOCITY && !velocity_gains.contains(gains) { velocity_gains.push(*gains); }
            }
            let expected = if has_saved_pi { vec![(0.01352, 0.1352), (0.030, 0.080), (0.030 * 1.25, 0.080), (0.030, 0.080 * 1.5)] }
                else { vec![(0.030, 0.080), (0.030 * 1.25, 0.080), (0.030, 0.080 * 1.5)] };
            assert_eq!(velocity_gains, expected);
            for goal in [203_i16, 250, 312] {
                for signed in [goal, -goal] {
                    assert!(bus.trials.iter().zip(&bus.trial_goals).any(|((kind, _), target)|
                        *kind == VELOCITY && *target == signed));
                    assert!(bus.trials.iter().zip(&bus.trial_goals).any(|((kind, _), target)|
                        *kind == COG_CHECK && *target == signed));
                }
            }
            let final_off: Vec<_> = bus.trials.iter().zip(&bus.trial_goals).skip(searched)
                .filter_map(|((kind, _), goal)| (*kind == COG).then_some(*goal)).collect();
            assert_eq!(final_off, if improves { vec![206, -206] } else { vec![] });
            let final_on: Vec<_> = bus.trials.iter().zip(&bus.trial_goals).skip(searched)
                .filter_map(|((kind, _), goal)| (*kind == COG_CHECK && goal.abs() == 206).then_some(*goal)).collect();
            assert_eq!(final_on, final_off, "final off/on speed or segment counts changed");
            assert!(bus.trials.contains(&(POSITION, 1)));
            let expected = candidate.after;
            execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
            assert_eq!(bus.commits, 1); assert_eq!(bus.saved, expected);
        }
    }
}

#[test]
fn jm_faster_scan_never_turns_a_tracking_failure_or_device_fault_into_a_save() {
    for fault in [0, 1, 2] {
        let mut bus = jm_faster_scan_bus(false);
        let before = bus.saved;
        if fault == 0 { bus.bad_velocity = true; }
        bus.fault = fault; bus.fault_at_scan_goal = Some(206);
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {});
        let message = result.unwrap_err();
        if fault == 1 {
            assert!(message.contains(&format!("已采集 {} 点", bus.count)), "{message}");
        }
        if fault == 0 {
            assert!(message.contains("未通过三档速度"), "{message}");
            assert!(bus.trials.iter().any(|(kind, _)| *kind == VELOCITY));
        } else {
            let scans: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
                .filter_map(|((kind, _), goal)| (*kind == COG).then_some(*goal)).collect();
            assert_eq!(scans, vec![103, 103, 103, 206], "protection/transport failure retried another plan");
            assert!(!bus.trials.iter().any(|(kind, _)| *kind == VELOCITY));
        }
        assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before); assert!(bus.stops > 0);
        assert!(!bus.trials.iter().any(|(kind, _)| *kind == POSITION));
    }
}

#[test]
fn jm_three_rad_bootstrap_runs_only_after_slower_failures_and_keeps_separate_rechecks() {
    for (name, mut bus) in jm_pipeline_cases().into_iter()
        .filter(|(name, _)| matches!(*name, "YH-JM-6006" | "YH-JM-4310")) {
        bus.saved[0] &= !(HAS_PID | HAS_CURRENT);
        bus.tracking_only_gains = Some((0.030, 0.080));
        bus.minimum_scan_motor_speed = 2.5;
        bus.scan_stall_cured_by_map = true;
        let before = bus.saved;
        let slow = slow_cogging_plan(bus.info.gear).unwrap().0;
        let middle = cogging_plan_for_speed(bus.info.gear, 1.6).unwrap().0;
        let fastest = cogging_plan_for_speed(bus.info.gear, 3.0).unwrap().0;
        let final_goals = adaptive_velocity_goals(bus.info.gear, false).unwrap();
        let mut log = Vec::new();
        let cancel = AtomicBool::new(false);
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &cancel, |line| log.push(line))
            .unwrap_or_else(|error| panic!("{name}: {error}"));
        let candidate = result.candidate.unwrap();
        assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
        assert_eq!(log.iter().filter(|line| line.starts_with("RAM 预整定")).count(), 5);
        let off: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
            .filter_map(|((kind, _), goal)| (*kind == COG).then_some(*goal)).collect();
        // Slower rejected segments cannot be pooled with the new speed. Only
        // the selected speed has a reverse scan, map check and final recheck.
        assert_eq!(&off[..6], &[slow, slow, slow, middle, fastest, -fastest]);
        assert_eq!(&off[6..], &[fastest, -fastest]);
        let checks: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
            .filter_map(|((kind, _), goal)| (*kind == COG_CHECK).then_some(*goal)).collect();
        assert_eq!(&checks[..2], &[fastest, -fastest]);
        assert_eq!(&checks[checks.len() - 2..], &[fastest, -fastest]);
        assert!(!checks.iter().any(|goal| goal.abs() == middle));
        for goal in final_goals {
            for signed in [goal, -goal] {
                assert!(bus.trials.iter().zip(&bus.trial_goals).any(|((kind, _), actual)|
                    *kind == VELOCITY && *actual == signed), "{name}: final speed validation missing");
            }
        }
        assert_eq!(&candidate.after[13..16], &before[13..16]);
        assert_ne!(candidate.after[0] & HAS_COG, 0);
        execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
        assert_eq!(bus.commits, 1);
    }
}

#[test]
fn jm_last_bootstrap_attempt_preserves_faults_tracking_gates_and_finite_budget() {
    for failure in 0..4 {
        let (_, mut bus) = jm_pipeline_cases().into_iter()
            .find(|(name, _)| *name == "YH-JM-6006").unwrap();
        bus.saved[0] &= !(HAS_PID | HAS_CURRENT);
        bus.tracking_only_gains = Some((0.030, 0.080));
        bus.minimum_scan_motor_speed = if failure == 0 { 3.1 } else { 2.5 };
        bus.scan_stall_cured_by_map = true;
        bus.bad_velocity = failure == 1;
        bus.fault = if failure >= 2 { failure - 1 } else { 0 };
        bus.fault_at_scan_goal = Some(500);
        let before = bus.saved;
        let mut log = Vec::new();
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |line| log.push(line));
        let error = result.unwrap_err();
        assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before); assert!(bus.stops > 0);
        assert!(!bus.trials.iter().any(|(kind, _)| *kind == POSITION));
        let attempts = log.iter().filter(|line| line.starts_with("RAM 预整定")).count();
        match failure {
            0 => {
                // Every bootstrap scan stalls, so tuning continues without a map and the stall fails PI validation.
                assert!(error.contains("未通过三档速度"), "{error}");
                assert!(log.iter().any(|line| line.contains("欠速比例超限")));
                assert_eq!(attempts, 10);
            }
            1 => {
                assert!(error.contains("未通过三档速度"), "{error}");
                assert_eq!(attempts, 5);
            }
            _ => {
                assert!(error.contains(if failure == 2 { "超过试验相电流" } else { "模拟CAN断线" }), "{error}");
                assert_eq!(attempts, 5);
                let scans: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
                    .filter_map(|((kind, _), goal)| (*kind == COG).then_some(*goal)).collect();
                assert_eq!(scans, [133, 133, 133, 267, 500]);
                assert!(!bus.trials.iter().any(|(kind, _)| *kind == VELOCITY));
            }
        }
    }
}

#[test]
fn jm_models_reject_bad_tracking_without_committing_or_losing_harmonic_data() {
    for (name, mut bus) in jm_pipeline_cases() {
        let before = bus.saved;
        bus.bad_velocity = true;
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {});
        assert!(result.unwrap_err().contains("未通过三档速度"), "{name}: unexpected failure");
        assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before); assert!(bus.stops > 0);
        let mut unique = Vec::new();
        for ((kind, _), gains) in bus.trials.iter().zip(&bus.trial_gains) {
            if *kind == VELOCITY && !unique.contains(gains) { unique.push(*gains); }
        }
        assert!(unique.len() <= 12, "{name}: candidate budget exceeded");
        assert!(!bus.trials.iter().any(|(kind, _)| *kind == POSITION));
    }
}

#[test]
fn jm_high_p_must_pass_actual_tracking_full_angle_and_position_before_becoming_saveable() {
    for fails_tracking in [false, true] {
        let (_, mut bus) = jm_pipeline_cases().into_iter()
            .find(|(name, _)| *name == "YH-JM-6006").unwrap();
        bus.saved[0] &= !(HAS_PID | HAS_CURRENT);
        bus.minimum_scan_motor_speed = 2.5;
        bus.scan_stall_cured_by_map = true;
        bus.minimum_final_velocity_kp = 0.100;
        bus.final_velocity_only_ki = Some(0.080);
        bus.bad_velocity = fails_tracking;
        let before = bus.saved;
        let cancel = AtomicBool::new(false);
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &cancel, |_| {});
        assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
        let mut candidates = Vec::new();
        for ((kind, _), gains) in bus.trials.iter().zip(&bus.trial_gains) {
            if *kind == VELOCITY && !candidates.contains(gains) { candidates.push(*gains); }
        }
        assert_eq!(&candidates[..6], &[(0.030, 0.080), (0.040, 0.080),
            (0.050, 0.080), (0.065, 0.080), (0.080, 0.080), (0.100, 0.080)]);
        assert!(candidates.len() <= 12);
        if fails_tracking {
            let error = result.unwrap_err();
            assert!(error.contains("未通过三档速度") && error.contains("峰值"), "{error}");
            assert!(!bus.trials.iter().any(|(kind, _)| *kind == POSITION));
            assert!(bus.stops > 0);
            continue;
        }
        let candidate = result.unwrap().candidate.unwrap();
        assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), (0.100, 0.080));
        assert_eq!(&candidate.after[13..16], &before[13..16]);
        for goal in [201_i16, 248, 310] {
            for signed in [goal, -goal] {
                for kind in [VELOCITY, COG_CHECK] {
                    assert!(bus.trials.iter().zip(&bus.trial_goals).zip(&bus.trial_gains)
                        .any(|(((actual_kind, _), actual_goal), gains)|
                            *actual_kind == kind && *actual_goal == signed && *gains == (0.100, 0.080)));
                }
            }
        }
        let positions: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
            .filter_map(|((kind, _), goal)| (*kind == POSITION).then_some(*goal)).collect();
        assert_eq!(&positions[positions.len() - 12..], &[200, -200, 20, -20, 92, 92, -156, -28, -92, -92, 156, 28]);
        execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
        assert_eq!(bus.commits, 1);
        assert_eq!(saved_velocity_baseline(1, &bus.saved), Some((0.100, 0.080)));
        assert_eq!(saved_velocity_baseline(3, &bus.saved), None);
        // A subsequent run must actually retest the saved high-P controller.
        let previous_trials = bus.trials.len();
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &cancel, |_| {}).unwrap();
        let searched = previous_trials + after_mechanics(&bus.trials[previous_trials..]);
        for (kind, from) in [(COG, previous_trials), (VELOCITY, searched)] {
            let index = bus.trials.iter().enumerate().skip(from)
                .find(|(_, (actual, _))| *actual == kind).unwrap().0;
            assert_eq!(bus.trial_gains[index], (0.100, 0.080));
        }
        assert!(result.candidate.is_some());
        assert_eq!(bus.commits, 1, "repeat validation must not implicitly save");
    }
}

#[test]
fn jm_selected_refinement_uses_its_own_reports_profile_and_final_rechecks() {
    for preferred_ki in [0.080, 0.080 * 1.5] {
        let (_, mut bus) = jm_pipeline_cases().into_iter()
            .find(|(name, _)| *name == "YH-JM-6006").unwrap();
        bus.saved[0] &= !(HAS_PID | HAS_CURRENT);
        bus.minimum_scan_motor_speed = 2.5;
        bus.scan_stall_cured_by_map = true;
        bus.minimum_final_velocity_kp = 0.100;
        // Both I candidates pass, but one has an observable 10% mean bias.
        bus.velocity_bias_without_ki = Some((preferred_ki, 0.90));
        let before = bus.saved;
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {}).unwrap();
        assert!(result.summary.contains("反馈均值+201.0"), "{}", result.summary);
        assert!(!result.summary.contains("反馈均值+180.9"), "summary used the other candidate's report");
        let candidate = result.candidate.unwrap();
        assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), (0.100, preferred_ki));
        let last_velocity = bus.trials.iter().rposition(|(kind, _)| *kind == VELOCITY).unwrap();
        // The refined candidate's own full-angle validation still follows its
        // short trials. Selection becomes final at the subsequent OFF scan.
        let final_recheck = bus.trials.iter().enumerate().skip(last_velocity + 1)
            .find(|(_, (kind, _))| *kind == COG).unwrap().0;
        assert!(bus.trial_gains[final_recheck..].iter().all(|gains| *gains == (0.100, preferred_ki)),
            "final scans or position tests used the last evaluated rather than selected gains");
        assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
    }
}

#[test]
fn jm_p_then_i_selection_keeps_reports_and_final_trials_on_the_chosen_pair() {
    let initial = (0.080_f32, 0.080_f32);
    let higher_p = 0.100;
    for preferred_kp in [initial.0, higher_p] {
        for preferred_ki in [initial.1, initial.1 * 1.5] {
            let (_, mut bus) = jm_pipeline_cases().into_iter()
                .find(|(name, _)| *name == "YH-JM-6006").unwrap();
            bus.saved[0] &= !(HAS_PID | HAS_CURRENT);
            bus.minimum_scan_motor_speed = 2.5;
            bus.scan_stall_cured_by_map = true;
            bus.minimum_final_velocity_kp = initial.0;
            // All three post-pass pairs meet the hard gates. Cost must retain
            // the better P, then compare I at that P rather than the last P tried.
            bus.velocity_bias_without_kp = Some((preferred_kp, 0.90));
            bus.velocity_bias_without_ki = Some((preferred_ki, 0.90));
            let before = bus.saved;
            let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
                excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {}).unwrap();
            assert!(result.summary.contains("反馈均值+201.0"), "{}", result.summary);
            assert!(!result.summary.contains("反馈均值+180.9") && !result.summary.contains("反馈均值+162.8"),
                "summary used another candidate's measured response");
            let selected = (preferred_kp, preferred_ki);
            let candidate = result.candidate.unwrap();
            assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), selected);
            let mut unique = Vec::new();
            for ((kind, _), gains) in bus.trials.iter().zip(&bus.trial_gains) {
                if *kind == VELOCITY && !unique.contains(gains) { unique.push(*gains); }
            }
            assert_eq!(&unique[unique.len() - 3..], &[initial, (higher_p, initial.1), (preferred_kp, initial.1 * 1.5)]);
            assert!(unique.len() <= 12);
            let last_velocity = bus.trials.iter().rposition(|(kind, _)| *kind == VELOCITY).unwrap();
            let final_recheck = bus.trials.iter().enumerate().skip(last_velocity + 1)
                .find(|(_, (kind, _))| *kind == COG).unwrap().0;
            assert!(bus.trial_gains[final_recheck..].iter().all(|gains| *gains == selected));
            assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
        }
    }
}

#[test]
fn jm_reserved_i_probe_runs_the_full_pipeline_without_a_prior_passing_velocity_candidate() {
    let (_, mut bus) = jm_pipeline_cases().into_iter()
        .find(|(name, _)| *name == "YH-JM-6006").unwrap();
    bus.saved[0] &= !(HAS_PID | HAS_CURRENT);
    bus.minimum_scan_motor_speed = 2.5;
    bus.scan_stall_cured_by_map = true;
    bus.minimum_final_velocity_kp = 0.100;
    let expected = (0.100, 0.080 * 1.5);
    bus.final_velocity_only_ki = Some(expected.1);
    let before = bus.saved;
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {}).unwrap();
    let candidate = result.candidate.unwrap();
    assert_eq!((f32::from_bits(candidate.after[8]), f32::from_bits(candidate.after[9])), expected);
    let mut unique = Vec::new();
    for ((kind, _), gains) in bus.trials.iter().zip(&bus.trial_gains) {
        if *kind == VELOCITY && !unique.contains(gains) { unique.push(*gains); }
    }
    assert_eq!(unique.len(), 8);
    assert_eq!(unique[6], expected);
    assert_eq!(unique[7], (expected.0, expected.1 * 1.5));
    for goal in [201_i16, 248, 310] {
        for signed in [goal, -goal] {
            for kind in [VELOCITY, COG_CHECK] {
                assert!(bus.trials.iter().zip(&bus.trial_goals).zip(&bus.trial_gains)
                    .any(|(((actual, _), target), gains)| *actual == kind && *target == signed && *gains == expected));
            }
        }
    }
    for goal in [200_i16, -200, 20, -20] {
        assert!(bus.trials.iter().zip(&bus.trial_goals).zip(&bus.trial_gains)
            .any(|(((kind, _), target), gains)| *kind == POSITION && *target == goal && *gains == expected));
    }
    assert_eq!(bus.commits, 0); assert_eq!(bus.saved, before);
}

struct FinalCogBus {
    inner: PipelineBus,
    lowest_goal: i16,
    improves_at_lowest_goal: bool,
    fails_without_map: bool,
    bad_final_on_velocity: bool,
    fault: Option<(i16, u8)>,
    saw_velocity: bool,
    final_recheck_start: Option<usize>,
    trial_has_map: Vec<bool>,
}

impl FinalCogBus {
    fn new(improves_at_lowest_goal: bool) -> Self {
        let (_, mut inner) = jm_pipeline_cases().into_iter()
            .find(|(name, _)| *name == "YH-JM-6006").unwrap();
        inner.saved[0] &= !(HAS_PID | HAS_CURRENT);
        inner.minimum_scan_motor_speed = 2.5;
        inner.scan_stall_cured_by_map = true;
        inner.minimum_final_velocity_kp = 0.100;
        inner.final_velocity_only_ki = Some(0.080);
        Self { inner, lowest_goal: 201, improves_at_lowest_goal, fails_without_map: false, bad_final_on_velocity: false,
            fault: None, saw_velocity: false, final_recheck_start: None, trial_has_map: vec![] }
    }
}

impl CanBus for FinalCogBus {
    fn send(&mut self, frame: &Frame) -> Result<(), yfoc_can::CanError> {
        let [op, _, kind, _, lo, hi, _, _] = frame.data;
        if op == START {
            let goal = i16::from_le_bytes([lo, hi]);
            if kind == VELOCITY {
                self.saw_velocity = true;
                self.inner.minimum_scan_motor_speed = 0.0;
                self.inner.bad_velocity = self.fails_without_map && self.inner.staged[0] & HAS_COG == 0;
            }
            if kind == COG && self.saw_velocity && self.final_recheck_start.is_none() {
                self.final_recheck_start = Some(self.inner.trials.len());
            }
            if self.final_recheck_start.is_some() && matches!(kind, COG | COG_CHECK) {
                self.inner.improves = self.improves_at_lowest_goal && goal.abs() == self.lowest_goal;
                self.inner.fault = self.fault.filter(|(at, code)| *at == goal.abs() && *code <= 2)
                    .map_or(0, |(_, code)| code);
            }
            self.trial_has_map.push(self.inner.staged[0] & HAS_COG != 0);
        }
        self.inner.send(frame)?;
        if op == SAMPLE && self.final_recheck_start.is_some()
            && self.fault == Some((self.inner.goal.abs(), 3)) {
            // Simulate a malformed raw encoder word, not an ordinary benefit rejection.
            self.inner.reply.as_mut().unwrap().data[2..4].copy_from_slice(&(self.inner.info.cpr as u16).to_le_bytes());
        }
        if op == SAMPLE && self.final_recheck_start.is_some() && self.bad_final_on_velocity
            && self.inner.kind == COG_CHECK && self.inner.goal.abs() == self.lowest_goal
            && u16::from_le_bytes([frame.data[2], frame.data[3]]) == 200 {
            let spike = (f64::from(self.inner.goal) * 2.1).round() as i16;
            self.inner.reply.as_mut().unwrap().data[4..6].copy_from_slice(&spike.to_le_bytes());
        }
        Ok(())
    }
    fn recv_timeout(&mut self, wait: Duration) -> Result<Option<Frame>, yfoc_can::CanError> {
        self.inner.recv_timeout(wait)
    }
    fn shutdown(&mut self) -> Result<(), yfoc_can::CanError> { self.inner.shutdown() }
}

#[test]
fn final_cog_benefit_can_be_proven_once_at_the_lowest_already_validated_speed() {
    let mut bus = FinalCogBus::new(true);
    let before = bus.inner.saved;
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {}).unwrap();
    assert!(result.summary.contains("学表 500 mrad/s，最终收益复核 201 mrad/s"), "{}", result.summary);
    let candidate = result.candidate.unwrap();
    assert_ne!(candidate.after[0] & HAS_COG, 0);
    assert_eq!(bus.inner.commits, 0); assert_eq!(bus.inner.saved, before);
    let start = bus.final_recheck_start.unwrap();
    for kind in [COG, COG_CHECK] {
        let goals: Vec<_> = bus.inner.trials.iter().zip(&bus.inner.trial_goals).skip(start)
            .filter_map(|((actual, _), goal)| (*actual == kind).then_some(*goal)).collect();
        // The 201 comparison must get its own two-segment plan; the 500
        // one-segment plan cannot establish the required two motor turns.
        assert_eq!(goals, [500, -500, 201, 201, -201, -201]);
    }
    assert!(!bus.inner.trials[start..].iter().any(|(kind, _)| *kind == VELOCITY),
        "unchanged accepted PI/table were unnecessarily retuned");
    assert!(bus.trial_has_map[start..].iter().all(|enabled| *enabled));
}

#[test]
fn final_cog_rejection_disables_the_table_and_repeats_every_required_check_before_save() {
    for failure in 0..3 {
        let mut bus = FinalCogBus::new(false);
        bus.fails_without_map = failure == 1;
        if failure == 2 { bus.inner.bad_small_position = Some(20); }
        let before = bus.inner.saved;
        let cancel = AtomicBool::new(false);
        let mut log = Vec::new();
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &cancel, |line| log.push(line));
        assert_eq!(bus.inner.commits, 0); assert_eq!(bus.inner.saved, before);
        assert!(log.iter().any(|line| line.contains("关闭补偿，固定已选 PI")));
        let searched = after_mechanics(&bus.inner.trials);
        let fallback = searched + bus.inner.trials[searched..].iter().position(|trial| *trial == (VELOCITY, 1)).unwrap();
        assert!(bus.trial_has_map[fallback..].iter().all(|enabled| !enabled));
        assert!(bus.inner.trial_gains[fallback..].iter().all(|gains| *gains == (0.100, 0.080)),
            "fallback must not open a second candidate budget");
        let mut unique = Vec::new();
        for ((kind, _), gains) in bus.inner.trials.iter().zip(&bus.inner.trial_gains) {
            if *kind == VELOCITY && !unique.contains(gains) { unique.push(*gains); }
        }
        assert_eq!(unique.len(), 7); assert!(unique.len() <= 12);
        if failure == 1 {
            assert!(result.unwrap_err().contains("关闭齿槽补偿后，同一速度 PI 未通过完整三档验证"));
            assert!(!bus.inner.trials[fallback..].iter().any(|(kind, _)| *kind == POSITION || *kind == COG_CHECK));
            assert!(bus.inner.stops > 0);
            continue;
        }
        for kind in [VELOCITY, COG_CHECK] {
            let goals: Vec<_> = bus.inner.trials.iter().zip(&bus.inner.trial_goals).skip(fallback)
                .filter_map(|((actual, _), goal)| (*actual == kind).then_some(*goal)).collect();
            assert_eq!(goals, [201, -201, 248, -248, 310, -310]);
        }
        let positions: Vec<_> = bus.inner.trials.iter().zip(&bus.inner.trial_goals).skip(fallback)
            .filter_map(|((kind, _), goal)| (*kind == POSITION).then_some(*goal)).collect();
        if failure == 2 {
            assert!(result.unwrap_err().contains("最终位置验证失败"));
            assert_eq!(&positions[positions.len() - 3..], &[200, -200, 20]);
            continue;
        }
        assert_eq!(&positions[positions.len() - 12..], &[200, -200, 20, -20, 92, 92, -156, -28, -92, -92, 156, 28]);
        let result = result.unwrap();
        assert!(result.summary.contains("已关闭齿槽表；同一 PI 重新通过全部三档验证"));
        let candidate = result.candidate.unwrap();
        assert_eq!(candidate.after[0] & HAS_COG, 0);
        assert_eq!(&candidate.after[TABLE..], &before[TABLE..]);
        assert_eq!(&candidate.after[13..16], &before[13..16]);
        execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
        assert_eq!(bus.inner.commits, 1);
        assert_eq!(bus.inner.saved[0] & HAS_COG, 0);
    }
}

#[test]
fn final_cog_scan_data_device_and_transport_failures_never_enter_quality_fallback() {
    for at_goal in [500, 201] {
        for failure in [1, 2, 3] {
            let mut bus = FinalCogBus::new(false);
            bus.fault = Some((at_goal, failure));
            let before = bus.inner.saved;
            let mut log = Vec::new();
            let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
                excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |line| log.push(line));
            let error = result.unwrap_err();
            if failure < 3 {
                assert!(error.contains(if failure == 1 { "超过试验相电流" } else { "模拟CAN断线" }), "{error}");
            } else { assert!(error.contains("原始角度") || error.contains("编码器"), "{error}"); }
            assert!(!log.iter().any(|line| line.contains("关闭补偿，固定已选 PI")));
            assert!(!bus.inner.trials[after_mechanics(&bus.inner.trials)..].iter().any(|trial| *trial == (VELOCITY, 1)));
            assert!(!bus.inner.trials.iter().any(|(kind, _)| *kind == POSITION));
            assert_eq!(bus.inner.commits, 0); assert_eq!(bus.inner.saved, before); assert!(bus.inner.stops > 0);
        }
    }
}

#[test]
fn final_cog_rms_improvement_cannot_hide_a_new_tracking_failure() {
    let mut bus = FinalCogBus::new(true);
    bus.bad_final_on_velocity = true;
    bus.fails_without_map = true;
    let before = bus.inner.saved;
    let mut log = Vec::new();
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |line| log.push(line));
    assert!(log.iter().any(|line| line.contains("最终补偿开启后的 201 mrad/s 跟踪未通过") && line.contains("绝对峰值")), "{log:?}");
    assert!(log.iter().any(|line| line.contains("关闭补偿，固定已选 PI")));
    assert!(result.unwrap_err().contains("关闭齿槽补偿后，同一速度 PI 未通过完整三档验证"));
    assert_eq!(bus.inner.commits, 0); assert_eq!(bus.inner.saved, before);
    assert!(!bus.inner.trials.iter().any(|(kind, _)| *kind == POSITION));
}

#[test]
fn adaptive_pipeline_returns_one_complete_candidate_and_saves_only_on_request() {
    for improves in [true, false] {
        let mut bus = PipelineBus::new(improves, 0);
        if !improves {
            bus.saved[0] |= HAS_COG | HAS_PID | HAS_CURRENT;
            bus.saved[4] = 0.091_f32.to_bits(); bus.saved[5] = 171.0_f32.to_bits();
            bus.saved[8] = 0.012_f32.to_bits(); bus.saved[9] = 0.032_f32.to_bits();
        }
        let before = bus.saved;
        let action = Action::Run { node: 1, step: Step::Pid, excitation: EncoderExcitation::default() };
        let cancel = AtomicBool::new(false);
        let result = execute(&mut bus, action, &cancel, |_| {}).unwrap();
        let candidate = result.candidate.unwrap();
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
        assert_eq!(candidate.before, before);
        assert_ne!(candidate.after[0] & HAS_PID, 0);
        assert_eq!(candidate.after[0] & HAS_COG != 0, improves);
        assert!(bus.trials.contains(&(VELOCITY, if improves { 2 } else { 1 })));
        assert!(bus.trials.contains(&(POSITION, 1)));
        let off_goals: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
            .filter_map(|((kind, _), goal)| (*kind == COG).then_some(*goal)).collect();
        assert_eq!(&off_goals[..4], &[800, 800, -800, -800]);
        let on_goals: Vec<_> = bus.trials.iter().zip(&bus.trial_goals)
            .filter_map(|((kind, _), goal)| (*kind == COG_CHECK && goal.abs() == 800).then_some(*goal)).collect();
        assert_eq!(&on_goals[..4], &[800, 800, -800, -800]);
        if !improves { assert_eq!(candidate.after[TABLE..], before[TABLE..]); }
        let expected = candidate.after;
        execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap();
        assert_eq!(bus.commits, 1);
        assert_eq!(bus.saved, expected);
    }
}

#[test]
fn status_faults_and_disconnection_stop_without_partial_save_or_retry() {
    for fault in [1, 2] {
        let mut bus = PipelineBus::new(true, fault);
        let before = bus.saved;
        let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {});
        let reason = result.unwrap_err();
        assert!(reason.contains(if fault == 1 { "超过试验相电流" } else { "模拟CAN断线" }));
        assert_eq!(bus.trials.iter().filter(|(kind, _)| *kind >= COG).count(), 1);
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
        assert!(bus.stops >= 2);
    }
}

#[test]
fn a_failed_primary_speed_does_not_run_other_speeds_or_long_angle_validation() {
    let mut bus = PipelineBus::new(true, 0);
    bus.bad_velocity = true;
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {});
    assert!(result.unwrap_err().contains("速度 PI 未通过"));
    let searched = after_mechanics(&bus.trials);
    for ((kind, _), goal) in bus.trials.iter().zip(bus.trial_goals).skip(searched) {
        if *kind == VELOCITY { assert_eq!(goal.abs(), 650); }
        if *kind == COG_CHECK { assert_eq!(goal.abs(), 800); }
    }
    assert_eq!(bus.commits, 0);
}

#[test]
fn ordinary_save_checks_all_words_and_handles_commit_ambiguity_without_retry() {
    use std::sync::Arc;
    use yfoc_can::CanError;
    struct SaveBus {
        inner: PipelineBus, mode: u8, fail_receive: bool,
        cancel: Arc<AtomicBool>, readback_words: usize,
    }
    impl CanBus for SaveBus {
        fn send(&mut self, frame: &Frame) -> Result<(), CanError> {
            let op = frame.data[0];
            let arg = frame.data[2];
            if op == yfoc_protocol::CMD_GET_STATUS {
                assert_eq!(self.mode, 3, "只有驱动故障需要查询节点状态");
                return Err(CanError::new("状态查询断线"));
            }
            if op == PROFILE && arg == 0 && self.inner.commits > 0 && self.mode == 5 {
                return Err(CanError::new("提交后断线"));
            }
            if op == READ && self.inner.commits > 0 { self.readback_words += 1; }
            if op == PROFILE && arg == 1 && self.mode == 2 {
                self.inner.commits += 1;
                self.inner.reply = Some(Frame { id: 0x481, data: [PROFILE | 0x80, frame.data[1], 8, 0, 0, 0, 0, 0] });
                return Ok(());
            }
            self.inner.send(frame)?;
            if op == WRITE && self.mode == 7 { self.cancel.store(true, Ordering::Relaxed); }
            if op == PROFILE && arg == 1 {
                match self.mode {
                    1 => self.fail_receive = true,
                    3 => self.inner.reply = Some(Frame { id: 0x481, data: [PROFILE | 0x80, frame.data[1], 5, 0, 0, 0, 0, 0] }),
                    4 => self.inner.saved[TABLE + 42] ^= 1,
                    6 => self.cancel.store(true, Ordering::Relaxed),
                    _ => (),
                }
            }
            Ok(())
        }
        fn recv_timeout(&mut self, wait: Duration) -> Result<Option<Frame>, CanError> {
            if self.fail_receive {
                self.fail_receive = false;
                self.inner.reply = None;
                return Err(CanError::new("提交应答丢失"));
            }
            self.inner.recv_timeout(wait)
        }
        fn shutdown(&mut self) -> Result<(), CanError> { Ok(()) }
    }
    for mode in 0..=7 {
        let cancel = Arc::new(AtomicBool::new(false));
        let mut bus = SaveBus { inner: PipelineBus::new(false, 0), mode, fail_receive: false,
            cancel: Arc::clone(&cancel), readback_words: 0 };
        let before = bus.inner.saved;
        let mut after = before;
        after[0] |= HAS_CURRENT | HAS_PID;
        after[4] = 0.091_f32.to_bits(); after[5] = 171.0_f32.to_bits();
        after[8] = 0.012_f32.to_bits(); after[9] = 0.032_f32.to_bits();
        let candidate = Candidate { responses: Vec::new(), node: 1, step: Step::Pid, board: 3, geometry: bus.inner.info.geometry(), before, after };
        let result = execute(&mut bus, Action::Save(candidate), cancel.as_ref(), |_| {});
        match mode {
            0 | 6 => {
                assert!(result.is_ok(), "mode {mode}: {result:?}");
                assert_eq!(bus.readback_words, WORDS);
                assert_eq!(bus.inner.saved, after);
            }
            1 => {
                let error = result.unwrap_err();
                assert!(error.contains("已保存并回读一致") && error.contains("应用结果未确认"));
                assert_eq!(bus.readback_words, WORDS);
                assert_eq!(bus.inner.saved, after);
            }
            2 => {
                let error = result.unwrap_err();
                assert!(error.contains("固件错误码 8") && error.contains("回读仍为原参数"));
                assert_eq!(bus.inner.saved, before);
                assert_eq!(bus.readback_words, WORDS);
            }
            3 => {
                let error = result.unwrap_err();
                assert!(error.contains("驱动故障") && error.contains("应用未确认"));
                assert!(error.contains("状态查询断线"));
                assert_eq!(bus.inner.saved, after);
                assert_eq!(bus.readback_words, WORDS);
            }
            4 => assert!(result.unwrap_err().contains("与提交值和原参数均不同")),
            5 => assert!(result.unwrap_err().contains("提交后断线")),
            7 => { assert!(result.is_err()); assert_eq!(bus.inner.saved, before); }
            _ => unreachable!(),
        }
        assert_eq!(bus.inner.commits, usize::from(mode != 7));
    }
}

#[test]
fn compensation_needs_real_improvement_without_excess_current() {
    assert!(check_cogging_improvement((0.34, 0.75), (0.29, 0.70)).is_ok());
    assert!(check_cogging_improvement((0.34, 0.75), (0.34, 0.70)).is_err());
    assert!(check_cogging_improvement((0.34, 0.75), (0.29, 0.94)).is_err());
}

#[test]
fn bootstrap_ripple_gate_admits_learnable_load_without_relaxing_final_tracking() {
    assert!(bootstrap_scan_quality(0.800 * 0.30, 800).unwrap().contains("不代表最终整定通过"));
    assert!(bootstrap_scan_quality(0.800 * 0.50, 800).is_err());
    assert!(bootstrap_scan_quality(f64::NAN, 800).is_err());
    let mut bus = PipelineBus::new(true, 0);
    // Sinusoidal bootstrap ripple RMS is 30% of target. The mean, stall,
    // travel and coverage checks remain valid, allowing map learning.
    bus.bootstrap_ripple_fraction = 0.30 * 2.0_f64.sqrt();
    // The final candidate has sustained 50% standard deviation: it must fail
    // even the explicitly adopted ATN2 engineering policy.
    bus.final_ripple_fraction = 0.50;
    let before = bus.saved;
    let mut log = Vec::new();
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |s| log.push(s));
    let error = result.unwrap_err();
    assert!(error.contains("速度 PI 未通过") && error.contains("标准差"));
    assert!(bus.trials.contains(&(VELOCITY, 2)), "bootstrap did not reach temporary-map validation");
    assert!(log.iter().any(|s| s.contains("扫描 RMS") && s.contains("0.4000") && s.contains("不代表最终整定通过")));
    assert_eq!(bus.saved, before);
    assert_eq!(bus.commits, 0);
}

#[test]
fn tuning_failure_never_commits_partial_results() {
    use yfoc_can::CanError;
    struct Bus {
        saved: Words, staged: Words, reply: Option<Frame>,
        kind: u8, goal: i16, trials: Vec<(u8, u8)>, commits: usize, stops: usize,
    }
    impl CanBus for Bus {
        fn send(&mut self, frame: &Frame) -> Result<(), CanError> {
            let [op, seq, a, b, c, d, e, f] = frame.data;
            let mut reply = [op, seq, 0, 0, 0, 0, 0, 0];
            match (op, a) {
                (INFO, 0) => reply[2..].copy_from_slice(&[1, 3, 5, 14, 0, 0]),
                (INFO, 1) => reply[2..].copy_from_slice(&[14, 0, 0xe8, 3, 0, 0]),
                (INFO, 2) => { reply[2..4].copy_from_slice(&24000_u16.to_le_bytes()); reply[6] = self.saved[0] as u8; }
                (INFO, page @ 4..=7) => reply[2..].copy_from_slice(&info_page(page, TrialLimits::for_board(BOARD_YH_ESC_G4))),
                (PROFILE, 0) => self.staged = self.saved,
                (PROFILE, 1) => { self.commits += 1; self.saved = self.staged; }
                (READ, index) => reply[2..6].copy_from_slice(&self.staged[usize::from(index)].to_le_bytes()),
                (WRITE, index) => self.staged[usize::from(index)] = u32::from_le_bytes([c, d, e, f]),
                (START, kind) => {
                    self.kind = kind; self.goal = i16::from_le_bytes([c, d]); self.trials.push((kind, b));
                    if kind != CURRENT { reply[0] |= 0x80; reply[2] = 10; }
                }
                (STATUS, _) => {
                    reply[2..].copy_from_slice(&[3, self.kind, 0x47, 3, 0, 1]); // 839 samples.
                }
                (SAMPLE, _) => {
                    let value = if u16::from_le_bytes([a, b]) >= 200 { self.goal as u16 } else { 0 };
                    reply[2..4].copy_from_slice(&value.to_le_bytes());
                    reply[6..8].copy_from_slice(&value.to_le_bytes());
                }
                (STOP, _) => { self.stops += 1; return Ok(()); }
                _ if op < INFO => {
                    self.reply = disable_ack(frame);
                    return Ok(());
                }
                _ => panic!("unexpected command {op:x}/{a}"),
            }
            self.reply = Some(Frame { id: 0x481, data: reply });
            Ok(())
        }
        fn recv_timeout(&mut self, _: Duration) -> Result<Option<Frame>, CanError> { Ok(self.reply.take()) }
        fn shutdown(&mut self) -> Result<(), CanError> { Ok(()) }
    }
    let mut profile = [0; WORDS];
    profile[0] = HAS_RL | HAS_ENC;
    profile[1] = 0.1517_f32.to_bits();
    profile[2] = 0.000075_f32.to_bits(); profile[3] = 0.000086_f32.to_bits();
    profile[6] = u32::from_le_bytes([14, 1, 1, 0]); profile[10] = 3.0_f32.to_bits();
    let mut bus = Bus { saved: profile, staged: profile, reply: None,
        kind: 0, goal: 0, trials: vec![], commits: 0, stops: 0 };
    let result = execute(&mut bus, Action::Run { node: 1, step: Step::Pid,
        excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {});
    assert!(result.unwrap_err().contains("超过试验速度"));
    assert_eq!(bus.commits, 0);
    assert_eq!(bus.saved, profile);
    assert!(bus.stops >= 2);
    assert_eq!(bus.trials.last(), Some(&(COG, 0)));
}

#[test]
fn selected_speed_scope_runs_every_requested_bidirectional_test_before_saving() {
    use clap::Parser;
    let parsed = crate::cli::Args::try_parse_from(["yfoc-host", "--commission", "pid-low-speed", "--commission-arm"]).unwrap();
    assert_eq!(parsed.commission, Some(Step::PidLowSpeed));
    assert!(!parsed.commission_save && Step::PidLowSpeed.moves());
    for (step, expected, low, label) in [
        (Step::Pid, vec![650, -650, 800, -800, 1000, -1000], 650, "650 / 800 / 1000"),
        (Step::PidLowSpeed, vec![650, -650, 350, -350, 1000, -1000], 350, "350 / 650 / 1000"),
    ] {
        let mut bus = PipelineBus::new(true, 0);
        let result = execute(&mut bus, Action::Run { node: 1, step,
            excitation: EncoderExcitation::default() }, &AtomicBool::new(false), |_| {}).unwrap();
        let velocity: Vec<_> = bus.trials.iter().zip(&bus.trial_goals).skip(after_mechanics(&bus.trials))
            .filter_map(|((kind, _), goal)| (*kind == VELOCITY).then_some(*goal)).collect();
        // Validation, then the friction feed-forward off/on comparison at the lowest goal.
        assert_eq!(velocity, [&expected[..], &[low, low, -low, -low]].concat());
        for goal in expected {
            assert!(result.summary.contains(&format!("全角{goal:+} mrad/s")));
        }
        assert!(result.summary.contains(label) && result.summary.contains("未验证其他速度"));
        assert_eq!(bus.commits, 0);
        let candidate = result.candidate.unwrap();
        assert_eq!(candidate.step, step);
        execute(&mut bus, Action::Save(candidate), &AtomicBool::new(false), |_| {}).unwrap();
        assert_eq!(bus.commits, 1);
    }
}

#[test]
fn auto_retries_completed_position_rejections_without_feedforward() {
    let mut bus = AutoPipelineBus::fresh();
    bus.oscillating_hold = true;
    let before = bus.inner.saved;
    let error = bus.run().unwrap_err();
    assert!(error.contains("噪声"), "{error}");
    assert_eq!(bus.runs, vec![(PIPE, 0, 0, 0)]);
    assert_eq!(bus.inner.saved, before);
    assert_eq!(bus.inner.commits, 0);
}

#[test]
fn auto_save_rejects_a_different_joint_or_inner_loop() {
    let mut bus = AutoPipelineBus::fresh();
    let candidate = bus.run().unwrap().candidate.unwrap();
    bus.inner.info.gear = 6.0;
    let cancel = AtomicBool::new(false);
    assert!(execute(&mut bus, Action::Save(candidate.clone()), &cancel, |_| {}).unwrap_err().contains("设备参数"));
    bus.inner.info.gear = 7.75;
    bus.voltage_loop = true;
    assert!(execute(&mut bus, Action::Save(candidate), &cancel, |_| {}).unwrap_err().contains("电流内环"));
    assert_eq!(bus.inner.commits, 0);
}

#[test]
fn jm2_ui_commit_fault_reads_status_once_and_compares_the_original_profile() {
    for auto_save in [false, true] {
        let mut bus = AutoPipelineBus::fresh();
        bus.reject_commit = true;
        bus.inner.info.board = yfoc_protocol::BOARD_YH_JM2;
        bus.inner.info.gear = 240.0 / 7.0;
        bus.inner.info.dual = true;
        bus.inner.info.teeth = [30, 31];
        bus.inner.info.cpr = 65536.0;
        let before = bus.inner.saved;
        let cancel = AtomicBool::new(false);
        let action = Action::Run { node: 1, step: Step::Auto, excitation: EncoderExcitation::default() };
        let result = execute_ui(&mut bus, action, auto_save, &cancel, |_| {});
        let error = if auto_save {
            result.unwrap_err()
        } else {
            let candidate = result.unwrap().candidate.unwrap();
            execute_ui(&mut bus, Action::Save(candidate), false, &cancel, |_| {}).unwrap_err()
        };
        assert!(error.contains("操作码 0x37") && error.contains("固件错误码 5"), "{error}");
        assert!(error.contains("COMMAND_TIMEOUT") && error.contains("0x0080"), "{error}");
        assert!(error.contains("回读仍为原参数") && error.contains("未确认保存成功"), "{error}");
        assert_eq!(bus.inner.commits, 1);
        assert_eq!(bus.status_queries, 1);
        assert_eq!(bus.readback_words, WORDS);
        assert_eq!(bus.inner.saved, before);
    }
}

#[test]
fn ui_auto_save_commits_only_after_full_success_and_keeps_report() {
    for mode in ["save", "review", "cancel", "truncated", "oscillating"] {
        let mut bus = AutoPipelineBus::fresh();
        let before = bus.inner.saved;
        bus.truncate_ff = mode == "truncated";
        bus.oscillating_hold = mode == "oscillating";
        let cancel = AtomicBool::new(false);
        let action = Action::Run { node: 1, step: Step::Auto, excitation: EncoderExcitation::default() };
        let result = execute_ui(&mut bus, action, mode != "review", &cancel, |msg| {
            if mode == "cancel" && msg.contains("正在复核设备") {
                cancel.store(true, Ordering::Release);
            }
        });
        assert_eq!(bus.inner.commits, usize::from(mode == "save"));
        if mode != "save" { assert_eq!(bus.inner.saved, before); }
        match mode {
            "save" => {
                let view = result.unwrap();
                assert!(view.candidate.is_none());
                assert!(view.summary.contains(&format!("{WORDS} 字回读一致")) && view.summary.contains("一键校准完成"));
                assert_eq!(view.flags, bus.inner.saved[0]);
            }
            "review" => assert!(result.unwrap().candidate.is_some()),
            "cancel" => assert!(result.unwrap_err().contains("已取消")),
            "oscillating" => assert!(result.unwrap_err().contains("噪声")),
            _ => assert!(result.unwrap_err().contains("采样数据无效")),
        }
    }
}

#[test]
fn oscillating_final_hold_requalifies_lower_p_before_returning_a_candidate() {
    let mut bus = AutoPipelineBus::fresh();
    let result = bus.run().unwrap();
    assert!(result.summary.contains("电机轴约 6 RPM") && result.summary.contains("C 相"));
    assert_eq!(bus.runs.iter().filter(|run| run.0 == PIPE).count(), 1);
    assert_eq!(bus.inner.commits, 0);
}

#[test]
fn missed_hold_restarts_entire_final_plan_with_another_position_pid() {
    let mut bus = AutoPipelineBus::fresh();
    let candidate = bus.run().unwrap().candidate.unwrap();
    assert!((f32::from_bits(candidate.after[8]) - 0.008).abs() < 1e-6);
    assert!((f32::from_bits(candidate.after[9]) - 0.080).abs() < 1e-6);
    assert_eq!(bus.inner.commits, 0);
}

#[test]
fn one_shot_auto_runs_the_firmware_pipeline_and_leaves_saving_to_the_user() {
    let mut bus = AutoPipelineBus::fresh();
    let action = Action::Run {node:1,step:Step::Auto,excitation:EncoderExcitation::default()};
    let mut messages = Vec::new();
    let result = execute(&mut bus,action,&AtomicBool::new(false),|s|messages.push(s)).unwrap();
    assert!(result.summary.contains("一键校准完成"));
    assert!(result.responses.is_empty());
    assert!(result.candidate.is_some());
    assert_eq!(bus.runs, vec![(PIPE, 0, 0, 0)]);
    assert_eq!(bus.inner.commits,0);
}

#[test]
fn auto_outer_frequency_is_sent_and_verified_before_returning_a_candidate() {
    let action = Action::AutoWithFrequency { node: 1, hz: 36.5 };
    let cancel = AtomicBool::new(false);
    let mut older = AutoPipelineBus::fresh();
    assert!(execute(&mut older, action.clone(), &cancel, |_| {}).unwrap_err().contains("不支持"));
    assert!(older.runs.is_empty());

    let mut newer = AutoPipelineBus::fresh();
    newer.outer_page = true;
    newer.outer_reply[2] = 300;
    let result = execute(&mut newer, action.clone(), &cancel, |_| {}).unwrap();
    let design = result.outer_design.unwrap();
    assert_eq!(design.requested_hz, Some(36.5));
    assert_eq!(design.designed_hz, 30.0);
    assert!(result.candidate.is_some());
    assert_eq!(newer.runs, [(PIPE, 0, 365, 0)]);
    assert_eq!(newer.inner.commits, 0);

    newer.outer_reply[2] = 0;
    assert!(execute(&mut newer, action, &cancel, |_| {}).unwrap_err().contains("回读不一致"));
    assert_eq!(newer.inner.commits, 0);
}

#[test]
fn import_previews_without_writing_rejects_stale_profile_and_backs_up_before_commit() {
    let mut bus = AutoPipelineBus::fresh();
    bus.stage_pipeline();
    bus.inner.saved = bus.inner.staged;
    let before = bus.inner.saved;
    let mut after = before;
    after[W_VEL_KP] = 0.125f32.to_bits();
    let stamp = SystemTime::now().duration_since(UNIX_EPOCH).unwrap().as_nanos();
    let root = std::env::temp_dir().join(format!("yfoc-import-{stamp}"));
    std::fs::create_dir(&root).unwrap();
    let source = root.join("import.json");
    export(&source, 17, &bus.inner.info, &after, 0.0).unwrap();
    let cancel = AtomicBool::new(false);
    let preview = execute(&mut bus, Action::PreviewImport { node: 1, path: source.clone() }, &cancel, |_| {})
        .unwrap().import_preview.unwrap();
    assert_eq!(preview.changed_words, 1);
    assert_eq!(bus.inner.saved, before);
    assert_eq!(bus.inner.commits, 0);

    bus.inner.saved[W_VEL_KI] = 1.234f32.to_bits();
    let error = super::run(&mut bus, Action::ApplyImport(preview.clone()), &cancel, Some(&root), |_| {})
        .unwrap_err();
    assert!(error.contains("已变化"));
    assert!(!root.join("backups").exists());
    assert_eq!(bus.inner.commits, 0);

    bus.inner.saved = before;
    let result = super::run(&mut bus, Action::ApplyImport(preview), &cancel, Some(&root), |_| {}).unwrap();
    assert_eq!(result.profile, after);
    assert_eq!(bus.inner.commits, 1);
    assert!(bus.runs.is_empty());
    let backup = std::fs::read_dir(root.join("backups")).unwrap().next().unwrap().unwrap().path();
    let archived: Value = serde_json::from_slice(&std::fs::read(&backup).unwrap()).unwrap();
    assert_eq!(archived["profile_words"], json!(before.as_slice()));
    std::fs::remove_file(backup).unwrap();
    std::fs::remove_dir(root.join("backups")).unwrap();
    std::fs::remove_file(source).unwrap();
    std::fs::remove_dir(root).unwrap();
}

