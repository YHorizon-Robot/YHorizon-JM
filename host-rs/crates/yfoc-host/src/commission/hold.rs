//! Relative position holds with the final staged controller. Each firmware
//! trial starts at its own measured position, not at the previous command.
use super::{fit, Info, Link, PositionFailure, Sample, POSITION};

fn targets(gear: f64) -> Result<[i16; 8], String> {
    if !gear.is_finite() || gear <= 0.0 {
        return Err("多角度位置保持验证需要有效减速比".into());
    }
    // Nominal motor angles in mrad, clamped in output coordinates to leave
    // room for settling error in the next relative command.
    let mid = (550.0 / gear).round().clamp(60.0, 96.0) as i16;
    let far = 2 * mid;
    let near = (170.0 / gear).round().clamp(27.0, 42.0) as i16;
    Ok([mid, far, near, 0, -mid, -far, -near, 0])
}

pub(super) fn validate(
    link: &mut Link<'_>,
    info: &Info,
    progress: &mut dyn FnMut(String),
) -> Result<Result<String, PositionFailure>, String> {
    validate_with(info.gear, |goal| link.trial(POSITION, 1, goal), progress)
}

// Only a completed hold with detected oscillation requests a velocity Kp
// retry. Transport, protection, incomplete data and other tracking failures
// must propagate without initiating another move.
fn validate_with(
    gear: f64,
    mut trial: impl FnMut(i16) -> Result<Vec<Sample>, String>,
    progress: &mut dyn FnMut(String),
) -> Result<Result<String, PositionFailure>, String> {
    let points = targets(gear)?;
    let mut estimate = 0.0_f64;
    let mut reports = Vec::new();
    for (i, target) in points.into_iter().enumerate() {
        let goal = (f64::from(target) - estimate).round() as i16;
        // A 10 mrad offset at the near stop can leave <20 mrad for
        // the final return. Respect the minimum step, with no sign reversal.
        let goal = if target == 0 && (17..20).contains(&goal.unsigned_abs()) {
            goal.signum() * 20
        } else { goal };
        if !(20..=200).contains(&goal.unsigned_abs()) {
            return Err(format!(
                "多角度相对步长 {goal:+} mrad 超出验证范围，未保存参数"
            ));
        }
        let label = format!(
            "多角度保持 {}/8，距试验起点计划 {target:+} mrad，本段 {goal:+} mrad",
            i + 1
        );
        progress(label.clone());
        let samples = trial(goal)?;
        if samples.len() != 359 {
            return Err(format!(
                "{label}，采样不完整，收到 {} / 359 点，未保存参数",
                samples.len()
            ));
        }
        if let Err(reason) = fit::check_position_hold(&samples, goal) {
            return Ok(Err(PositionFailure::Oscillation(format!(
                "{label}，{reason}"
            ))));
        }
        if let Err(reason) = fit::position_accuracy(&samples, goal) {
            return Ok(Err(PositionFailure::Tracking(format!("{label}，{reason}"))));
        }
        // Correct accumulated tracking error without depending on one noisy
        // endpoint. Bridge-off drift between trials is not observable here.
        estimate += samples[samples.len() - 90..]
            .iter()
            .map(|s| f64::from(s[0] as i16))
            .sum::<f64>()
            / 90.0;
        let report = format!("{label}。{}", fit::position_trial_report(&samples, goal)?);
        progress(report.clone());
        reports.push(report);
    }
    Ok(Ok(format!(
        "多角度位置保持 8/8 通过，双向小步回访试验起点\n{}",
        reports.join("\n")
    )))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stable(goal: i16) -> Vec<Sample> {
        (1..360)
            .map(|i| [((i as i16).min(goal.abs()) * goal.signum()) as u16, 0, 0])
            .collect()
    }

    #[test]
    fn bounded_motor_angle_plan_revisits_origin_from_both_sides() {
        for gear in [1.0, 3.0, 6.0, 7.75, 10.0, 14.0, 25.0] {
            let mut moves = Vec::new();
            let result = validate_with(
                gear,
                |goal| {
                    moves.push(goal);
                    Ok(stable(goal))
                },
                &mut |_| {},
            )
            .unwrap()
            .unwrap();
            assert!(result.contains("8/8"));
            assert_eq!(moves.len(), 8);
            assert_eq!(moves[..4].iter().sum::<i16>(), 0);
            assert_eq!(moves[4..].iter().sum::<i16>(), 0);
            assert!(moves[3] <= -20 && moves[7] >= 20);
            assert!(moves.iter().all(|g| (20..=200).contains(&g.abs())));
        }
        assert_eq!(targets(6.0).unwrap(), [92, 184, 28, 0, -92, -184, -28, 0]);
        for invalid in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(validate_with(invalid, |_| panic!("unexpected motion"), &mut |_| {}).is_err());
        }
    }

    #[test]
    fn accumulated_error_is_corrected_and_only_oscillation_requests_retry() {
        for issue in ["oscillation", "short", "transport", "tracking"] {
            let mut moves = Vec::new();
            let result = validate_with(
                6.0,
                |goal| {
                    moves.push(goal);
                    if moves.len() == 1 {
                        return Ok(stable(goal - 2));
                    }
                    assert_eq!(moves.len(), 2, "must stop at first failure");
                    let mut samples = stable(goal);
                    match issue {
                        "oscillation" => {
                            for (i, sample) in samples.iter_mut().enumerate().skip(269) {
                                let sign = if i % 2 == 0 { 1_i16 } else { -1 };
                                sample[1] = (220 * sign) as u16;
                                sample[2] = (600 * sign) as u16;
                            }
                        }
                        "short" => samples.truncate(358),
                        "transport" => return Err("总线故障".into()),
                        _ => return Ok(stable(goal - 11)),
                    }
                    Ok(samples)
                },
                &mut |_| {},
            );
            assert_eq!(moves, [92, 94]);
            if issue == "oscillation" {
                assert!(matches!(
                    result.unwrap(),
                    Err(PositionFailure::Oscillation(_))
                ));
            } else if issue == "tracking" {
                assert!(matches!(result.unwrap(), Err(PositionFailure::Tracking(_))));
            } else {
                assert!(result.is_err());
            }
        }
    }
}
