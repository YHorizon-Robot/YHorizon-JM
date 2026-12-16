//! Unloaded, output-axis identification. All coefficients are in equivalent
//! q current: I = M * dv/dt + B * v + C * sign(v) + bias. Neither Kt nor
//! gearbox efficiency is assumed. These are proposals, never acceptance tests.
use super::{adaptive_velocity_kp_limit, Sample};

const DT: f64 = 0.005;
const TO_PU: f64 = 0.45 / 20.0; // Servo_RunCurrent: CFG_V_LIMIT / CFG_I_LIMIT_A
/** @brief 摩擦前馈候选的整定策略上限，mA；同时不超过设备上报的库仑上限。 */
const FRICTION_POLICY_MA: f64 = 100.0;

#[derive(Debug)]
pub(super) struct Model {
    pub(super) seed: Option<(f32, f32)>,
    pub(super) friction_ma: u16,
    pub(super) report: String,
}

fn median(mut x: Vec<f64>) -> f64 {
    x.sort_by(f64::total_cmp);
    (x[(x.len() - 1) / 2] + x[x.len() / 2]) * 0.5
}

#[derive(Debug)]
struct Trace {
    speed: f64,
    current: f64,
    scatter: f64,
    start: f64,
    ramp: Vec<(f64, f64, f64)>,
}

fn trace(data: &[Sample], goal: i16, torque_dir: i8) -> Result<Trace, String> {
    let sign = f64::from(goal.signum());
    let target = f64::from(goal).abs() * 0.001;
    let value = |s: &Sample, i: usize| sign * f64::from(s[i] as i16) * 0.001;
    let vel = |s: &Sample| value(s, 1);
    let iq = |s: &Sample| value(s, 2) * f64::from(torque_dir);
    let mean =
        |x: &[Sample], f: &dyn Fn(&Sample) -> f64| x.iter().map(f).sum::<f64>() / x.len() as f64;
    // Variant 1 is 1.8 s @ 5 ms, excluding the terminal tick. Don't fit
    // another trace format (e.g. long raw-angle sweeps) as a velocity ramp.
    if data.len() != 359 || !(0.1..=1.2).contains(&target) {
        return Err(format!(
            "机械辨识需要完整 359 点斜坡，目标 {goal} mrad/s，收到 {} 点",
            data.len()
        ));
    }
    let tail = &data[119..]; // 600..1795 ms, well beyond the 250 ms ramp.
    let speed = mean(tail, &vel);
    let displacement = (value(tail.last().unwrap(), 0) - value(&tail[0], 0)) / (239.0 * DT);
    let clipped = data.iter().filter(|s| iq(s).abs() >= 0.98).count();
    let stalled = tail.iter().filter(|s| vel(s) < 0.20 * target).count();
    if !(0.55..=1.35).contains(&(speed / target))
        || (speed - displacement).abs() > target * 0.15
        || clipped > data.len() / 10
        || stalled > tail.len() / 5
    {
        return Err(format!("机械辨识 {goal:+} mrad/s 激励不足或停走：同向均速 {:.1}、位移均速 {:.1} mrad/s，欠速 {stalled}/240，接近限流 {clipped}/359", speed * 1000.0, displacement * 1000.0));
    }
    let blocks: Vec<_> = tail.chunks_exact(40).map(|x| mean(x, &iq)).collect();
    let current = median(blocks.clone());
    let scatter = median(blocks.iter().map(|x| (x - current).abs()).collect());
    // The first sustained 2 mrad excursion is only a startup-current proxy.
    // It includes acceleration; never feed it back as static friction.
    let moved = data
        .windows(3)
        .position(|w| w.iter().all(|s| value(s, 0) >= 0.002))
        .ok_or_else(|| format!("机械辨识 {goal:+} mrad/s 未检测到持续起步"))?;
    let start = data[..moved + 3]
        .windows(3)
        .map(|w| mean(w, &iq))
        .fold(0.0, f64::max);
    // Integrate over 50 ms instead of differentiating noisy 5 ms velocity.
    // Three-point endpoint means suppress encoder quantisation noise.
    let mut ramp = Vec::new();
    for i in (2..=37).step_by(5) {
        let v0 = mean(&data[i - 1..=i + 1], &vel);
        let v1 = mean(&data[i + 9..=i + 11], &vel);
        if v0 < 0.05 * target || v1 - v0 < 0.08 * target {
            continue;
        }
        let window = &data[i..i + 10];
        ramp.push((
            (v1 - v0) / (10.0 * DT),
            mean(window, &vel),
            mean(window, &iq),
        ));
    }
    Ok(Trace {
        speed,
        current,
        scatter,
        start,
        ramp,
    })
}

/// Pass exactly two distinct +/- goals, same PI and no cogging or friction FF.
/// `friction_max_ma` is the device's Coulomb bound from INFO page 7.
pub(super) fn identify(
    runs: &[(i16, Vec<Sample>)],
    torque_dir: i8,
    board: u8,
    friction_max_ma: u16,
) -> Result<Model, String> {
    let mut goals: Vec<_> = runs.iter().map(|r| r.0).filter(|&g| g > 0).collect();
    goals.sort_unstable();
    if !matches!(torque_dir, -1 | 1) || runs.len() != 4 || goals.len() != 2 || goals[0] == goals[1]
    {
        return Err("机械辨识需要有效转矩方向和两档不同速度的正反斜坡".into());
    }
    let get = |goal| {
        let (_, samples) = runs
            .iter()
            .find(|r| r.0 == goal)
            .ok_or_else(|| format!("机械辨识缺少 {goal:+} mrad/s"))?;
        trace(samples, goal, torque_dir)
    };
    let pairs = [
        (get(goals[0])?, get(goals[1])?),
        (get(-goals[0])?, get(-goals[1])?),
    ];
    let mut slopes = [0.0; 2];
    let mut noise = 0.0_f64;
    for (i, (lo, hi)) in pairs.iter().enumerate() {
        let dv = hi.speed - lo.speed;
        if dv < 0.04_f64.max(0.15 * hi.speed) || lo.current <= 0.0 || hi.current <= 0.0 {
            return Err(format!(
                "机械辨识速度跨度或转矩方向不可靠：Δv {dv:.3} rad/s，同向稳态 Iq {:.3}/{:.3} A",
                lo.current, hi.current
            ));
        }
        slopes[i] = (hi.current - lo.current) / dv;
        noise = noise.max(lo.scatter.max(hi.scatter));
    }
    // Equal directional weighting removes a constant current offset. A tiny
    // decrease in drag over a narrow velocity interval need not indicate a
    // negative damping coefficient. Test the *observed* change against noise
    // rather than extrapolating it to zero. Never use negative damping.
    let slope = 0.5 * (slopes[0] + slopes[1]);
    let b = slope.max(0.0);
    let slope_spread = (slopes[0] - slopes[1]).abs() * 0.5;
    let max_v = pairs[0].1.speed.max(pairs[1].1.speed);
    let load = pairs
        .each_ref()
        .map(|(lo, hi)| 0.5 * (lo.current + hi.current - b * (lo.speed + hi.speed)));
    let c = 0.5 * (load[0] + load[1]);
    let floor = 0.005_f64.max(noise);
    let uncertainty = 2.0 * floor + slope_spread * max_v;
    let startup = pairs.each_ref().map(|(lo, hi)| 0.5 * (lo.start + hi.start));
    let detail = format!("输出轴等效 Iq：起步正/反 {:.0}/{:.0} mA，库仑项 {:.0} mA，黏性项 {b:.4} A/(rad/s)（实测斜率 {slope:.4}，双向半差 {slope_spread:.4}），稳态分块电流离散 {:.0} mA",
        startup[0] * 1000.0, startup[1] * 1000.0, c * 1000.0, noise * 1000.0);
    let delta_i = pairs.each_ref().map(|(lo, hi)| hi.current - lo.current);
    if (delta_i[0] + delta_i[1]) * 0.5 < -2.0 * floor
        || c < -uncertainty
        || slope_spread * max_v > c.abs().max(4.0 * floor)
        || noise > 0.5 * pairs[0].1.current.min(pairs[1].1.current)
    {
        return Err(format!(
            "{detail}；方向分歧、波动或负阻尼过大，不生成机械候选"
        ));
    }
    let lower = pairs
        .iter()
        .flat_map(|(lo, hi)| [lo, hi])
        .map(|run| run.current - b * run.speed)
        .fold(f64::INFINITY, f64::min)
        - uncertainty;
    let friction_ma = (250.0 * lower).clamp(0.0, FRICTION_POLICY_MA.min(f64::from(friction_max_ma))).floor() as u16;
    // Require measurable excess current and agreement between both ramps in
    // each direction; a noisy steady drag estimate must not create inertia.
    let mut inertia = Vec::new();
    for (index, (lo, hi)) in pairs.iter().enumerate() {
        for run in [lo, hi] {
            let m: Vec<_> = run
                .ramp
                .iter()
                .filter_map(|&(acc, speed, current)| {
                    let excess = current - b * speed - load[index];
                    (excess > floor * 2.0).then_some(excess / acc)
                })
                .collect();
            if m.len() >= 3 && m.len() * 2 > run.ramp.len() {
                inertia.push(median(m));
            }
        }
    }
    let mut seed = None;
    let mut dynamic = format!(
        "加速信号不足或不一致（有效 {}/4），不推算速度 PI",
        inertia.len()
    );
    if inertia.len() == 4 && load.iter().all(|&x| x >= 0.0) && slopes.iter().all(|&x| x >= 0.0) {
        let m = median(inertia.clone());
        if inertia.iter().all(|x| (x - m).abs() < 0.5 * m) {
            // Match M*s² + (B+Kp)*s + Ki to a damped second order response.
            // 20 rad/s natural frequency, damping 0.9. Reject impossible
            // models rather than saturating unbounded gains into plausible ones.
            let kp = (2.0 * 0.9 * 20.0 * m - b) * TO_PU;
            let ki = 20.0 * 20.0 * m * TO_PU;
            dynamic = format!("等效惯性项 {m:.5} A/(rad/s²)，模型 PI {kp:.5}/{ki:.5}");
            if (0.0005..=f64::from(adaptive_velocity_kp_limit(board))).contains(&kp)
                && (0.001..=0.30).contains(&ki)
            {
                seed = Some((kp as f32, ki as f32));
            } else {
                dynamic.push_str(" 超出搜索范围，不采用");
            }
        }
    }
    let report = format!(
        "{detail}；{dynamic}；摩擦前馈候选 {friction_ma} mA（0 表示不采用，非零仍需开关复验）"
    );
    Ok(Model {
        seed,
        friction_ma,
        report,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plant(direction: i8, inertia: f64, viscous: f64, friction: f64) -> Vec<(i16, Vec<Sample>)> {
        [200_i16, -200, -400, 400]
            .into_iter()
            .map(|goal| {
                let target = f64::from(goal) * 0.001;
                let samples = (1..=359)
                    .map(|index| {
                        let t = f64::from(index) * DT;
                        let velocity = target * (t / 0.25).min(1.0);
                        let position = if t < 0.25 {
                            velocity * t * 0.5
                        } else {
                            target * (t - 0.125)
                        };
                        let acceleration = if t < 0.25 { target / 0.25 } else { 0.0 };
                        let current = inertia * acceleration
                            + viscous * velocity
                            + target.signum() * friction;
                        [position, velocity, current * f64::from(direction)]
                            .map(|v| (v * 1000.0).round() as i16 as u16)
                    })
                    .collect();
                (goal, samples)
            })
            .collect()
    }

    #[test]
    fn paired_ramps_recover_seed_in_firmware_units_and_bound_ff() {
        for direction in [-1, 1] {
            let mut runs = plant(direction, 0.025, 0.05, 0.52);
            // One corrupt steady block must not dominate the fit.
            for sample in &mut runs[0].1[150..165] {
                sample[2] = 0;
            }
            let model = identify(&runs, direction, 1, 250).unwrap();
            let (kp, ki) = model.seed.unwrap();
            assert!(
                (kp - 0.019125).abs() < 0.001 && (ki - 0.225).abs() < 0.01,
                "{model:?}"
            );
            assert_eq!(model.friction_ma, 100);
            assert!(identify(&runs, -direction, 1, 250).is_err());
        }
    }

    #[test]
    fn friction_is_not_taken_as_inertia_and_unphysical_fits_are_rejected() {
        let runs = plant(1, 0.0, 0.05, 0.20);
        let model = identify(&runs, 1, 1, 250).unwrap();
        assert!(model.seed.is_none() && (40..=50).contains(&model.friction_ma));
        assert!(identify(&plant(1, 0.01, -0.5, 0.5), 1, 1, 250).is_err());
        assert!(identify(&plant(1, 0.01, 0.05, 1.0), 1, 1, 250).is_err());
        assert!(identify(&runs[..3], 1, 1, 250).is_err());
        let mut bad = runs.clone();
        bad[0].1.pop();
        assert!(identify(&bad, 1, 1, 250).is_err());
        bad[0].1 = runs[3].1.clone();
        assert!(
            identify(&bad, 1, 1, 250).is_err(),
            "identical actual speed makes drag unidentifiable"
        );
    }
}
