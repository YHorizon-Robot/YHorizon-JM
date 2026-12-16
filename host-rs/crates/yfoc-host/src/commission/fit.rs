use std::f64::consts::TAU;

use super::{Info, Sample, POINTS};

fn signed(x: u16) -> f64 {
    f64::from(x as i16) * 0.001
}
fn wrap(x: f64) -> f64 {
    (x + TAU / 2.0).rem_euclid(TAU) - TAU / 2.0
}

fn unwrap(values: impl Iterator<Item = f64>) -> Vec<f64> {
    let mut prev = None;
    values
        .map(|x| {
            let next = prev.map_or(x, |p| p + wrap(x - p));
            prev = Some(next);
            next
        })
        .collect()
}

/**
 * @brief 把原始单圈角样本展开成连续路径（rad），相邻点按最短角距离衔接。
 */
pub(super) fn raw_path(samples: &[Sample], cpr: f64) -> Vec<f64> {
    unwrap(samples.iter().map(|s| f64::from(s[0]) * TAU / cpr))
}

/**
 * @brief 20 ms 位移差分：采样间隔 5 ms，第 i 个输出为 (path[i+4] - path[i]) / 0.020，
 *        对应窗口中点 i+2。所有位移差分速度都由此派生。
 */
pub(super) fn span_rates(path: &[f64]) -> impl Iterator<Item = f64> + '_ {
    path.windows(5).map(|w| (w[4] - w[0]) / 0.020)
}

fn mean(data: &[f64]) -> f64 {
    data.iter().sum::<f64>() / data.len() as f64
}

fn line(x: &[f64], y: &[f64]) -> Option<(f64, f64, f64)> {
    let mx = mean(x);
    let my = mean(y);
    let xx: f64 = x.iter().map(|v| (v - mx).powi(2)).sum();
    let xy: f64 = x.iter().zip(y).map(|(a, b)| (a - mx) * (b - my)).sum();
    let slope = xy / xx;
    if !slope.is_finite() {
        return None;
    }
    let offset = my - slope * mx;
    let err = (x
        .iter()
        .zip(y)
        .map(|(a, b)| (a * slope + offset - b).powi(2))
        .sum::<f64>()
        / x.len() as f64)
        .sqrt();
    Some((slope, offset, err))
}

fn circular_mean(values: &[f64]) -> (f64, f64) {
    let (sin, cos) = values
        .iter()
        .fold((0.0, 0.0), |(s, c), a| (s + a.sin(), c + a.cos()));
    (
        sin.atan2(cos).rem_euclid(TAU),
        sin.hypot(cos) / values.len() as f64,
    )
}

pub(super) struct Alignment {
    pub poles: u8,
    pub direction: i8,
    pub offset: f64,
    pub p95: f64,
    pub aux: Option<i8>,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct HarmonicFit {
    pub sin2_rad: f32,
    pub cos2_rad: f32,
}

#[derive(Debug)]
pub(super) struct HarmonicValidation {
    pub baseline_rms_rad: f64,
    pub corrected_rms_rad: f64,
}

/// Host-only evidence from the first sweep pair. Only `correction` is ever
/// written to the device; direction-dependent tracking lag is not geometry.
#[derive(Debug)]
pub(super) struct HarmonicCalibration {
    pub correction: HarmonicFit,
    observed: [[f64; 2]; 2],
    common: [f64; 2],
    directional: [f64; 2],
}

#[derive(Debug)]
pub(super) enum HarmonicFitError {
    Data(String),
    Quality(String),
}

impl HarmonicFitError {
    fn context(self, stage: &str) -> Self {
        match self {
            Self::Data(reason) => Self::Data(format!("{stage}：{reason}")),
            Self::Quality(reason) => Self::Quality(format!("{stage}：{reason}")),
        }
    }
}

const HARMONIC_FLOOR: f64 = 0.003; // mechanical radians
const ANGLE_BINS: usize = 48;
type AnglePoint = ([f64; 5], f64);

fn minimum_sweep_samples(pole_hint: u8) -> usize {
    // A 10 ms sample cadence gives only 40 + 50*pole_hint samples on the full
    // firmware trajectory. Preserve the 200-pair requirement on longer trials.
    match pole_hint {
        2 | 3 => 9 * (40 + 50 * usize::from(pole_hint)) / 10,
        _ => 200,
    }
}

pub(super) fn validate_encoder_samples(info: &Info, sweep: &[Sample]) -> Result<(), HarmonicFitError> {
    let minimum = minimum_sweep_samples(info.pole_hint);
    if sweep.len() < minimum {
        return Err(HarmonicFitError::Data(format!(
            "只有 {} 对有效编码器样本，需要至少 {minimum} 对", sweep.len())));
    }
    if !matches!(info.cpr, 16384.0 | 65536.0)
        || sweep.iter().any(|s| f64::from(s[0]) >= info.cpr)
    {
        return Err(HarmonicFitError::Data("主编码器原始值或分辨率无效".into()));
    }
    Ok(())
}

fn harmonic_points(
    info: &Info, alignment: &Alignment, sweep: &[Sample], command_sign: f64,
) -> Result<Vec<AnglePoint>, HarmonicFitError> {
    let pp = f64::from(alignment.poles) * f64::from(alignment.direction);
    validate_encoder_samples(info, sweep)?;
    if !(2.0..=30.0).contains(&pp.abs()) || !matches!(alignment.direction, -1 | 1) {
        return Err(HarmonicFitError::Data("二阶辨识的极对数或方向无效".into()));
    }
    // ENC already waits for field alignment before logging. Discard the ends of
    // travel as well, then use equal angular bins so slow/sticky sectors cannot dominate.
    let trim = sweep.len() / 100;
    let sweep = &sweep[trim..sweep.len() - trim];
    let raw = raw_path(sweep, info.cpr);
    let elec = unwrap(sweep.iter().map(|s| f64::from(s[2]) * TAU / 65536.0));
    let last = raw.len() - 1;
    if (elec[last] - elec[0]) * command_sign < 0.9 * TAU * pp.abs()
        || (raw[last] - raw[0]) * command_sign * pp.signum() < 0.9 * TAU
        || !line(&raw, &elec).is_some_and(|(slope, _, _)| (slope - pp).abs() <= 0.22)
    {
        return Err(HarmonicFitError::Quality("二阶辨识扫转的方向、行程或极对数不一致".into()));
    }
    let mut bins: [Vec<(f64, f64)>; ANGLE_BINS] = std::array::from_fn(|_| Vec::new());
    for (&r, &e) in raw.iter().zip(&elec) {
        let phase = r.rem_euclid(TAU);
        let bin = ((phase * ANGLE_BINS as f64 / TAU) as usize).min(ANGLE_BINS - 1);
        // Signed pp is already fixed by the base alignment. A constant per sweep
        // absorbs initial electrical turns, electrical offset and direction-dependent lag.
        bins[bin].push((phase, e / pp - r));
    }
    let mut points = Vec::with_capacity(ANGLE_BINS);
    let mut scattered = 0;
    for mut bin in bins {
        if bin.len() < 2 { continue; }
        bin.sort_unstable_by(|a, b| a.0.total_cmp(&b.0));
        let phase = bin[bin.len() / 2].0;
        bin.sort_unstable_by(|a, b| a.1.total_cmp(&b.1));
        let response = bin[bin.len() / 2].1;
        scattered += bin.iter().filter(|p| (p.1 - response).abs() > 0.04).count();
        let (s1, c1) = phase.sin_cos();
        let (s2, c2) = (2.0 * phase).sin_cos();
        points.push(([1.0, s1, c1, s2, c2], response));
    }
    if points.len() < 44 {
        return Err(HarmonicFitError::Quality(format!("二阶辨识仅覆盖 {}/{ANGLE_BINS} 个机械角区间", points.len())));
    }
    if scattered > sweep.len() / 10 {
        return Err(HarmonicFitError::Quality("同一机械角区间内的原始跟踪误差离散过大".into()));
    }
    Ok(points)
}

// At least 44 of 48 azimuth bins are populated. The five Fourier columns therefore
// have broad support. Partial pivoting also detects deficient inputs explicitly.
fn angular_regression<const N: usize>(
    points: &[AnglePoint], fixed: [f64; 2],
) -> Result<([f64; N], f64), String> {
    let response = |x: &[f64; 5], y: f64| y - fixed[0] * x[3] - fixed[1] * x[4];
    let mut matrix = [[0.0; N]; N];
    let mut rhs = [0.0; N];
    for (x, y) in points {
        for i in 0..N {
            rhs[i] += x[i] * response(x, *y);
            for j in 0..N { matrix[i][j] += x[i] * x[j]; }
        }
    }
    for i in 0..N {
        let pivot = (i..N).max_by(|&a, &b| matrix[a][i].abs().total_cmp(&matrix[b][i].abs())).unwrap();
        if matrix[pivot][i].abs() < 1e-8 { return Err("二阶辨识角度数据不独立".into()); }
        matrix.swap(i, pivot);
        rhs.swap(i, pivot);
        let divisor = matrix[i][i];
        for k in i..N { matrix[i][k] /= divisor; }
        rhs[i] /= divisor;
        for j in 0..N {
            if j == i { continue; }
            let factor = matrix[j][i];
            for k in i..N { matrix[j][k] -= factor * matrix[i][k]; }
            rhs[j] -= factor * rhs[i];
        }
    }
    let squared = points.iter().map(|(x, y)| {
        let fit: f64 = rhs.iter().zip(x).map(|(c, v)| c * v).sum();
        (response(x, *y) - fit).powi(2)
    }).sum::<f64>();
    Ok((rhs, (squared / points.len() as f64).sqrt()))
}

fn harmonic_tracks(info: &Info, alignment: &Alignment, sweeps: [&[Sample]; 2])
    -> Result<[Vec<AnglePoint>; 2], HarmonicFitError>
{
    Ok([harmonic_points(info, alignment, sweeps[0], 1.0).map_err(|e| e.context("正向扫转"))?,
        harmonic_points(info, alignment, sweeps[1], -1.0).map_err(|e| e.context("反向扫转"))?])
}

fn harmonic_coeff(points: &[AnglePoint]) -> Result<[f64; 2], HarmonicFitError> {
    let (fit, _) = angular_regression::<5>(points, [0.0; 2]).map_err(HarmonicFitError::Data)?;
    let coeff = [fit[3], fit[4]];
    if coeff[0].hypot(coeff[1]) > f64::from(super::HARMONIC_MAX_MRAD) / 1000.0 {
        return Err(HarmonicFitError::Quality("实测二阶补偿幅度超过 0.05 rad".into()));
    }
    Ok(coeff)
}

fn agreement(a: [f64; 2], b: [f64; 2], stage: &str) -> Result<(), HarmonicFitError> {
    let magnitude = (a[0] + b[0]).hypot(a[1] + b[1]) * 0.5;
    let distance = (a[0] - b[0]).hypot(a[1] - b[1]);
    // A large ripple must agree within 12 mrad; small signals also need a similar phase.
    let limit = (0.45 * magnitude).clamp(0.0025, 0.012);
    if distance > limit {
        return Err(HarmonicFitError::Quality(format!(
            "{stage}二阶系数不一致，矢量差 {:.2} mrad（上限 {:.2}）；A sin/cos {:+.2}/{:+.2} mrad、幅值 {:.2}，B sin/cos {:+.2}/{:+.2} mrad、幅值 {:.2}",
            distance * 1000.0, limit * 1000.0, a[0] * 1000.0, a[1] * 1000.0,
            a[0].hypot(a[1]) * 1000.0, b[0] * 1000.0, b[1] * 1000.0, b[0].hypot(b[1]) * 1000.0)));
    }
    Ok(())
}

fn common_and_directional(observed: [[f64; 2]; 2], stage: &str)
    -> Result<([f64; 2], [f64; 2]), HarmonicFitError>
{
    let [a, b] = observed;
    let common = [(a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5];
    let directional = [(a[0] - b[0]) * 0.5, (a[1] - b[1]) * 0.5];
    let radius = common[0].hypot(common[1]);
    let odd_radius = directional[0].hypot(directional[1]);
    // Engineering bounds for a bidirectional model replace the old direct
    // forward/reverse agreement gate. A large antisymmetric signal must not
    // cancel into a fake small correction. Independent same-direction,
    // common and directional repeatability checks follow.
    let odd_limit = (0.5 * radius).min(0.012);
    if radius <= HARMONIC_FLOOR || odd_radius > odd_limit {
        return Err(HarmonicFitError::Quality(format!(
            "{stage}方向相关二阶分量过大或公共分量不足：公共 sin/cos {:+.2}/{:+.2} mrad、幅值 {:.2}（启用须>{:.2}）；方向奇分量 sin/cos {:+.2}/{:+.2} mrad、幅值 {:.2}（上限 {:.2}，同时不超过12 mrad及公共幅值的一半）",
            common[0]*1000.0, common[1]*1000.0, radius*1000.0, HARMONIC_FLOOR*1000.0,
            directional[0]*1000.0, directional[1]*1000.0, odd_radius*1000.0, odd_limit*1000.0)));
    }
    Ok((common, directional))
}

fn harmonic_residual(points: &[AnglePoint], fixed: [f64; 2]) -> Result<HarmonicValidation, HarmonicFitError> {
    // Refit only DC and first order for the held-out sweep. Its second order is frozen.
    let (_, baseline_rms_rad) = angular_regression::<3>(points, [0.0; 2]).map_err(HarmonicFitError::Data)?;
    let (_, corrected_rms_rad) = angular_regression::<3>(points, fixed).map_err(HarmonicFitError::Data)?;
    if fixed == [0.0; 2] {
        if baseline_rms_rad > 0.012 {
            return Err(HarmonicFitError::Quality("机械角残差噪声过高，无法确认二阶分量可忽略".into()));
        }
    } else if corrected_rms_rad > 0.020 {
        return Err(HarmonicFitError::Quality(format!("验证仍有 {:.2} mrad 的未解释机械角 RMS", corrected_rms_rad * 1000.0)));
    } else if corrected_rms_rad > 0.90 * baseline_rms_rad {
        return Err(HarmonicFitError::Quality(format!("二阶补偿验证改善不足，机械角 RMS {:.2} → {:.2} mrad",
                           baseline_rms_rad * 1000.0, corrected_rms_rad * 1000.0)));
    }
    Ok(HarmonicValidation { baseline_rms_rad, corrected_rms_rad })
}

pub(super) fn encoder_harmonic(info: &Info, alignment: &Alignment, sweeps: [&[Sample]; 2])
    -> Result<HarmonicCalibration, HarmonicFitError>
{
    let tracks = harmonic_tracks(info, alignment, sweeps)?;
    let a = harmonic_coeff(&tracks[0]).map_err(|e| e.context("初次正向拟合"))?;
    let b = harmonic_coeff(&tracks[1]).map_err(|e| e.context("初次反向拟合"))?;
    if a[0].hypot(a[1]).max(b[0].hypot(b[1])) <= HARMONIC_FLOOR {
        for (track, direction) in tracks.iter().zip(["正向", "反向"]) {
            harmonic_residual(track, [0.0; 2]).map_err(|e| e.context(&format!("初次{direction}零补偿")))?;
        }
        return Ok(HarmonicCalibration { correction: HarmonicFit { sin2_rad: 0.0, cos2_rad: 0.0 },
            observed: [a, b], common: [0.0; 2], directional: [0.0; 2] });
    }
    let (common, directional) = common_and_directional([a, b], "初次正反扫转")?;
    harmonic_residual(&tracks[0], common).map_err(|e| e.context("冻结公共系数验证初次正向"))?;
    harmonic_residual(&tracks[1], common).map_err(|e| e.context("冻结公共系数验证初次反向"))?;
    Ok(HarmonicCalibration { correction: HarmonicFit {
        sin2_rad: common[0] as f32, cos2_rad: common[1] as f32,
    }, observed: [a, b], common, directional })
}

pub(super) fn validate_encoder_harmonic(
    info: &Info, alignment: &Alignment, repeat: [&[Sample]; 2], first: &HarmonicCalibration,
) -> Result<HarmonicValidation, HarmonicFitError> {
    let tracks = harmonic_tracks(info, alignment, repeat)?;
    let fixed = &first.correction;
    let coeff = [f64::from(fixed.sin2_rad), f64::from(fixed.cos2_rad)];
    let radius = fixed.sin2_rad.hypot(fixed.cos2_rad);
    if !radius.is_finite() || radius > f32::from(super::HARMONIC_MAX_MRAD) / 1000.0 {
        return Err(HarmonicFitError::Data("待验证的二阶补偿系数无效".into()));
    }
    let mut baseline = 0.0;
    let mut corrected = 0.0;
    let a = harmonic_coeff(&tracks[0]).map_err(|e| e.context("独立正向拟合"))?;
    let b = harmonic_coeff(&tracks[1]).map_err(|e| e.context("独立反向拟合"))?;
    if coeff != [0.0; 2] {
        let (common, directional) = common_and_directional([a, b], "独立复扫正反")?;
        agreement(first.observed[0], a, "初次对独立正向重复性")?;
        agreement(first.observed[1], b, "初次对独立反向重复性")?;
        agreement(first.common, common, "公共系数独立重复性")?;
        agreement(first.directional, directional, "方向奇分量独立重复性")?;
    }
    for ((track, observed), stage) in tracks.iter().zip([a, b]).zip(["候选对独立正向", "候选对独立反向"]) {
        if coeff == [0.0; 2] {
            if observed[0].hypot(observed[1]) > HARMONIC_FLOOR {
                return Err(HarmonicFitError::Quality(format!("{stage}检出二阶分量，不能验证零补偿")));
            }
        }
        let check = harmonic_residual(track, coeff).map_err(|e| e.context(stage))?;
        baseline += check.baseline_rms_rad.powi(2);
        corrected += check.corrected_rms_rad.powi(2);
    }
    Ok(HarmonicValidation {
        baseline_rms_rad: (baseline * 0.5).sqrt(), corrected_rms_rad: (corrected * 0.5).sqrt(),
    })
}

pub(super) fn encoder_offset_with_harmonic(
    info: &Info, alignment: &Alignment, sweeps: [&[Sample]; 2], sin2_rad: f32, cos2_rad: f32,
) -> f64 {
    let pp = f64::from(alignment.poles) * f64::from(alignment.direction);
    let centers = sweeps.map(|sweep| {
        let residuals: Vec<_> = sweep.iter().map(|s| {
            let raw = f64::from(s[0]) * TAU / info.cpr;
            let (sin, cos) = (2.0 * raw).sin_cos();
            let corrected = raw + f64::from(sin2_rad) * sin + f64::from(cos2_rad) * cos;
            f64::from(s[2]) * TAU / 65536.0 - pp * corrected
        }).collect();
        circular_mean(&residuals).0
    });
    circular_mean(&centers).0
}

#[cfg(test)]
#[path = "harmonic_fit_tests.rs"]
mod harmonic_fit_tests;

#[derive(Debug)]
pub(super) enum EncoderFitError {
    Data(String),
    Sweep(String),
}

pub(super) fn encoder(
    info: &Info,
    samples: [&[Sample]; 2],
) -> Result<Alignment, EncoderFitError> {
    let mut tracks = Vec::with_capacity(2);
    for sweep in samples {
        let raw = raw_path(sweep, info.cpr);
        let elec = unwrap(sweep.iter().map(|x| f64::from(x[2]) * TAU / 65536.0));
        let direction = if tracks.is_empty() { "正向" } else { "反向" };
        let minimum = minimum_sweep_samples(info.pole_hint);
        if raw.len() < minimum {
            return Err(EncoderFitError::Data(format!(
                "{direction}扫转只有 {} 对有效编码器样本，需要至少 {minimum} 对",
                raw.len()
            )));
        }
        let turns = (raw[raw.len() - 1] - raw[0]).abs() / TAU;
        if turns < 0.91 {
            return Err(EncoderFitError::Sweep(format!(
                "{direction}扫转覆盖 {turns:.2} 圈，至少需要 0.91 圈"
            )));
        }
        let (slope, _, _) = line(&raw, &elec)
            .ok_or_else(|| EncoderFitError::Data("极对数拟合无效".into()))?;
        tracks.push((slope, raw, elec));
    }
    let slope = tracks[0].0;
    let rounded = slope.round();
    if !(2.0..=30.0).contains(&rounded.abs())
        || (slope - rounded).abs() > 0.22
        || (tracks[1].0 - rounded).abs() > 0.22
    {
        return Err(EncoderFitError::Data(format!(
            "极对数拟合正反不一致（{slope:.3} / {:.3}，板卡参考 {}）",
            tracks[1].0, info.pole_hint
        )));
    }
    let residuals: Vec<Vec<f64>> = tracks
        .iter()
        .map(|(_, raw, elec)| {
            raw.iter()
                .zip(elec)
                .map(|(r, e)| wrap(e - rounded * r))
                .collect()
        })
        .collect();
    let (a, ca) = circular_mean(&residuals[0]);
    let (b, cb) = circular_mean(&residuals[1]);
    let (offset, _) = circular_mean(&[a, b]);
    let mut joint: Vec<_> = residuals
        .iter()
        .flatten()
        .map(|r| wrap(r - offset).abs())
        .collect();
    joint.sort_by(f64::total_cmp);
    let p95 = joint[joint.len() * 95 / 100];
    if ca.min(cb) < 0.86 || wrap(a - b).abs() > 1.15 || p95 > 1.05 {
        return Err(EncoderFitError::Sweep(format!(
            "电角度残差过大，P95 {p95:.3} rad，正反偏差 {:.3} rad",
            wrap(a - b).abs()
        )));
    }
    let aux = if info.dual {
        let n1 = f64::from(info.teeth[0]);
        let n2 = f64::from(info.teeth[1]);
        let mut bins = [0u16; 128];
        for s in samples.into_iter().flatten() {
            let r = (n1 * f64::from(s[0]) + n2 * info.aux_dir * f64::from(s[1])) / info.cpr;
            let bin = (r.rem_euclid(1.0) * 128.0) as usize % 128;
            bins[bin] = bins[bin].saturating_add(1);
        }
        let mut best = (0, 0);
        let mut empty = 0;
        for i in 0..256 {
            empty = if bins[i % 128] < 2 { empty + 1 } else { 0 };
            if empty > best.0 {
                best = (empty, i);
            }
        }
        let width = (128.0 - f64::from(best.0)) / 256.0;
        if best.0 >= 128 || width > info.aux_tol {
            return Err(EncoderFitError::Sweep(format!(
                "双编码器游标残差 {:.3} 圈号，超出 {:.3} 限制",
                width, info.aux_tol
            )));
        }
        let center = ((best.1 + 1) % 128) as f64 / 128.0 + width;
        Some(
            ((center - (center + 0.5).floor()) * 256.0)
                .round()
                .clamp(-128.0, 127.0) as i8,
        )
    } else {
        None
    };
    Ok(Alignment {
        poles: rounded.abs() as u8,
        direction: rounded.signum() as i8,
        offset,
        p95,
        aux,
    })
}

pub(super) fn resistance(samples: &[Sample]) -> Result<f64, String> {
    let mut i = Vec::new();
    let mut v = Vec::new();
    for step in 0..4 {
        let window: Vec<_> = samples
            .iter()
            .filter(|s| {
                let ms = u32::from(s[2]) / 20;
                (step * 200 + 85..step * 200 + 190).contains(&ms)
            })
            .collect();
        if window.len() < 50 {
            return Err("稳态电阻采样不完整".into());
        }
        i.push(window.iter().map(|s| signed(s[0])).sum::<f64>() / window.len() as f64);
        v.push(window.iter().map(|s| signed(s[1])).sum::<f64>() / window.len() as f64);
    }
    let (r, _, rms) = line(&i, &v).ok_or("电阻拟合无效")?;
    let span = i.iter().copied().fold(f64::NEG_INFINITY, f64::max)
        - i.iter().copied().fold(f64::INFINITY, f64::min);
    if span < 0.08 || rms > 0.18 || !(0.03..=40.0).contains(&r) {
        return Err(format!(
            "相电阻拟合不可靠（{r:.3} Ω，电流跨度 {span:.3} A，残差 {rms:.3} V）"
        ));
    }
    Ok(r)
}

fn inductance_window(
    samples: &[Sample],
    r: f64,
    period: usize,
    lo: usize,
    hi: usize,
) -> Option<f64> {
    let mut i_sum = vec![0.0; period];
    let mut v_sum = vec![0.0; period];
    let mut count = vec![0; period];
    for s in samples {
        let tick = usize::from(s[2]);
        if !(lo..hi).contains(&tick) {
            continue;
        }
        let k = tick % period;
        i_sum[k] += signed(s[0]);
        v_sum[k] += signed(s[1]);
        count[k] += 1;
    }
    if count.iter().any(|n| *n < 8) {
        return None;
    }
    let i: Vec<_> = i_sum
        .iter()
        .zip(&count)
        .map(|(x, n)| x / f64::from(*n))
        .collect();
    let v: Vec<_> = v_sum
        .iter()
        .zip(&count)
        .map(|(x, n)| x / f64::from(*n))
        .collect();
    // Use the amplitude of the fundamental. Differentiating individual ADC
    // samples magnifies switching noise, and a fixed sample delay changes phase
    // but not the magnitude of the impedance.
    let harmonic = |data: &[f64]| {
        let (real, imag) = data
            .iter()
            .enumerate()
            .fold((0.0, 0.0), |(re, im), (k, x)| {
                let angle = TAU * k as f64 / period as f64;
                (re + x * angle.cos(), im + x * angle.sin())
            });
        2.0 * real.hypot(imag) / period as f64
    };
    let current = harmonic(&i);
    let voltage = harmonic(&v);
    if current < 0.035 || voltage < 0.1 {
        return None;
    }
    let impedance = voltage / current;
    let reactance_squared = impedance.powi(2) - r.powi(2);
    if reactance_squared <= 0.0 {
        return None;
    }
    let omega = 2.0 * (std::f64::consts::PI / period as f64).tan() / 0.00005;
    Some(reactance_squared.sqrt() / omega)
}

pub(super) fn inductance(samples: &[Sample], r: f64) -> Result<f64, String> {
    let a = inductance_window(samples, r, 16, 130, 586).ok_or("短周期电感响应信噪比不足")?;
    let b = inductance_window(samples, r, 28, 655, 1190).ok_or("长周期电感响应信噪比不足")?;
    let result = (a + b) * 0.5;
    if (a - b).abs() > result * 0.40 || !(0.000005..=0.1).contains(&result) {
        return Err(format!(
            "两组脉冲的电感结果不一致（{:.3} / {:.3} mH）",
            a * 1e3,
            b * 1e3
        ));
    }
    Ok(result)
}

pub(super) fn current_score(samples: &[Sample]) -> Option<f64> {
    if samples.len() < 700 {
        return None;
    }
    let target = signed(samples.last()?[2]);
    if target.abs() < 0.12 {
        return None;
    }
    let a: Vec<_> = samples
        .chunks_exact(20)
        .map(|w| w.iter().map(|s| signed(s[0])).sum::<f64>() / (20.0 * target))
        .collect();
    let step = a
        .iter()
        .zip(samples.chunks_exact(20))
        .position(|(_, s)| signed(s[19][2]).abs() >= target.abs() * 0.9)?;
    let a = &a[step..];
    if a.len() < 24 {
        return None;
    }
    let tail = &a[a.len() - 14..];
    let steady = mean(tail);
    let oscillation =
        (tail.iter().map(|x| (x - steady).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
    let peak = a.iter().copied().fold(0.0, f64::max);
    if !(0.82..=1.18).contains(&steady) || peak > 1.42 || oscillation > 0.19 {
        return None;
    }
    Some(
        a.iter().take(20).map(|x| (1.0 - x).abs()).sum::<f64>()
            + 4.0 * oscillation
            + 6.0 * (peak - 1.0).max(0.0),
    )
}

/**
 * @brief 位置往返的基础评分：末段均值、同向峰值与末段标准差。越小越好。
 */
pub(super) fn position_score(samples: &[Sample], goal: i16) -> Result<f64, String> {
    if samples.len() < 60 {
        return Err(format!("样本 {} 点，至少需要 60 点", samples.len()));
    }
    let sig: Vec<_> = samples
        .iter()
        .map(|x| (x[0] as i16) as f64 / f64::from(goal))
        .collect();
    let tail = &sig[sig.len() * 75 / 100..];
    let steady = mean(tail);
    let peak = sig.iter().copied().fold(0.0, f64::max);
    let ripple =
        (tail.iter().map(|x| (x - steady).powi(2)).sum::<f64>() / tail.len() as f64).sqrt();
    // Position has an absolute endpoint tolerance, including 20 mrad steps.
    let tolerance = POSITION_MAX_ERROR_MRAD / f64::from(goal).abs();
    let unit = "mrad";
    let target = f64::from(goal).abs();
    let mut rejected = Vec::new();
    if (steady - 1.0).abs() > tolerance + 1e-12 {
        rejected.push(format!(
            "末段同向均值 {:.1} {unit}（要求 {:.1}～{:.1}）",
            steady * target, (1.0 - tolerance) * target, (1.0 + tolerance) * target
        ));
    }
    if peak > 1.50 {
        rejected.push(format!("同向峰值 {:.1} {unit}（上限 {:.1}）", peak * target, 1.50 * target));
    }
    if ripple > 0.23 {
        rejected.push(format!("末段标准差 {:.1} {unit}（上限 {:.1}）", ripple * target, 0.23 * target));
    }
    if !rejected.is_empty() {
        return Err(rejected.join("，"));
    }
    let peak_i = samples
        .iter()
        .map(|s| signed(s[2]).abs())
        .fold(0.0, f64::max);
    Ok(
        sig.iter().map(|x| (1.0 - x).abs()).sum::<f64>() / sig.len() as f64
            + (steady - 1.0).abs()
            + 2.0 * ripple
            + 2.0 * (peak - 1.0).max(0.0)
            + 0.05 * peak_i,
    )
}

#[derive(Clone, Copy, Debug)]
pub(super) struct VelocityLimits {
    pub feedback_sd: f64, pub feedback_peak: f64,
    pub displacement_sd: f64, pub displacement_peak: f64,
}

/// Fixed ATN2 engineering tolerances, in mrad/s. Absolute allowances are motor-
/// axis tolerances divided by gear, not an estimate of sensor noise. The
/// position-loop acceptance policy is separate.
/// JM uses a fixed 1.9x instantaneous feedback peak allowance; no samples are
/// discarded, and its independent SD/displacement/stall gates are unchanged.
pub(super) fn velocity_limits(info: &Info, goal: i16) -> Result<VelocityLimits, String> {
    if goal == 0 || !info.gear.is_finite() || info.gear <= 0.0 { return Err("速度验收目标或减速比无效".into()); }
    let target = f64::from(goal).abs();
    let feedback_peak_ratio = if info.board == 1 { 1.90 } else { 1.80 };
    Ok(VelocityLimits {
        feedback_sd: (0.35 * target).max(150.0 / info.gear),
        feedback_peak: feedback_peak_ratio * target + 150.0 / info.gear,
        displacement_sd: (0.30 * target).max(120.0 / info.gear),
        displacement_peak: 1.50 * target + 100.0 / info.gear,
    })
}

pub(super) fn velocity_policy_report(info: &Info, goal: i16) -> Result<String, String> {
    let l = velocity_limits(info, goal)?;
    let target = f64::from(goal).abs();
    Ok(format!("目标 {target:.0} mrad/s：同向均值 {:.1}～{:.1}；反馈 SD≤{:.1}、绝对峰值≤{:.1}；20 ms 位移差分 SD≤{:.1}、绝对峰值≤{:.1} mrad/s",
        0.8 * target, 1.2 * target, l.feedback_sd, l.feedback_peak, l.displacement_sd, l.displacement_peak))
}

#[derive(Clone, Copy)]
struct VelocityStats { mean: f64, sd: f64, peak: f64 }

fn velocity_stats(samples: &[Sample], tail: bool) -> Result<VelocityStats, String> {
    if samples.len() < 60 { return Err(format!("速度验收样本 {} 点，至少需要60点", samples.len())); }
    let steady = if tail { &samples[samples.len() * 3 / 4..] } else { samples };
    let mean = steady.iter().map(|s| f64::from(s[1] as i16)).sum::<f64>() / steady.len() as f64;
    let sd = (steady.iter().map(|s| (f64::from(s[1] as i16) - mean).powi(2)).sum::<f64>() / steady.len() as f64).sqrt();
    let peak = samples.iter().map(|s| f64::from(s[1] as i16).abs()).fold(0.0, f64::max);
    Ok(VelocityStats { mean, sd, peak })
}

fn engineering_velocity_score(samples: &[Sample], goal: i16, sd_limit: f64, peak_limit: f64, tail: bool) -> Result<f64, String> {
    let stats = velocity_stats(samples, tail)?;
    let target = f64::from(goal).abs();
    let same_direction_mean = stats.mean * f64::from(goal.signum());
    let mut errors = Vec::new();
    if (same_direction_mean / target - 1.0).abs() > 0.20 + 1e-12 {
        errors.push(format!("同向均值 {same_direction_mean:.1}（要求 {:.1}～{:.1}）", 0.8 * target, 1.2 * target));
    }
    if stats.sd > sd_limit + 1e-9 { errors.push(format!("标准差 {:.1}（上限 {sd_limit:.1}）", stats.sd)); }
    if stats.peak > peak_limit + 1e-9 { errors.push(format!("绝对峰值 {:.1}（含反向尖峰，上限 {peak_limit:.1}）", stats.peak)); }
    if !errors.is_empty() { return Err(format!("{} mrad/s", errors.join("，"))); }
    Ok((same_direction_mean / target - 1.0).abs() + 2.0 * stats.sd / target
        + 2.0 * (stats.peak / target - 1.0).max(0.0))
}

/// Continuous search cost cannot substitute for either independent hard gate.
pub(super) fn velocity_search_cost(info: &Info, samples: &[Sample], goal: i16) -> f64 {
    let (Ok(stats), Ok(limits)) = (velocity_stats(samples, true), velocity_limits(info, goal)) else { return f64::INFINITY; };
    let target = f64::from(goal).abs();
    let error = (stats.mean / f64::from(goal) - 1.0).abs();
    error + 2.0 * stats.sd / target + 2.0 * (stats.peak / target - 1.0).max(0.0)
        + 4.0 * (error - 0.20).max(0.0) + 4.0 * (stats.sd - limits.feedback_sd).max(0.0) / target
        + 4.0 * (stats.peak - limits.feedback_peak).max(0.0) / target
}

fn displacement_samples(samples: &[Sample]) -> Vec<Sample> {
    let path: Vec<f64> = samples.iter().map(|s| signed(s[0])).collect();
    span_rates(&path).zip(&samples[2..]).map(|(rate, mid)| {
        [0, (rate * 1000.0).round().clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16 as u16, mid[2]]
    }).collect()
}

pub(super) fn velocity_trial_score(info: &Info, samples: &[Sample], goal: i16) -> Result<f64, String> {
    let limits = velocity_limits(info, goal)?;
    let feedback = engineering_velocity_score(samples, goal, limits.feedback_sd, limits.feedback_peak, true)?;
    let position = engineering_velocity_score(&displacement_samples(samples), goal,
        limits.displacement_sd, limits.displacement_peak, true)
        .map_err(|e| format!("20 ms 位移差分未通过：{e}"))?;
    Ok(feedback + position)
}

pub(super) fn velocity_trial_report(info: &Info, samples: &[Sample], goal: i16) -> Result<String, String> {
    let feedback = velocity_stats(samples, true)?;
    let position = velocity_stats(&displacement_samples(samples), true)?;
    Ok(format!("{goal:+} mrad/s 实测：反馈均值{:+.1}/SD{:.1}/峰值{:.1}；20 ms 位移均值{:+.1}/SD{:.1}/峰值{:.1}。{}",
        feedback.mean, feedback.sd, feedback.peak, position.mean, position.sd, position.peak, velocity_policy_report(info, goal)?))
}

fn absolute_motion_peak(samples: &[Sample], goal: i16, position: bool) -> Result<(), String> {
    let peak = samples.iter().map(|s| f64::from(s[usize::from(!position)] as i16).abs()).fold(0.0, f64::max);
    let limit = 1.50 * f64::from(goal).abs();
    if peak > limit {
        return Err(format!("绝对峰值 {peak:.1}（含反向尖峰，上限 {limit:.1}）"));
    }
    Ok(())
}

const POSITION_PREFERRED_MRAD: f64 = 2.0;
const POSITION_MAX_ERROR_MRAD: f64 = 10.0;

#[derive(Default)]
struct PositionMotion {
    t90_ms: Option<usize>,
    longest_gap_ms: usize,
    reversals: usize,
    backtrack: i32,
}

fn position_motion(samples: &[Sample], goal: i16) -> PositionMotion {
    // Capture starts one 5 ms interval after the command. Work in the requested
    // direction and ignore one-count chatter. On small steps the allowed hold
    // band can be entered without ever crossing 90%; do not count that as a stall.
    let target = i32::from(goal).abs();
    let mut result = PositionMotion::default();
    let (mut best, mut mark, mut mark_ms) = (0, 0, 0);
    let mut reversing = false;
    for (index, sample) in samples.iter().enumerate() {
        let x = i32::from(sample[0] as i16) * i32::from(goal.signum());
        let ms = (index + 1) * 5;
        if 10 * best < 9 * target && target - best > POSITION_MAX_ERROR_MRAD as i32 {
            result.longest_gap_ms = result.longest_gap_ms.max(ms - mark_ms);
            if x >= mark + 2 {
                mark = x;
                mark_ms = ms;
            }
        }
        best = best.max(x);
        if 10 * best >= 9 * target && result.t90_ms.is_none() { result.t90_ms = Some(ms); }
        let retreat = best - x;
        result.backtrack = result.backtrack.max(retreat);
        if retreat >= 4 && !reversing {
            result.reversals += 1;
            reversing = true;
        } else if retreat <= 1 {
            reversing = false;
        }
    }
    result
}

pub(super) fn position_trial_score(samples: &[Sample], goal: i16) -> Result<f64, String> {
    score_position(samples, goal, false)
}

// Intermediate travel to zero is not a requested hold point. A single
// settling correction is allowed only inside the absolute tolerance.
// Never bypass the velocity, current, progress, reversal or peak checks.
pub(super) fn position_transit(samples: &[Sample], goal: i16) -> Result<(), String> {
    score_position(samples, goal, true).map(|_| ())
}

fn score_position(samples: &[Sample], goal: i16, transit: bool) -> Result<f64, String> {
    absolute_motion_peak(samples, goal, true)?;
    let stats = position_tail_stats(samples, goal)?;
    let motion = position_motion(samples, goal);
    let mut rejected = Vec::new();
    if stats.oscillating() {
        rejected.push(format!("位置保持振荡，{}", stats.hold_report()));
    }
    if motion.longest_gap_ms > 250 {
        rejected.push(format!("到位前连续 {} ms 未推进 2 mrad（上限 250 ms）", motion.longest_gap_ms));
    }
    if motion.reversals >= 2 || motion.backtrack > 6 {
        rejected.push(format!("明显回退 {} 次，最大 {} mrad（最多 1 次且≤6 mrad）", motion.reversals, motion.backtrack));
    }
    if stats.error.abs() > POSITION_MAX_ERROR_MRAD {
        rejected.push(format!("末段平均残差 {:+.2} mrad（绝对值上限 {POSITION_MAX_ERROR_MRAD:.2}）", stats.error));
    }
    if transit {
        let tail = &samples[samples.len()-90..];
        let mut low = i32::MAX;
        let mut high = i32::MIN;
        let mut dir = 0;
        for row in tail {
            let x = i32::from(row[0] as i16) - i32::from(goal);
            if x.abs() > POSITION_MAX_ERROR_MRAD as i32 {
                rejected.push(format!("回零途中过渡段误差 {x} mrad 超限"));
                break;
            }
            low = low.min(x);
            high = high.max(x);
            if high-low > 3 {
                if dir == 0 { dir = if x == high { 1 } else { -1 }; }
                if (dir > 0 && high-x > 2) || (dir < 0 && x-low > 2) {
                    rejected.push("回零途中保持段出现往返摆动".into());
                    break;
                }
            }
        }
        if stats.range > POSITION_MAX_ERROR_MRAD {
            rejected.push(format!("回零过渡段位置范围 {:.1} mrad 超限",stats.range));
        }
    } else if stats.range > 3.0 {
        rejected.push(format!("末段位置范围 {:.1} mrad（上限 3.0）", stats.range));
    }
    if !rejected.is_empty() {
        return Err(format!("电机端折算位置，目标 {goal:+} mrad：{}", rejected.join("，")));
    }
    // Keep a continuous penalty beyond the preferred accuracy, so one extra
    // encoder count in the hold window cannot abruptly reject a stable trial.
    let excess = (stats.error.abs() - POSITION_PREFERRED_MRAD).max(0.0);
    let smoothness = 0.05 * motion.longest_gap_ms as f64 / 250.0
        + 0.05 * motion.backtrack as f64 / 6.0
        + 0.05 * motion.t90_ms.unwrap_or(samples.len() * 5) as f64 / 1800.0;
    Ok(position_score(samples, goal)? + 0.10 * excess + smoothness)
}

/// Grade accuracy only after the motion and holding checks have passed.
pub(super) fn position_accuracy(samples: &[Sample], goal: i16) -> Result<bool, String> {
    position_trial_score(samples, goal)?;
    Ok(position_tail_stats(samples, goal)?.error.abs() <= POSITION_PREFERRED_MRAD)
}

struct PositionTailStats {
    error: f64,
    range: f64,
    velocity_sd: f64,
    iq_sd: f64,
    crossings: usize,
}

impl PositionTailStats {
    fn hold_report(&self) -> String {
        format!("保持段速度 SD {:.1} mrad/s，Iq SD {:.1} mA，跨过 ±50 mrad/s 换向 {} 次",
            self.velocity_sd, self.iq_sd, self.crossings)
    }

    fn oscillating(&self) -> bool {
        // Reject sustained bidirectional motion with alternating effort even
        // when position quantization hides it. DC holding current is allowed.
        self.crossings >= 8 && self.velocity_sd >= 50.0 && self.iq_sd >= 150.0
    }
}

pub(super) fn check_position_hold(samples: &[Sample], goal: i16) -> Result<(), String> {
    let stats = position_tail_stats(samples, goal)?;
    if stats.oscillating() {
        return Err(format!("位置保持振荡，目标 {goal:+} mrad，{}。淘汰该组参数", stats.hold_report()));
    }
    Ok(())
}

fn position_tail_stats(samples: &[Sample], goal: i16) -> Result<PositionTailStats, String> {
    // POSITION runs for 1.8 s and samples every 5 ms, ending before the 360th
    // sample. Require the full trial; a truncated capture cannot prove holding.
    if samples.len() < 359 || goal == 0 {
        return Err(format!("位置验证需要非零目标及完整 1.8 s 试验（至少 359 点），收到目标 {goal}、{} 点", samples.len()));
    }
    // Last 90 samples cover the final approximately 450 ms. These are already
    // quantized to 1 mrad; the gates are not a claim of sub-mrad shaft accuracy.
    let tail = &samples[samples.len() - 90..];
    let values = || tail.iter().map(|s| f64::from(s[0] as i16));
    let error = values().sum::<f64>() / tail.len() as f64 - f64::from(goal);
    let range = values().fold(f64::NEG_INFINITY, f64::max) - values().fold(f64::INFINITY, f64::min);
    let sd = |channel: usize| {
        let values = || tail.iter().map(|s| f64::from(s[channel] as i16));
        let avg = values().sum::<f64>() / tail.len() as f64;
        (values().map(|x| (x - avg).powi(2)).sum::<f64>() / tail.len() as f64).sqrt()
    };
    let mut direction = 0;
    let mut crossings = 0;
    for s in tail {
        let speed = i32::from(s[1] as i16);
        if speed.abs() <= 50 { continue; }
        if direction != 0 && direction != speed.signum() { crossings += 1; }
        direction = speed.signum();
    }
    Ok(PositionTailStats { error, range, velocity_sd: sd(1), iq_sd: sd(2), crossings })
}

pub(super) fn position_trial_report(samples: &[Sample], goal: i16) -> Result<String, String> {
    let stats = position_tail_stats(samples, goal)?;
    let motion = position_motion(samples, goal);
    let t90 = motion.t90_ms.map_or_else(|| "未达到".to_owned(), |ms| format!("{ms} ms"));
    let grade = match position_accuracy(samples, goal) {
        Ok(true) => "达到优选精度",
        Ok(false) => "稳定可用，未达优选精度",
        Err(_) => "未通过",
    };
    Ok(format!("电机端折算位置 {goal:+} mrad：末约450 ms平均残差 {:+.2} mrad（绝对值上限 {POSITION_MAX_ERROR_MRAD:.2}，优选≤{POSITION_PREFERRED_MRAD:.2}），位置范围 {:.1} mrad（≤3.0）；到达90% {t90}，到位前最长2 mrad推进间隔 {} ms，明显回退 {} 次，最大回退 {} mrad；{}；采样分辨率1 mrad，{grade}", stats.error, stats.range, motion.longest_gap_ms, motion.reversals, motion.backtrack, stats.hold_report()))
}

/// Input is the concatenation of steady portions, with the first 128 samples
/// removed separately from each scan. Raw angle, not elapsed time, defines bins.
pub(super) fn velocity_angle_coverage(info: &Info, samples: &[Sample]) -> [bool; POINTS] {
    let mut covered = [false; POINTS];
    for s in samples {
        let bin = (f64::from(s[0]) * POINTS as f64 / info.cpr) as usize % POINTS;
        covered[bin] = true;
    }
    covered
}

pub(super) fn velocity_scan_score(
    info: &Info, data: [&[Sample]; 2], goal: i16,
) -> Result<f64, String> {
    let limits = velocity_limits(info, goal)?;
    velocity_scan_component_score(info, data, goal, limits.feedback_sd, limits.feedback_peak)
}

fn velocity_scan_component_score(
    info: &Info, data: [&[Sample]; 2], goal: i16, sd_limit: f64, peak_limit: f64,
) -> Result<f64, String> {
    if goal <= 0 || data.iter().any(|d| d.len() < POINTS) {
        return Err("全角速度验证的目标或稳态样本不足".into());
    }
    let coverage = data.map(|d| velocity_angle_coverage(info, d));
    let common = coverage[0].iter().zip(coverage[1]).filter(|(a, b)| **a && *b).count();
    if common < POINTS * 7 / 8 {
        return Err(format!("全角速度验证共同覆盖 {common}/{POINTS}，至少需要 {}", POINTS * 7 / 8));
    }
    let mut score = 0.0;
    let mut rejected = Vec::new();
    for (samples, sign, direction) in [(data[0], 1.0, "正向"), (data[1], -1.0, "反向")] {
        let target = f64::from(goal) * sign;
        let values: Vec<_> = samples.iter().map(|s| f64::from(s[1] as i16) / target).collect();
        match engineering_velocity_score(samples, if sign > 0.0 { goal } else { -goal }, sd_limit, peak_limit, false) {
            Ok(value) => score += value,
            Err(reason) => rejected.push(format!("{direction}全角{reason}")),
        }
        let mut sums = [0.0; 8];
        let mut counts = [0_usize; 8];
        for (s, value) in samples.iter().zip(&values) {
            let bin = (f64::from(s[0]) * 8.0 / info.cpr) as usize % 8;
            sums[bin] += value;
            counts[bin] += 1;
        }
        for bin in 0..8 {
            if counts[bin] == 0 || (sums[bin] / counts[bin] as f64 - 1.0).abs() > 0.20 {
                rejected.push(format!("{direction}机械角区 {}/8 未达到 ±20% 跟踪要求", bin + 1));
            }
        }
    }
    if rejected.is_empty() { Ok(score) } else { Err(rejected.join("；")) }
}

fn steady_samples(data: &[Sample], velocity: i16) -> Result<&[Sample], String> {
    let at = data.get(128..).filter(|at| !at.is_empty()).ok_or("低速扫描样本不足")?;
    if velocity == 0 {
        return Err("低速扫描目标速度为 0".into());
    }
    let average = at.iter().map(|x| signed(x[1])).sum::<f64>() / at.len() as f64;
    let target = f64::from(velocity) * 0.001;
    let stalled = at.iter().filter(|x| signed(x[1]) / target < 0.28).count();
    let mean_failed = (average / target - 1.0).abs() > 0.20;
    let allowed_stalled = at.len() / 16;
    if mean_failed || stalled > allowed_stalled {
        let reason = match (mean_failed, stalled > allowed_stalled) {
            (true, true) => "均值不合格且欠速比例超限",
            (true, false) => "均值不合格",
            _ => "欠速比例超限",
        };
        let magnitude = f64::from(velocity).abs();
        return Err(format!(
            "低速扫描未稳定（{reason}），目标 {velocity:+} mrad/s，同向均值 {:.1} mrad/s（要求 {:.1}～{:.1}）；欠速判据：同向速度低于 {:.2} mrad/s（目标的28%，含反向）；欠速样本 {stalled}/{}（{:.2}%），允许最多 {allowed_stalled}/{}（{:.2}%，floor(N/16)）",
            average * target.signum() * 1000.0, magnitude * 0.8, magnitude * 1.2,
            magnitude * 0.28, at.len(), stalled as f64 * 100.0 / at.len() as f64,
            at.len(), allowed_stalled as f64 * 100.0 / at.len() as f64,
        ));
    }
    Ok(at)
}

pub(super) fn cogging(
    info: &Info,
    data: [&[Sample]; 2],
    goal: i16,
) -> Result<[i16; POINTS], String> {
    let mut values = [[0.0; POINTS]; 2];
    let mut repeats = [[0; POINTS]; 2];
    for (n, run) in data.iter().enumerate() {
        let run = steady_samples(run, if n == 0 { goal } else { -goal })?;
        let path = raw_path(&run, info.cpr);
        if (path[path.len() - 1] - path[0]).abs() < 2.0 * TAU {
            return Err("齿槽扫描未覆盖至少两整圈".into());
        }
        for s in run {
            let k = ((f64::from(s[0]) / info.cpr) * POINTS as f64) as usize % POINTS;
            values[n][k] += signed(s[2]);
            repeats[n][k] += 1;
        }
    }
    let mut both = [0.0; POINTS];
    let mut covered = [false; POINTS];
    for i in 0..POINTS {
        if repeats[0][i] > 0 && repeats[1][i] > 0 {
            both[i] = 0.5
                * (values[0][i] / f64::from(repeats[0][i])
                    + values[1][i] / f64::from(repeats[1][i]));
            covered[i] = true;
        }
    }
    if covered.iter().filter(|x| **x).count() < POINTS * 7 / 8 {
        return Err("双向扫描的共同角度覆盖率不足".into());
    }
    for i in 0..POINTS {
        if covered[i] {
            continue;
        }
        let past = (1..=8).find(|j| covered[(i + POINTS - j) % POINTS]);
        let next = (1..=8).find(|j| covered[(i + j) % POINTS]);
        let (p, n) = past.zip(next).ok_or("补偿表存在连续无效区间")?;
        both[i] = (both[(i + POINTS - p) % POINTS] * n as f64 + both[(i + n) % POINTS] * p as f64)
            / (p + n) as f64;
    }
    let dc = mean(&both);
    Ok(std::array::from_fn(|i| {
        let filtered =
            0.25 * both[(i + POINTS - 1) % POINTS] + 0.5 * both[i] + 0.25 * both[(i + 1) % POINTS];
        (850.0 * (filtered - dc)).round().clamp(-400.0, 400.0) as i16
    }))
}

/// Fit the exact periodic linear-interpolation basis used by firmware. Each
/// segment retains its own startup and travel checks; gaps between trials are
/// never interpreted as measured rotation. Legacy fitting remains separate.
pub(super) fn cogging_interpolated(
    info: &Info, segments: [&[Vec<Sample>]; 2], goal: i16,
) -> Result<[i16; POINTS], String> {
    if goal <= 0 || !info.cpr.is_finite() || info.cpr <= 0.0 {
        return Err("齿槽插值拟合的目标或编码器分辨率无效".into());
    }
    let a = collect_cogging_segments(info, segments[0], goal)?;
    let b = collect_cogging_segments(info, segments[1], -goal)?;
    for (n, scan) in [&a, &b].iter().enumerate() {
        if scan.travel < 2.0 * TAU {
            return Err(format!("方向{}有效分段行程 {:.3} 圈，至少需要两整圈（不计段间移动）", n + 1, scan.travel / TAU));
        }
    }
    if a.direction == b.direction {
        return Err("齿槽正反扫描的原始角度方向相同".into());
    }
    let common = a.coverage.iter().zip(b.coverage).filter(|(a, b)| **a && *b).count();
    if common < POINTS * 7 / 8 {
        return Err(format!("双向插值拟合共同角度覆盖 {common}/{POINTS}，至少需要 {}", POINTS * 7 / 8));
    }
    let a = fit_periodic_nodes(info, &a.samples)?;
    let b = fit_periodic_nodes(info, &b.samples)?;
    let common: [f64; POINTS] = std::array::from_fn(|i| 0.5 * (a[i] + b[i]));
    let dc = mean(&common);
    Ok(std::array::from_fn(|i| (850.0 * (common[i] - dc)).round().clamp(-400.0, 400.0) as i16))
}

struct CoggingScan {
    samples: Vec<Sample>, coverage: [bool; POINTS], travel: f64, direction: f64,
}

fn collect_cogging_segments(info: &Info, segments: &[Vec<Sample>], goal: i16) -> Result<CoggingScan, String> {
    if goal == 0 || !info.cpr.is_finite() || info.cpr <= 0.0 {
        return Err("分段扫描目标或编码器分辨率无效".into());
    }
    let mut scan = CoggingScan { samples: Vec::new(), coverage: [false; POINTS], travel: 0.0, direction: 0.0 };
    for (index, segment) in segments.iter().enumerate() {
        let steady = steady_samples(segment, goal).map_err(|e| format!("{goal:+} mrad/s第{}段：{e}", index + 1))?;
        if steady.len() < 60 || steady.iter().any(|s| f64::from(s[0]) >= info.cpr) {
            return Err("齿槽插值拟合的分段样本不足或原始角度无效".into());
        }
        let path = raw_path(&steady, info.cpr);
        let delta = path[path.len() - 1] - path[0];
        if scan.direction == 0.0 { scan.direction = delta.signum(); }
        if delta.abs() < 0.1 || delta.signum() != scan.direction
            || path.windows(2).any(|p| (p[1] - p[0]).abs() > 0.075) {
            return Err("齿槽分段原始角度存在停滞、方向变化或不连续跳变".into());
        }
        scan.travel += delta.abs();
        for s in steady { scan.coverage[(f64::from(s[0]) * POINTS as f64 / info.cpr) as usize] = true; }
        scan.samples.extend_from_slice(steady);
    }
    Ok(scan)
}

pub(super) fn velocity_scan_progress(info: &Info, segments: &[Vec<Sample>], goal: i16) -> Result<(f64, usize), String> {
    let scan = collect_cogging_segments(info, segments, goal)?;
    Ok((scan.travel / TAU, scan.coverage.into_iter().filter(|v| *v).count()))
}

pub(super) fn velocity_segments_score(
    info: &Info, segments: [&[Vec<Sample>]; 2], goal: i16,
) -> Result<f64, String> {
    if goal <= 0 { return Err("全角速度验证目标无效".into()); }
    let a = collect_cogging_segments(info, segments[0], goal)?;
    let b = collect_cogging_segments(info, segments[1], -goal)?;
    if a.travel < TAU || b.travel < TAU {
        return Err("全角速度验证每方向有效段内净行程须至少一整圈，段间移动不计入".into());
    }
    if a.direction == b.direction {
        return Err("全角速度验证的正反原始角度方向相同".into());
    }
    let feedback = velocity_scan_score(info, [&a.samples, &b.samples], goal)?;
    let limits = velocity_limits(info, goal)?;
    let raw_a = raw_displacement_segments(info, segments[0], goal, a.direction)?;
    let raw_b = raw_displacement_segments(info, segments[1], -goal, b.direction)?;
    let displacement = velocity_scan_component_score(info, [&raw_a, &raw_b], goal,
        limits.displacement_sd, limits.displacement_peak)
        .map_err(|e| format!("全角20 ms原始角位移差分未通过：{e}"))?;
    Ok(feedback + displacement)
}

fn raw_displacement_segments(info: &Info, segments: &[Vec<Sample>], goal: i16, raw_direction: f64) -> Result<Vec<Sample>, String> {
    let scale = f64::from(goal.signum()) / raw_direction * 1000.0 / info.gear;
    let mut derived = Vec::new();
    for segment in segments {
        let steady = steady_samples(segment, goal)?;
        let path = raw_path(&steady, info.cpr);
        // Each window stays within its capture. Paused movement and a new
        // segment's starting angle never contribute to a derivative sample.
        for (rate, mid) in span_rates(&path).zip(&steady[2..]) {
            let speed = (rate * scale).round().clamp(f64::from(i16::MIN), f64::from(i16::MAX)) as i16;
            derived.push([mid[0], speed as u16, mid[2]]);
        }
    }
    Ok(derived)
}

pub(super) fn velocity_segments_report(info: &Info, segments: [&[Vec<Sample>]; 2], goal: i16) -> Result<String, String> {
    let mut reports = Vec::new();
    for (runs, signed_goal) in [(segments[0], goal), (segments[1], -goal)] {
        let scan = collect_cogging_segments(info, runs, signed_goal)?;
        let feedback = velocity_stats(&scan.samples, false)?;
        let raw = velocity_stats(&raw_displacement_segments(info, runs, signed_goal, scan.direction)?, false)?;
        reports.push(format!("全角{signed_goal:+} mrad/s：行程{:.3}圈，覆盖{}/{POINTS}；反馈均值{:+.1}/SD{:.1}/峰值{:.1}；20 ms原始角位移均值{:+.1}/SD{:.1}/峰值{:.1}",
            scan.travel / TAU, scan.coverage.into_iter().filter(|v| *v).count(),
            feedback.mean, feedback.sd, feedback.peak, raw.mean, raw.sd, raw.peak));
    }
    Ok(format!("{}。{}", reports.join("；"), velocity_policy_report(info, goal)?))
}

pub(super) fn cogging_scan_progress(info: &Info, segments: &[Vec<Sample>], goal: i16) -> Result<(f64, usize, bool), String> {
    let scan = collect_cogging_segments(info, segments, goal)?;
    let covered = scan.coverage.into_iter().filter(|v| *v).count();
    let ready = scan.travel >= 2.0 * TAU && covered >= POINTS * 15 / 16
        && fit_periodic_nodes(info, &scan.samples).is_ok();
    Ok((scan.travel / TAU, covered, ready))
}

struct RippleBins {
    sum_sq: [f64; POINTS],
    sum: [f64; POINTS],
    count: [usize; POINTS],
    peak: f64,
    direction: f64,
}

fn ripple_segment_bins(info: &Info, segments: &[Vec<Sample>], goal: i16) -> Result<RippleBins, String> {
    let scan = collect_cogging_segments(info, segments, goal)?;
    if scan.travel < 2.0 * TAU { return Err("齿槽纹波复测的有效分段行程不足两圈".into()); }
    let mut bins = RippleBins {
        sum_sq: [0.0; POINTS], sum: [0.0; POINTS], count: [0; POINTS],
        peak: 0.0, direction: scan.direction,
    };
    for sample in scan.samples {
        let i = (f64::from(sample[0]) * POINTS as f64 / info.cpr) as usize;
        let error = signed(sample[1]) - f64::from(goal) * 0.001;
        bins.sum_sq[i] += error * error;
        bins.sum[i] += error;
        bins.count[i] += 1;
        bins.peak = bins.peak.max(signed(sample[2]).abs());
    }
    Ok(bins)
}

/// Compare OFF/ON on the same angular cells, with equal weight per cell and
/// direction. Every individual segment excludes its own first 128 samples.
fn common_ripple_bins(
    info: &Info, off: [&[Vec<Sample>]; 2], on: [&[Vec<Sample>]; 2], goal: i16,
) -> Result<([RippleBins; 4], Vec<usize>), String> {
    if goal <= 0 || off[0].len() != on[0].len() || off[1].len() != on[1].len() {
        return Err("齿槽开关复测目标或分段数量不匹配".into());
    }
    let bins = [ripple_segment_bins(info, off[0], goal)?, ripple_segment_bins(info, off[1], -goal)?,
        ripple_segment_bins(info, on[0], goal)?, ripple_segment_bins(info, on[1], -goal)?];
    if bins[0].direction == bins[1].direction || bins[0].direction != bins[2].direction
        || bins[1].direction != bins[3].direction {
        return Err("齿槽开关复测的正反原始角方向不匹配".into());
    }
    let common: Vec<_> = (0..POINTS).filter(|i| bins.iter().all(|b| b.count[*i] > 0)).collect();
    if common.len() < POINTS * 7 / 8 { return Err("齿槽开关双向复测的共同角度覆盖不足".into()); }
    Ok((bins, common))
}

/// Keep the total RMS tracking error for bootstrap scan eligibility. A map's
/// benefit is judged separately after removing the mean in each direction.
pub(super) fn ripple_segments(
    info: &Info, off: [&[Vec<Sample>]; 2], on: [&[Vec<Sample>]; 2], goal: i16,
) -> Result<((f64, f64), (f64, f64)), String> {
    let (bins, common) = common_ripple_bins(info, off, on, goal)?;
    let rms = |offset: usize| {
        let mse = common.iter().map(|&i| (0..2).map(|d|
            bins[offset + d].sum_sq[i] / bins[offset + d].count[i] as f64).sum::<f64>()).sum::<f64>();
        ((mse / (2 * common.len()) as f64).sqrt(), bins[offset].peak.max(bins[offset + 1].peak))
    };
    Ok((rms(0), rms(2)))
}

struct DirectionRipple { bias: f64, sd: f64, angular_sd: f64, peak: f64 }

impl RippleBins {
    fn metrics(&self, cells: &[usize]) -> DirectionRipple {
        let n = cells.len() as f64;
        let cell_mean = |i: usize| self.sum[i] / self.count[i] as f64;
        let bias = cells.iter().map(|&i| cell_mean(i)).sum::<f64>() / n;
        let mse = cells.iter().map(|&i| self.sum_sq[i] / self.count[i] as f64).sum::<f64>() / n;
        // SD across angular cell means estimates the angle-locked component;
        // unlike total SD, it suppresses fluctuations within the same cell.
        let angular_var = cells.iter().map(|&i| (cell_mean(i) - bias).powi(2)).sum::<f64>() / n;
        DirectionRipple {
            bias, sd: (mse - bias * bias).max(0.0).sqrt(), angular_sd: angular_var.sqrt(), peak: self.peak,
        }
    }
}

/// Outer error means invalid data. Only a completed, comparable pair of
/// scans can yield a recoverable rejection of this particular table.
pub(super) fn cogging_benefit(
    info: &Info, off: [&[Vec<Sample>]; 2], on: [&[Vec<Sample>]; 2], goal: i16,
) -> Result<Result<String, String>, String> {
    let (bins, common) = common_ripple_bins(info, off, on, goal)?;
    let [a, b, c, d] = bins.each_ref().map(|bins| bins.metrics(&common));
    let before = a.sd.hypot(b.sd) / 2.0_f64.sqrt();
    let after = c.sd.hypot(d.sd) / 2.0_f64.sqrt();
    let mut report = vec![format!("双向去均值速度波动 {:.4} → {:.4} rad/s", before, after)];
    let mut reasons = Vec::new();
    if after >= before * 0.98 || before < 1e-9 {
        reasons.push("双向去均值波动改善不足 2%".to_owned());
    }
    for (name, off, on) in [("正向", a, c), ("反向", b, d)] {
        report.push(format!("{name}速度偏差 {:+.1}→{:+.1}、去均值 SD {:.1}→{:.1}、角区均值 SD {:.1}→{:.1} mrad/s，峰值电流 {:.3}→{:.3} A",
            1000.0 * off.bias, 1000.0 * on.bias, 1000.0 * off.sd, 1000.0 * on.sd,
            1000.0 * off.angular_sd, 1000.0 * on.angular_sd, off.peak, on.peak));
        if on.sd > off.sd + 1e-9 { reasons.push(format!("{name}去均值波动增大")); }
        if on.bias.abs() > off.bias.abs() + 0.03 * f64::from(goal) * 0.001 + 1e-9 {
            reasons.push(format!("{name}平均偏差增量超过目标的 3%"));
        }
        if on.angular_sd > off.angular_sd + (0.05 * off.angular_sd).max(0.001) + 1e-9 {
            reasons.push(format!("{name}角区均值波动增量超过 5% 和 1 mrad/s"));
        }
        if on.peak > off.peak + 0.18 + 1e-9 { reasons.push(format!("{name}峰值电流增量超过 0.18 A")); }
    }
    let detail = report.join("；");
    Ok(if reasons.is_empty() { Ok(detail) } else { Err(format!("补偿未通过复测，{}；{detail}", reasons.join("，"))) })
}

fn fit_periodic_nodes(info: &Info, samples: &[Sample]) -> Result<[f64; POINTS], String> {
    if samples.len() < POINTS * 4 { return Err("插值齿槽拟合的统计样本不足".into()); }
    let mut diag = [0.0; POINTS];
    let mut edge = [0.0; POINTS];
    let mut rhs = [0.0; POINTS];
    let mut support = [0_usize; POINTS];
    // Removing each direction's DC makes the regularizer insensitive to the
    // constant friction current; the final table has its angular DC removed too.
    let dc = samples.iter().map(|s| signed(s[2])).sum::<f64>() / samples.len() as f64;
    for s in samples {
        let idx = f64::from(s[0]) * POINTS as f64 / info.cpr;
        let i = idx.floor() as usize;
        let j = (i + 1) % POINTS;
        let f = idx - i as f64;
        let a = 1.0 - f;
        let y = signed(s[2]) - dc;
        diag[i] += a * a; diag[j] += f * f;
        edge[i] += a * f;
        rhs[i] += a * y; rhs[j] += f * y;
        if a >= 0.05 { support[i] += 1; }
        if f >= 0.05 { support[j] += 1; }
    }
    // A ridge cannot turn unobserved nodes into calibration data. Require real
    // support for every interpolation node, including the wrap-around node.
    if (0..POINTS).any(|i| support[i] < 4 || diag[i] < 1.0) {
        return Err("插值齿槽表存在缺失或统计不足的节点，拒绝填造未覆盖角度".into());
    }
    let ridge = samples.len() as f64 / POINTS as f64 * 0.01;
    for d in &mut diag { *d += ridge; }
    solve_cyclic_spd(&diag, &edge, &rhs)
}

fn solve_cyclic_spd(
    diag: &[f64; POINTS], edge: &[f64; POINTS], rhs: &[f64; POINTS],
) -> Result<[f64; POINTS], String> {
    let dot = |a: &[f64; POINTS], b: &[f64; POINTS]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f64>();
    let mut x = [0.0; POINTS];
    let mut r = *rhs;
    let mut z: [f64; POINTS] = std::array::from_fn(|i| r[i] / diag[i]);
    let mut p = z;
    let initial = dot(&r, &r);
    if initial < 1e-24 { return Ok(x); }
    let mut rz = dot(&r, &z);
    for _ in 0..POINTS * 2 {
        let ap: [f64; POINTS] = std::array::from_fn(|i| {
            let previous = (i + POINTS - 1) % POINTS;
            diag[i] * p[i] + edge[i] * p[(i + 1) % POINTS] + edge[previous] * p[previous]
        });
        let curvature = dot(&p, &ap);
        if !curvature.is_finite() || curvature <= 0.0 || !rz.is_finite() {
            return Err("齿槽插值正规方程数值异常".into());
        }
        let alpha = rz / curvature;
        for i in 0..POINTS {
            x[i] += alpha * p[i]; r[i] -= alpha * ap[i];
        }
        if dot(&r, &r) <= initial * 1e-18 + 1e-24 { return Ok(x); }
        z = std::array::from_fn(|i| r[i] / diag[i]);
        let next_rz = dot(&r, &z);
        let beta = next_rz / rz;
        for i in 0..POINTS { p[i] = z[i] + beta * p[i]; }
        rz = next_rz;
    }
    Err("齿槽插值正规方程未收敛".into())
}

#[cfg(test)]
#[path = "interpolated_cogging_tests.rs"]
mod interpolated_cogging_tests;

#[cfg(test)]
#[path = "engineering_velocity_tests.rs"]
mod engineering_velocity_tests;

#[cfg(test)]
#[path = "motion_quality_tests.rs"]
mod motion_quality_tests;

pub(super) fn ripple(a: &[Sample], b: &[Sample], goal: i16) -> Result<(f64, f64), String> {
    let mut err = 0.0;
    let mut peak = 0.0f64;
    let mut count = 0;
    for (s, g) in [(a, goal), (b, -goal)] {
        let s = steady_samples(s, g)?;
        let v = f64::from(g) * 0.001;
        for sample in s {
            err += (signed(sample[1]) - v).powi(2);
            peak = peak.max(signed(sample[2]).abs());
            count += 1;
        }
    }
    Ok(((err / f64::from(count)).sqrt(), peak))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::commission::TrialLimits;

    #[test]
    fn electrical_wrap_and_sign() {
        let info = Info {
            board: 3,
            limits: TrialLimits::for_board(3),
            calibrated: false,
            dual: false,
            current_loop: true,
            pole_hint: 14,
            cpr: 16384.0,
            gear: 1.0,
            teeth: [0; 2],
            aux_dir: 0.0,
            aux_tol: 0.0,
            kt: 0.0,
            vbus: 24.0,
            stored_flags: 0,
            abs_unknown: false,
        };
        let make = |sign: f64| {
            (0..780)
                .map(|i| {
                    let a = 0.7 + sign * (i as f64) * 0.0085;
                    let e = -14.0 * a + 1.1 + sign * 0.04;
                    [
                        (a.rem_euclid(TAU) * info.cpr / TAU) as u16,
                        0,
                        (e.rem_euclid(TAU) * 65536.0 / TAU) as u16,
                    ]
                })
                .collect::<Vec<_>>()
        };
        let a = make(1.0);
        let b = make(-1.0);
        let fit = encoder(&info, [&a, &b]).unwrap();
        assert_eq!((fit.poles, fit.direction), (14, -1));
        assert!((fit.offset - 1.1).abs() < 0.01);
    }

    #[test]
    fn fits_resistance_and_inductance() {
        let rs = 5.2;
        let l = 0.0024;
        let r_data: Vec<_> = (1..1600)
            .map(|k| {
                let t = k * 10;
                let v = [1.5, 3.0, 4.5, 2.5][t / 4000];
                [
                    ((v - 0.14) / rs * 1000.0) as u16,
                    (v * 1000.0) as u16,
                    t as u16,
                ]
            })
            .collect();
        assert!((resistance(&r_data).unwrap() - rs).abs() < 0.03);
        let mut i = 0.0f64;
        let l_data: Vec<_> = (1..1200)
            .map(|k| {
                let period = if k < 600 { 16 } else { 28 };
                let v = if k % period < period / 2 { 1.7 } else { -1.7 };
                i = (i + 0.00005 / l * (v - rs * i / 2.0)) / (1.0 + 0.00005 * rs / (2.0 * l));
                [
                    (i * 1000.0).round() as i16 as u16,
                    (v * 1000.0) as i16 as u16,
                    k,
                ]
            })
            .collect();
        assert!((inductance(&l_data, rs).unwrap() - l).abs() < 0.00005);
    }

    #[test]
    fn cogging_uses_common_angle_component() {
        let info = Info {
            board: 1,
            limits: TrialLimits::for_board(1),
            calibrated: true,
            dual: true,
            current_loop: true,
            pole_hint: 14,
            cpr: 16384.0,
            gear: 8.0,
            teeth: [30, 31],
            aux_dir: 1.0,
            aux_tol: 0.4,
            kt: 0.23,
            vbus: 24.0,
            stored_flags: 0,
            abs_unknown: false,
        };
        let make = |dir: f64| {
            (0..1400)
                .map(|i| {
                    let a = 0.2 + dir * f64::from(i) * 0.005 * 0.4 * info.gear;
                    let iq = 0.13 * dir + 0.12 * (12.0 * a).sin();
                    [
                        (a.rem_euclid(TAU) * info.cpr / TAU) as u16,
                        (400.0 * dir) as i16 as u16,
                        (1000.0 * iq).round() as i16 as u16,
                    ]
                })
                .collect::<Vec<_>>()
        };
        let a = make(1.0);
        let b = make(-1.0);
        let table = cogging(&info, [&a, &b], 400).unwrap();
        assert!(table.iter().map(|v| i32::from(*v)).sum::<i32>().abs() <= POINTS as i32);
        assert!(*table.iter().max().unwrap() > 85);
        assert!(*table.iter().min().unwrap() < -85);
        assert!(cogging(&info, [&a[..200], &b[..200]], 400).is_err());
    }
}
