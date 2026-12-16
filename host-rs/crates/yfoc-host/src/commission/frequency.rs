//! Diagnostic only. CURRENT records the measured current and the *slewed*
//! reference synchronously at CFG_PWM_HZ. This is the closed loop, not a
//! measurement of the return ratio or of gain/phase margin.
use super::Sample;
use std::f64::consts::TAU;

const HZ: f64 = 20_000.0;
const GRID: [u32; 14] = [
    40, 50, 80, 100, 125, 160, 200, 250, 315, 400, 500, 630, 800, 1000,
];

struct Step<'a> {
    data: &'a [Sample],
    start: usize,
    target: i32,
}

fn signed(x: u16) -> i32 {
    i32::from(x as i16)
}

impl<'a> Step<'a> {
    fn parse(data: &'a [Sample]) -> Option<Self> {
        // 42 ms record, 10 ms zero reference. PWM startup can omit a few samples.
        if !(820..=841).contains(&data.len()) {
            return None;
        }
        let start = data.iter().position(|r| r[2] != 0)?;
        let target = signed(data.last()?[2]);
        if !(180..=205).contains(&start)
            || start + 440 + 180 > data.len()
            || !(100..=500).contains(&target.abs())
        {
            return None;
        }
        let mut prev = 0;
        for (i, r) in data[start..].iter().enumerate() {
            let x = signed(r[2]) * target.signum();
            if x < prev || x > target.abs() || (i >= 40 && x != target.abs()) {
                return None;
            }
            prev = x;
        }
        Some(Self {
            data,
            start,
            target,
        })
    }

    // Transform first differences to avoid the step's artificial end-of-record
    // edge. Taper only the baseline and settled tail (-2..0 and 4..9 ms).
    // Two disjoint windows at +12 and +22 ms bound the noise at each frequency.
    fn spectrum(&self, hz: u32, offset: usize, column: usize) -> (f64, f64) {
        let mut z = (0.0, 0.0);
        for k in -40..180 {
            let i = (self.start + offset) as i32 + k;
            let diff =
                signed(self.data[i as usize][column]) - signed(self.data[i as usize - 1][column]);
            let weight = ((k + 40) as f64 / 40.).min(1.).min((180 - k) as f64 / 100.);
            let (s, c) = (-TAU * f64::from(hz) * f64::from(k) / HZ).sin_cos();
            z.0 += weight * f64::from(diff) * c;
            z.1 += weight * f64::from(diff) * s;
        }
        z
    }

    fn response(&self, hz: u32) -> Result<(f64, f64), &'static str> {
        let (a, b) = self.spectrum(hz, 0, 2);
        let (c, d) = self.spectrum(hz, 0, 0);
        let norm = a * a + b * b;
        if norm.sqrt() < f64::from(self.target.abs()) * 0.5 {
            return Err("参考激励不足");
        }
        for offset in [240, 440] {
            let (x, y) = self.spectrum(hz, offset, 0);
            if x.hypot(y) > c.hypot(d) * 0.2 {
                return Err("稳态噪声过大");
            }
        }
        Ok(((a * c + b * d) / norm, (a * d - b * c) / norm))
    }
}

fn pair(a: &Step<'_>, b: &Step<'_>, hz: u32) -> Result<(f64, f64), &'static str> {
    let (x, y) = a.response(hz)?;
    let (u, v) = b.response(hz)?;
    let re = (x + u) * 0.5;
    let im = (y + v) * 0.5;
    let gain = re.hypot(im);
    if gain < 0.05 || (x - u).hypot(y - v) > gain * 0.2 {
        return Err("双向响应不一致或信号过小");
    }
    Ok((20. * gain.log10(), im.atan2(re).to_degrees()))
}

// Require a bracket and a second point below the threshold. Do not extrapolate
// across a rejected frequency or through a subsequent rebound above -3 dB.
fn bandwidth(points: &[(u32, f64)], dc: f64) -> Option<f64> {
    let cutoff = dc - 3.0103;
    let i = points.iter().position(|&(_, db)| db <= cutoff)?;
    if i == 0 || i + 1 >= points.len() || points[i..].iter().any(|&(_, db)| db > cutoff) {
        return None;
    }
    let (lo, top) = points[i - 1];
    let (hi, bottom) = points[i];
    Some(f64::from(lo) * (f64::from(hi) / f64::from(lo)).powf((top - cutoff) / (top - bottom)))
}

#[cfg(test)]
fn report(positive: &[Sample], negative: &[Sample]) -> String {
    estimate(positive, negative, &mut Vec::new())
}

pub(super) fn estimate(
    positive: &[Sample],
    negative: &[Sample],
    curve: &mut Vec<(u32, f64, f64)>,
) -> String {
    curve.clear();
    const LABEL: &str = "电流环闭环频响（双向阶跃估算，仅供诊断）";
    let (Some(a), Some(b)) = (Step::parse(positive), Step::parse(negative)) else {
        return format!("{LABEL}：采样长度或参考波形不符，无法估算带宽");
    };
    if a.target != -b.target {
        return format!("{LABEL}：需要等幅反向阶跃，无法估算带宽");
    }
    let dc = match pair(&a, &b, 0) {
        Ok((db, phase)) if db.abs() <= 2. && phase.abs() < 1. => db,
        _ => return format!("{LABEL}：直流增益不可靠，无法估算带宽"),
    };
    let mut points = Vec::new();
    let mut message = format!("{LABEL}：");
    for hz in GRID {
        match pair(&a, &b, hz) {
            Ok((db, phase)) => {
                curve.push((hz, db, phase));
                points.push((hz, db));
                message.push_str(&format!("{hz} Hz {db:+.1} dB/{phase:+.0}°，"));
            }
            Err(reason) => {
                message.push_str(&format!("{hz} Hz {reason}，停止向高频估算，"));
                break;
            }
        }
    }
    match bandwidth(&points, dc) {
        Some(hz) => message.push_str(&format!("闭环 −3 dB 带宽约 {hz:.0} Hz")),
        None => message.push_str("未确认持续的 −3 dB 交点，带宽未知"),
    }
    message
}

#[cfg(test)]
mod tests {
    use super::*;

    fn trace(ma: i16, bw: f64) -> Vec<Sample> {
        let alpha = 1.0 - (-TAU * bw / HZ).exp();
        let mut y: f64 = 0.;
        (0..836)
            .map(|i| {
                let r = f64::from(ma) * ((i as f64 - 195.) / 8.).clamp(0., 1.);
                let row = [(y.round() as i16) as u16, 0, (r.round() as i16) as u16];
                y += alpha * (r - y);
                row
            })
            .collect()
    }

    #[test]
    fn recovers_slewed_first_order_response() {
        let a = trace(280, 200.);
        let b = trace(-280, 200.);
        let sa = Step::parse(&a).unwrap();
        let sb = Step::parse(&b).unwrap();
        let (db, phase) = pair(&sa, &sb, 200).unwrap();
        assert!((db + 3.01).abs() < 0.2 && (phase + 47.).abs() < 2.);
        let points: Vec<_> = GRID
            .iter()
            .map(|&hz| (hz, pair(&sa, &sb, hz).unwrap().0))
            .collect();
        assert!((bandwidth(&points, 0.).unwrap() - 200.).abs() < 6.);
        assert!(report(&b, &a).contains("带宽约"));
    }

    #[test]
    fn rejects_missing_mismatched_or_noisy_steps() {
        let a = trace(180, 200.);
        let mut b = trace(-180, 200.);
        let mut late = a.clone();
        late.rotate_right(9);
        late[..9].fill([0; 3]);
        assert!(Step::parse(&late[..820]).is_none());
        assert!(report(&a[..600], &b).contains("采样长度"));
        assert!(report(&a, &a).contains("等幅反向"));
        assert!(report(&a, &trace(-180, 500.)).contains("双向响应不一致"));
        b[600][2] = 0;
        assert!(report(&a, &b).contains("参考波形"));
        b[600][2] = (-180i16) as u16;
        for row in &mut b[470..] {
            row[0] = 0;
        }
        assert!(report(&a, &b).contains("直流增益不可靠"));
    }

    #[test]
    fn never_extrapolates_or_accepts_a_single_dip() {
        assert_eq!(bandwidth(&[(50, 0.), (80, -3.1)], 0.), None);
        assert_eq!(bandwidth(&[(50, 0.), (80, -3.1), (100, -2.)], 0.), None);
        assert_eq!(bandwidth(&[(50, -4.), (80, -5.)], 0.), None);
    }
}
