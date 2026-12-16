//! Bounded zero visits in the current boot's output coordinate. No SET_ZERO,
//! profile refresh or uncontrolled position commands are issued here.
use super::*;

/** @brief 读一帧反馈，返回 (位置 rad, 速度 rad/s)。 */
fn feedback(link: &mut Link<'_>) -> Result<(f64, f64), String> {
    if link.cancel.load(Ordering::Acquire) {
        return Err("零位复核已取消".into());
    }
    let ids = yfoc_protocol::ids(link.node);
    link.seq = link.seq.wrapping_add(1);
    let request = Frame {
        id: ids.mgmt,
        data: yfoc_protocol::pack_mgmt(yfoc_protocol::CMD_GET_FEEDBACK, link.seq, 0),
    };
    link.bus.send(&request).map_err(|e| e.to_string())?;
    let end = Instant::now() + Duration::from_millis(120);
    while Instant::now() < end {
        if link.cancel.load(Ordering::Acquire) {
            return Err("零位复核已取消".into());
        }
        if let Some(reply) = link
            .bus
            .recv_timeout(Duration::from_millis(4))
            .map_err(|e| e.to_string())?
        {
            if reply.id == ids.fb {
                return Ok(yfoc_protocol::unpack_feedback_motion(&reply.data));
            }
        }
    }
    Err("零位复核读取当前位置超时，未保存参数".into())
}

fn stopped_mrad(link: &mut Link<'_>) -> Result<f64, String> {
    // SAMPLE retains a drive lease that suppresses GET_FEEDBACK. STOP's
    // sequenced reply also drains earlier feedback, which carries no seq.
    link.request(STOP, [0; 6])?;
    let (mut prev_pos, mut prev_vel) = feedback(link)?;
    for _ in 0..10 {
        thread::sleep(Duration::from_millis(25));
        let (pos, vel) = feedback(link)?;
        if prev_vel == 0.0 && vel == 0.0 && (pos - prev_pos).abs() <= 0.0005 {
            return Ok(pos * 1000.0);
        }
        (prev_pos, prev_vel) = (pos, vel);
    }
    Err("零位复核前输出轴未静止，未保存参数".into())
}

// The firmware accepts relative POSITION steps no smaller than 20 mrad.
// Approach the first waypoint via a short detour if already too close.
// Reserve 40 mrad on long approaches to avoid a tiny final remainder.
fn step(current: f64, target: f64) -> (i16, bool) {
    let delta = (target - current).round();
    if delta.abs() < 20.0 {
        (if delta > 0.0 { -30 } else { 30 }, false)
    } else if delta.abs() <= 200.0 {
        (delta as i16, true)
    } else {
        (
            (delta.signum() * (delta.abs() - 40.0).min(200.0)) as i16,
            false,
        )
    }
}

pub(super) fn validate(
    link: &mut Link<'_>,
    progress: &mut dyn FnMut(String),
) -> Result<Result<String, PositionFailure>, String> {
    let mut current = stopped_mrad(link)?;
    if current.abs() > 1600.0 {
        let reason =
            format!("当前输出位置 {current:+.1} mrad，超出 ±1.6 rad 回访范围，未覆盖本次上电零位");
        progress(reason.clone());
        return Ok(Ok(reason));
    }
    let mut reports = Vec::new();
    let mut travel = 0;
    for target in [27.0, 0.0, -27.0, 0.0] {
        loop {
            let (goal, final_step) = step(current, target);
            travel += i32::from(goal).abs();
            if reports.len() >= 16 || travel > 2000 || current.abs() > 1600.0 {
                return Err("零位复核超出分段或行程预算，未保存参数".into());
            }
            progress(format!("本次上电零位复核，起点 {current:+.1} mrad，步进 {goal:+} mrad，分段目标 {target:+.0} mrad"));
            let samples = link.trial(POSITION, 1, goal)?;
            if samples.len() != 359 {
                return Err(format!(
                    "零位复核采样不完整，收到 {} / 359 点，未保存参数",
                    samples.len()
                ));
            }
            let off = stopped_mrad(link)?;
            let hold = current
                + samples[269..]
                    .iter()
                    .map(|s| f64::from(s[0] as i16))
                    .sum::<f64>()
                    / 90.0;
            let drift = off - hold;
            let detail = if final_step {
                fit::position_trial_report(&samples, goal)?
            } else {
                format!("回零过渡段，保持平均误差 {:+.2} mrad，逐点误差上限 10 mrad，检查换向、速度和电流",hold-current-f64::from(goal))
            };
            let report = format!("起点 {current:+.1}，保持末段估算位置 {hold:+.2}，关桥后实测 {off:+.1}，差值 {drift:+.2} mrad。{}",
                detail);
            progress(report.clone());
            if let Err(reason) = fit::check_position_hold(&samples, goal) {
                return Ok(Err(PositionFailure::Oscillation(format!(
                    "零位复核出现振荡，{reason}。{report}"
                ))));
            }
            if drift.abs() > 12.0 {
                return Err(format!("零位复核关桥后位置变化过大，未保存参数。{report}"));
            }
            let quality = if final_step {
                fit::position_accuracy(&samples, goal).map(|_| ())
            } else {
                fit::position_transit(&samples, goal)
            };
            if let Err(reason) = quality {
                return Ok(Err(PositionFailure::Tracking(format!(
                    "零位复核跟踪失败，{reason}"
                ))));
            }
            reports.push(report);
            current = off;
            if final_step {
                break;
            }
        }
    }
    Ok(Ok(format!(
        "本次上电零位已从正反两侧复核，位置以电机端折算，单位 mrad。\n{}",
        reports.join("\n")
    )))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn plans_bounded_bidirectional_zero_visits() {
        for i in -16000..=16000 {
            let mut current = f64::from(i) / 10.0;
            let mut travel = 0;
            let mut count = 0;
            for target in [27.0, 0.0, -27.0, 0.0] {
                loop {
                    let (goal, done) = step(current, target);
                    assert!((20..=200).contains(&goal.abs()));
                    current += f64::from(goal);
                    travel += i32::from(goal).abs();
                    count += 1;
                    assert!(travel <= 2000 && count <= 16);
                    if done {
                        assert!((current - target).abs() <= 0.501);
                        break;
                    }
                }
            }
        }
    }

    struct StopAndRead {
        pending: Option<Frame>,
        pos: i32,
        ops: Vec<u8>,
    }

    impl CanBus for StopAndRead {
        fn send(&mut self, frame: &Frame) -> Result<(), yfoc_can::CanError> {
            assert_eq!(frame.id, yfoc_protocol::ids(1).mgmt);
            let [op, seq, ..] = frame.data;
            self.ops.push(op);
            let mut data = [0u8; 8];
            let id = match op {
                STOP => {
                    data[..2].copy_from_slice(&[op, seq]);
                    0x481
                }
                yfoc_protocol::CMD_GET_FEEDBACK => {
                    data[..4].copy_from_slice(&self.pos.to_le_bytes());
                    yfoc_protocol::ids(1).fb
                }
                _ => panic!("unexpected motion or staging command {op}"),
            };
            self.pending = Some(Frame { id, data });
            Ok(())
        }
        fn recv_timeout(&mut self, _: Duration) -> Result<Option<Frame>, yfoc_can::CanError> {
            Ok(self.pending.take())
        }
        fn shutdown(&mut self) -> Result<(), yfoc_can::CanError> {
            Ok(())
        }
    }

    #[test]
    fn distant_zero_never_starts_motion_or_replaces_the_staged_profile() {
        for pos in [-16001, 16001] {
            let mut bus = StopAndRead {
                pending: None,
                pos,
                ops: Vec::new(),
            };
            let mut link = Link {
                bus: &mut bus,
                node: 1,
                cancel: &AtomicBool::new(false),
                seq: 0,
                token: [1, 0],
                trace: None,
            };
            let report = validate(&mut link, &mut |_| {}).unwrap().unwrap();
            assert!(report.contains("未覆盖"));
            assert_eq!(
                bus.ops,
                [
                    STOP,
                    yfoc_protocol::CMD_GET_FEEDBACK,
                    yfoc_protocol::CMD_GET_FEEDBACK
                ]
            );
        }
    }
}
