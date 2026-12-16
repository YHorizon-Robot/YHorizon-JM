//! 6012 实机验收：位置跟踪、指令租约、力矩换算、同序号 DISABLE 两次、辨识中途停止。
//!
//! 用法：hw_detail <pcan|socketcan|slcan> <通道> <节点号>
//! 输出轴需要大约 ±1 rad 的空载行程。任一检查失败仍会关桥，并以非 0 退出。

use std::sync::atomic::{AtomicU8, Ordering};
use std::thread;
use std::time::{Duration, Instant};

use yfoc_motor_sdk::protocol::{self as p, unpack_ack, unpack_feedback};
use yfoc_motor_sdk::{can, ControlMode, Joint};

const RATE_HZ: f64 = 50.0;
const VEL_LIMIT: f64 = 8.0;

fn main() {
    let code = match std::env::args().skip(1).collect::<Vec<_>>().as_slice() {
        [interface, channel, node] => run(interface, channel, node),
        _ => Err("用法：hw_detail <接口> <通道> <节点号>".into()),
    };
    match code {
        Ok(()) => {}
        Err(error) => {
            eprintln!("未完成：{error}");
            std::process::exit(1);
        }
    }
}

/**
 * @brief 依次做五项检查。某项失败时关桥并清故障，再继续下一项。
 */
fn run(interface: &str, channel: &str, node: &str) -> Result<(), String> {
    let node: u8 = node.parse().map_err(|_| "节点号应为 1～63")?;
    let bus = can::open(interface, channel, 1_000_000).map_err(|e| e.to_string())?;
    let mut joint = Joint::new(bus, node)?;
    let info = joint.discover()?;
    let config = joint.current_config()?;
    let status = joint.status()?;
    let feedback = joint.feedback()?;
    println!(
        "设备 {} 固件 {}.{} 力矩指数 {} 限流 ±{} A",
        info.board_name,
        info.fw_major,
        info.fw_minor,
        config.torque_exp.map(|v| v.to_string()).unwrap_or_else(|| "无".into()),
        config.i_limit.unwrap_or(0.0)
    );
    println!(
        "上电状态 {} 故障 {} 模式 {} 内环 {} 母线 {:.2} V 位置 {:+.4} rad",
        status.state_name, status.fault_name, status.mode_name, status.inner_loop_name, status.vbus, feedback.pos
    );
    if info.fw_major != 1 || info.fw_minor != 8 {
        return Err(format!("固件不是 1.8，而是 {}.{}", info.fw_major, info.fw_minor));
    }
    if config.torque_exp != Some(1) {
        return Err(format!("力矩指数应为 1，实际 {:?}", config.torque_exp));
    }

    let mut failed = 0u32;
    for (name, test) in [
        ("位置跟踪", test_position as fn(&mut Joint<_>) -> Result<String, String>),
        ("指令租约", test_lease),
        ("力矩换算", test_torque),
        ("重复 DISABLE", test_disable_twice),
        ("辨识中途停止", test_abort_pipeline),
    ] {
        recover(&mut joint)?;
        match test(&mut joint) {
            Ok(detail) => println!("通过  {name}：{detail}"),
            Err(error) => {
                failed += 1;
                println!("失败  {name}：{error}");
                let _ = joint.disable();
            }
        }
    }
    let _ = joint.disable();
    if failed != 0 {
        return Err(format!("{failed} 项未通过"));
    }
    println!("五项检查都通过");
    Ok(())
}

/** @brief 清掉残留故障，让下一项从可运行状态开始。 */
fn recover<B: can::CanBus>(joint: &mut Joint<B>) -> Result<(), String> {
    let status = joint.status()?;
    if status.fault != 0 {
        joint.mgmt(p::CMD_CLEAR_FAULT, 0, None, None)?;
    }
    Ok(())
}

/**
 * @brief 以 1 rad/s 走上 0.30 rad，确认到位。
 */
fn test_position<B: can::CanBus>(joint: &mut Joint<B>) -> Result<String, String> {
    let origin = joint.feedback()?.pos;
    let target = origin + 0.30;
    let arrived = move_to(joint, target, 1.0, Duration::from_secs(3))?;
    joint.disable()?;
    Ok(format!(
        "从 {origin:+.4} 到 {target:+.4}，到位 {:+.4} rad，误差 {:+.4} rad",
        arrived.pos,
        arrived.pos - target
    ))
}

/**
 * @brief 50 Hz 位置流停发后，插一次读状态，租约仍应到期。
 *        故障闩锁期间重发目标不应跟上；清除故障后再次走动。
 */
fn test_lease<B: can::CanBus>(joint: &mut Joint<B>) -> Result<String, String> {
    let origin = joint.feedback()?.pos;
    let target = origin + 0.25;
    let arrived = move_to(joint, target, 1.0, Duration::from_secs(3))?;
    joint.set_position(target, 1.0)?;
    let held = arrived.pos;
    let stop = Instant::now();
    thread::sleep(Duration::from_millis(70));
    let mid = joint.status()?;
    if mid.fault != 0 {
        return Err(format!("停发 70 ms 时已有故障 {}，租约不应这么短", mid.fault_name));
    }
    let mut fault_at: Option<Duration> = None;
    while stop.elapsed() < Duration::from_secs(2) {
        if let Some(frame) = joint.recv(Duration::from_millis(20))? {
            if frame.id == joint.ids().status {
                let state = joint.parse_status(&frame.data);
                if state.fault & p::FAULT_CMD_TIMEOUT != 0 {
                    fault_at = Some(stop.elapsed());
                    println!(
                        "  租约到期 {:.0} ms，状态 {} 故障 {}",
                        stop.elapsed().as_secs_f64() * 1000.0,
                        state.state_name,
                        state.fault_name
                    );
                    break;
                }
            }
        }
    }
    let fault_at = fault_at.ok_or("停发 2 秒仍没有 COMMAND_TIMEOUT")?;
    thread::sleep(Duration::from_millis(1200));
    let parked = joint.status()?;
    let diag = joint.drive_diag()?;
    if parked.fault & p::FAULT_CMD_TIMEOUT == 0 {
        return Err(format!("软停机之后故障丢失：{}", parked.fault_name));
    }
    let blocked = held + 0.50;
    let _ = stream_position(joint, blocked, 1.0, Duration::from_millis(400))?;
    let after = joint.feedback()?.pos;
    if (after - held).abs() > 0.08 {
        return Err(format!("故障期间位置从 {held:+.4} 走到了 {after:+.4}"));
    }
    joint.mgmt(p::CMD_CLEAR_FAULT, 0, None, None)?;
    let cleared = joint.status()?;
    if cleared.fault != 0 {
        return Err(format!("CLEAR_FAULT 后仍有故障 {}", cleared.fault_name));
    }
    let again = move_to(joint, held + 0.20, 1.0, Duration::from_secs(3))?;
    let _ = joint.disable();
    Ok(format!(
        "读状态时为 {}，{:.0} ms 报超时，关输出后 Vq {:+.4} pu。故障期间位移 {:+.4} rad，清除后走到 {:+.4}",
        mid.state_name,
        fault_at.as_secs_f64() * 1000.0,
        diag.vq,
        after - held,
        again.pos
    ))
}

/**
 * @brief 运控只给前馈力矩，短时采样 Iq，对照 Kt 和减速比。
 */
fn test_torque<B: can::CanBus>(joint: &mut Joint<B>) -> Result<String, String> {
    let (kt, gear) = plant(joint)?;
    let ff = 0.40;
    let expected = ff / (kt * gear);
    joint.motion_setup(0.0, 0.0)?;
    joint.set_stream_rate(200.0)?;
    let scale = joint.torque_scale()?;
    let payload = p::pack_motion(0.0, 0.0, ff, scale);
    let can_id = joint.ids().motion;
    let start = Instant::now();
    let mut samples = Vec::new();
    while start.elapsed() < Duration::from_millis(180) {
        joint.send(can_id, payload)?;
        let slice = Duration::from_millis(5);
        let begin = Instant::now();
        while begin.elapsed() < slice {
            if let Some(frame) = joint.recv(Duration::from_millis(1))? {
                if frame.id == joint.ids().fb {
                    let fb = unpack_feedback(&frame.data, scale);
                    if fb.vel.abs() > VEL_LIMIT {
                        let _ = joint.disable();
                        return Err(format!("力矩试验速度 {:.2} rad/s，已关桥", fb.vel));
                    }
                }
            }
        }
        if start.elapsed() > Duration::from_millis(40) {
            if let Ok(state) = joint.current_state() {
                samples.push(state.iq);
            }
        }
    }
    let _ = joint.disable();
    if samples.is_empty() {
        return Err("没有采到电流".into());
    }
    let mean = samples.iter().sum::<f64>() / samples.len() as f64;
    let error = (mean - expected).abs();
    if error > 0.25 && error / expected.abs().max(0.05) > 0.45 {
        return Err(format!(
            "Kt {kt:.4} 减速比 {gear:.3}，前馈 {ff:.2} Nm 期望 Iq {expected:+.3} A，实测均值 {mean:+.3} A"
        ));
    }
    Ok(format!(
        "Kt {kt:.4} Nm/A，减速比 {gear:.3}，{ff:.2} Nm 期望 {expected:+.3} A，实测 {mean:+.3} A（{n} 点）",
        n = samples.len()
    ))
}

/**
 * @brief 位置保持中用同一个序号连发两次 DISABLE，两次都应关桥。
 */
fn test_disable_twice<B: can::CanBus>(joint: &mut Joint<B>) -> Result<String, String> {
    let origin = joint.feedback()?.pos;
    move_to(joint, origin, 1.0, Duration::from_secs(2))?;
    let seq = 0xA5;
    let frame = p::pack_mgmt(p::CMD_DISABLE, seq, 0);
    let mut acks = Vec::new();
    for _ in 0..2 {
        joint.send(joint.ids().mgmt, frame)?;
        let ack_id = joint.ids().ack;
        let data = joint
            .recv_until(ack_id, seq, Duration::from_millis(400))?
            .ok_or("DISABLE 没有应答")?;
        let ack = unpack_ack(&data);
        if ack.cmd != p::CMD_DISABLE || ack.seq != seq {
            return Err(format!("应答不是本次 DISABLE：{} seq={}", ack.cmd_name, ack.seq));
        }
        acks.push(ack.result_name);
    }
    thread::sleep(Duration::from_millis(50));
    let diag = joint.drive_diag()?;
    let status = joint.status()?;
    if diag.vq.abs() > 0.05 || diag.vd.abs() > 0.05 {
        return Err(format!("两次关桥后仍有电压 Vd {:+.4} Vq {:+.4}", diag.vd, diag.vq));
    }
    Ok(format!(
        "两次应答 {}、{}，状态 {}，Vd {:+.4} Vq {:+.4}",
        acks[0], acks[1], status.state_name, diag.vd, diag.vq
    ))
}

/**
 * @brief 流水线跑起来后发 STOP。已提交的 173 字应与启动前一致，桥关掉。
 */
fn test_abort_pipeline<B: can::CanBus>(joint: &mut Joint<B>) -> Result<String, String> {
    let before = profile(joint)?;
    cm(joint, p::commission::OP_START, [p::commission::KIND_PIPE, 0, 0, 0, 0x34, 0x12])?;
    let mut ran = false;
    let mut last_step = 0u8;
    let start = Instant::now();
    while start.elapsed() < Duration::from_secs(8) {
        let body = cm(joint, p::commission::OP_STATUS, [0x34, 0x12, 0, 0, 0, 0])?;
        if body[0] == p::commission::ST_RUN {
            ran = true;
            if body[5] != last_step {
                last_step = body[5];
                println!("  流水线步骤 {}", body[5]);
            }
            if start.elapsed() > Duration::from_secs(2) {
                break;
            }
        } else if body[0] == p::commission::ST_FAILED {
            return Err(format!("流水线自己失败，错误码 {}", body[4]));
        }
        thread::sleep(Duration::from_millis(100));
    }
    if !ran {
        let _ = cm(joint, p::commission::OP_STOP, [0; 6]);
        let _ = joint.disable();
        return Err("8 秒内流水线没有进入运行".into());
    }
    cm(joint, p::commission::OP_STOP, [0; 6])?;
    let mut restored = false;
    for _ in 0..30 {
        let body = cm(joint, p::commission::OP_STATUS, [0x34, 0x12, 0, 0, 0, 0])?;
        if body[0] == p::commission::ST_FAILED && body[5] == 1 {
            restored = true;
            break;
        }
        thread::sleep(Duration::from_millis(20));
    }
    joint.disable()?;
    if !restored {
        return Err("STOP 后没有回到已恢复状态".into());
    }
    let after = profile(joint)?;
    let diff = before.iter().zip(after.iter()).filter(|(a, b)| a != b).count();
    if diff != 0 {
        return Err(format!("停止后有 {diff} 个参数字和试验前不同"));
    }
    let diag = joint.drive_diag()?;
    if diag.vq.abs() > 0.05 || diag.vd.abs() > 0.05 {
        return Err(format!("停止后桥仍有电压 Vd {:+.4} Vq {:+.4}", diag.vd, diag.vq));
    }
    Ok(format!("运行后 STOP，{} 个字未变，Vd {:+.4} Vq {:+.4}", before.len(), diag.vd, diag.vq))
}

/** @brief 切到位置模式并按 50 Hz 走到目标。误差超过 0.04 rad 视为未到位。 */
fn move_to<B: can::CanBus>(
    joint: &mut Joint<B>,
    target: f64,
    vmax: f64,
    limit: Duration,
) -> Result<p::Feedback, String> {
    joint.set_mode(ControlMode::Position)?;
    joint.set_stream_rate(RATE_HZ)?;
    let arrived = stream_position(joint, target, vmax, limit)?;
    if (arrived.pos - target).abs() > 0.04 {
        return Err(format!("目标 {target:+.4}，实际 {:+.4}", arrived.pos));
    }
    Ok(arrived)
}

/** @brief 在时限内连续发送位置。速度超过 8 rad/s 立即关桥。 */
fn stream_position<B: can::CanBus>(
    joint: &mut Joint<B>,
    target: f64,
    vmax: f64,
    limit: Duration,
) -> Result<p::Feedback, String> {
    let period = Duration::from_secs_f64(1.0 / RATE_HZ);
    let scale = joint.torque_scale()?;
    let start = Instant::now();
    let mut last = joint.feedback()?;
    while start.elapsed() < limit {
        joint.set_position(target, vmax)?;
        let slice = Instant::now();
        while slice.elapsed() < period {
            if let Some(frame) = joint.recv(Duration::from_millis(1))? {
                if frame.id == joint.ids().fb {
                    last = unpack_feedback(&frame.data, scale);
                    if last.vel.abs() > VEL_LIMIT {
                        let _ = joint.disable();
                        return Err(format!("速度 {:.2} rad/s，已关桥", last.vel));
                    }
                    if (last.pos - target).abs() < 0.03 && last.vel.abs() < 0.20 {
                        return Ok(last);
                    }
                }
            }
        }
    }
    Ok(last)
}

/** @brief 读设备自己的 Kt 和减速比。 */
fn plant<B: can::CanBus>(joint: &mut Joint<B>) -> Result<(f64, f64), String> {
    let encoder = cm(joint, p::commission::OP_INFO, [p::commission::INFO_PAGE_ENCODER, 0, 0, 0, 0, 0])?;
    let live = cm(joint, p::commission::OP_INFO, [p::commission::INFO_PAGE_LIVE, 0, 0, 0, 0, 0])?;
    let gear = f64::from(u16::from_le_bytes([encoder[2], encoder[3]])) / 1000.0;
    let kt = f64::from(u16::from_le_bytes([live[2], live[3]])) * 0.001;
    if gear <= 0.0 || kt <= 0.0 {
        return Err(format!("设备 Kt {kt} 或减速比 {gear} 无效"));
    }
    Ok((kt, gear))
}

/** @brief 先让设备把已提交参数放进暂存，再逐字读出。 */
fn profile<B: can::CanBus>(joint: &mut Joint<B>) -> Result<Vec<u32>, String> {
    cm(joint, p::commission::OP_PROFILE, [0; 6])?;
    let mut words = Vec::with_capacity(p::profile::WORDS);
    for index in 0..p::profile::WORDS {
        let body = cm(joint, p::commission::OP_READ, [index as u8, 0, 0, 0, 0, 0])?;
        words.push(u32::from_le_bytes(body[..4].try_into().expect("四个字节")));
    }
    Ok(words)
}

/**
 * @brief 发一帧整定命令并等待同序号应答。应答在整定 ID 上，不在 ACK 上。
 */
fn cm<B: can::CanBus>(joint: &mut Joint<B>, op: u8, payload: [u8; 6]) -> Result<[u8; 6], String> {
    static SEQ: AtomicU8 = AtomicU8::new(1);
    let seq = SEQ.fetch_add(1, Ordering::Relaxed).max(1);
    let mut data = [0u8; 8];
    data[0] = op;
    data[1] = seq;
    data[2..].copy_from_slice(&payload);
    joint.send(joint.ids().mgmt, data)?;
    let reply_id = p::CAN_COMMISSION + u32::from(joint_node(joint));
    let deadline = Instant::now() + Duration::from_millis(300);
    while Instant::now() < deadline {
        if let Some(frame) = joint.recv(Duration::from_millis(5))? {
            if frame.id == reply_id && frame.data[1] == seq {
                if frame.data[0] == op | p::commission::OP_ERROR {
                    return Err(format!("整定命令 0x{op:02X} 被拒绝，错误码 {}", frame.data[2]));
                }
                if frame.data[0] == op {
                    return Ok(frame.data[2..].try_into().expect("六个字节"));
                }
            }
        }
    }
    Err(format!("整定命令 0x{op:02X} 超时"))
}

/** @brief 节点号就是管理帧 ID 的低 6 位。 */
fn joint_node<B: can::CanBus>(joint: &Joint<B>) -> u8 {
    (joint.ids().mgmt - p::CAN_MGMT) as u8
}

trait RecvUntil {
    fn recv_until(&mut self, id: u32, seq: u8, timeout: Duration) -> Result<Option<[u8; 8]>, String>;
}

impl<B: can::CanBus> RecvUntil for Joint<B> {
    fn recv_until(&mut self, id: u32, seq: u8, timeout: Duration) -> Result<Option<[u8; 8]>, String> {
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            if let Some(frame) = self.recv(Duration::from_millis(5))? {
                if frame.id == id && frame.data[1] == seq {
                    return Ok(Some(frame.data));
                }
            }
        }
        Ok(None)
    }
}
