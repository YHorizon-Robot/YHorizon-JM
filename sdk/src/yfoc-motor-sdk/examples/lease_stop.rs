//! 实时指令租约台架验证：按固定频率发送速度目标，中途停发，记录软停机、关输出与故障闩锁。
//!
//! 用法：lease_stop <pcan|socketcan|slcan> <通道> <节点号> <vel|motion|iq> <输出轴 rad/s 或 A> [运控 Kd]
//! 需要输出轴可自由旋转。iq 模式发送直接 Iq，需电流内环。

use std::time::{Duration, Instant};

use yfoc_motor_sdk::protocol::{self as p, unpack_feedback};
use yfoc_motor_sdk::{can, ControlMode, Joint};

const RATE_HZ: f64 = 200.0;
const RUN_S: f64 = 2.0;
const WATCH_S: f64 = 3.0;

fn main() -> Result<(), String> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let (interface, channel, node, mode, speed, kd) = match args.as_slice() {
        [i, c, n, m, s] => (i, c, n, m, s, "2.0"),
        [i, c, n, m, s, k] => (i, c, n, m, s, k.as_str()),
        _ => return Err("用法：lease_stop <接口> <通道> <节点号> <vel|motion|iq> <rad/s 或 A> [Kd]".into()),
    };
    let node: u8 = node.parse().map_err(|_| "节点号应为 1～63")?;
    let speed: f64 = speed.parse().map_err(|_| "速度无效")?;
    let kd: f64 = kd.parse().map_err(|_| "Kd 无效")?;
    let bus = can::open(interface, channel, 1_000_000).map_err(|e| e.to_string())?;
    let mut joint = Joint::new(bus, node)?;
    let info = joint.discover()?;
    let scale = joint.torque_scale()?;
    println!("{} fw {}.{}", info.board_name, info.fw_major, info.fw_minor);
    if joint.status()?.state == p::STATE_FAULT {
        joint.mgmt(p::CMD_CLEAR_FAULT, 0, None, None)?;
    }
    joint.set_stream_rate(RATE_HZ)?;
    let (can_id, payload) = match mode.as_str() {
        "vel" => {
            joint.set_mode(ControlMode::Velocity)?;
            let g = joint.mgmt(p::CMD_GET_GAINS, p::MODE_VELOCITY, Some(joint.ids().gains), Some(p::MODE_VELOCITY))?;
            let kp = f64::from(u16::from_le_bytes([g[2], g[3]])) * p::KP_LSB_VEL;
            let ki = f64::from(u16::from_le_bytes([g[4], g[5]])) * p::KI_LSB_VEL;
            println!("velocity gains kp={kp} ki={ki}");
            (joint.ids().vel, p::pack_velocity(speed))
        }
        "motion" => {
            joint.motion_setup(0.0, kd)?;
            (joint.ids().motion, p::pack_motion(0.0, speed, 0.0, scale))
        }
        "iq" => {
            joint.motion_setup(0.0, 0.0)?;
            let config = joint.current_config()?;
            (joint.ids().iq_cmd, p::pack_direct_iq(speed, Some(&config))?)
        }
        other => return Err(format!("未知模式 {other}")),
    };

    let t0 = Instant::now();
    let period = Duration::from_secs_f64(1.0 / RATE_HZ);
    let mut next_tx = t0;
    let mut next_print = t0;
    while t0.elapsed().as_secs_f64() < RUN_S {
        if Instant::now() >= next_tx {
            joint.send(can_id, payload)?;
            next_tx += period;
        }
        if let Some(frame) = joint.recv(Duration::from_millis(1))? {
            if frame.id == joint.ids().fb && Instant::now() >= next_print {
                let fb = unpack_feedback(&frame.data, scale);
                println!("{:7.3}s RUN  vel={:+7.3} torque={:+7.3}", t0.elapsed().as_secs_f64(), fb.vel, fb.torque);
                next_print += Duration::from_millis(250);
            }
            report_status(&joint, &frame, t0);
        }
    }

    let stop = Instant::now();
    println!("---- 停止发送实时帧 ----");
    let mut next_poll = stop;
    while stop.elapsed().as_secs_f64() < WATCH_S {
        if Instant::now() >= next_poll {
            joint.send(joint.ids().mgmt, p::pack_mgmt(p::CMD_GET_FEEDBACK, 0, 0))?;
            next_poll += Duration::from_millis(50);
        }
        if let Some(frame) = joint.recv(Duration::from_millis(1))? {
            if frame.id == joint.ids().fb {
                let fb = unpack_feedback(&frame.data, scale);
                println!("{:7.3}s STOP vel={:+7.3} torque={:+7.3}", stop.elapsed().as_secs_f64(), fb.vel, fb.torque);
            }
            report_status(&joint, &frame, stop);
        }
    }

    println!("---- 闩锁期间重发目标，应被拒绝 ----");
    for _ in 0..40 {
        joint.send(can_id, payload)?;
        std::thread::sleep(period);
    }
    let fb = joint.feedback()?;
    let st = joint.status()?;
    println!("after resend: vel={:+.3} state={} fault={}", fb.vel, st.state_name, st.fault_name);

    joint.mgmt(p::CMD_CLEAR_FAULT, 0, None, None)?;
    let st = joint.status()?;
    println!("after CLEAR_FAULT: state={} fault={}", st.state_name, st.fault_name);
    joint.disable()?;
    Ok(())
}

fn report_status<B: can::CanBus>(joint: &Joint<B>, frame: &can::Frame, t0: Instant) {
    if frame.id == joint.ids().status {
        let st = joint.parse_status(&frame.data);
        println!("{:7.3}s STATUS {} fault={}", t0.elapsed().as_secs_f64(), st.state_name, st.fault_name);
    }
}
