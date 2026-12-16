//! Firmware runs the eight identification steps. The host starts one trial,
//! shows the step, then reads the staged profile.
use super::*;
use yfoc_protocol::commission::PIPE_LIMIT_MS;

/**
 * @brief 等待流水线的上限：固件自己的超时再加 10 s，让固件的 ERR_TIMEOUT 先送达上位机。
 */
const PIPE_WAIT: Duration = Duration::from_millis(PIPE_LIMIT_MS as u64 + 10_000);

const STEP: [&str; 8] = [
    "1/8 安全自检与电流采样零偏",
    "2/8 定子电阻 Rs 与电感 Ld/Lq",
    "3/8 电流环 PI 零极点对消",
    "4/8 电角度、极对数与偏心补偿",
    "5/8 精测 Ld/Lq",
    "6/8 纯电流环联合辨识磁链、惯量与摩擦",
    "7/8 低速正反转齿槽转矩",
    "8/8 外环已解析整定，校验暂存",
];

pub(super) fn run(
    link: &mut Link<'_>,
    info: &Info,
    next: &mut Words,
    outer_hz: Option<f32>,
    progress: &mut dyn FnMut(String),
) -> Result<(String, Option<OuterDesign>), String> {
    let requested = outer_hz
        .map(outer_frequency_deci_hz)
        .transpose()?
        .unwrap_or(0);
    if requested != 0 && link.pipe_outer_page()?.is_none() {
        return Err("节点固件不支持一键校准时指定速度环自然频率，请选择自动".into());
    }
    let started = Instant::now();
    progress("全自动流水线：零偏、R/L、电流环、编码器、磁链、惯量摩擦、外环、齿槽".into());
    let mut seen = 0u8;
    let _samples = link.trial_for(PIPE, 0, requested as i16, PIPE_WAIT, |step| {
        if step != seen {
            seen = step;
            if let Some(name) = STEP.get(usize::from(step - 1)) {
                progress((*name).to_string());
            }
        }
    })?;
    let staged = link.read_staged()?;
    if staged[W_EXT_MAGIC] != EXT_MAGIC {
        return Err("流水线暂存缺少 PRF2 扩展区".into());
    }
    let design = match link.pipe_outer_page() {
        Ok(Some(data))
            if word(&data) == u16::from_le_bytes(link.token)
                && word(&data[2..]) == requested
                && word(&data[4..]) != 0 =>
        {
            Some(OuterDesign {
                requested_hz: (requested != 0).then_some(f32::from(requested) / 10.0),
                designed_hz: f32::from(word(&data[4..])) / 10.0,
            })
        }
        Ok(_) if requested != 0 => return Err("本次外环设计频率回读不一致，未生成候选".into()),
        Err(error) if requested != 0 => return Err(format!("无法确认本次外环设计频率：{error}")),
        _ => None,
    };
    *next = staged;
    let f = |i: usize| f32::from_bits(next[i]);
    let enc = next[W_ENC].to_le_bytes();
    let frequency = design.map_or_else(String::new, |design| {
        let request = design.requested_hz.map_or_else(
            || "采用自动设定".into(),
            |hz| format!("手动设为 {hz:.1} Hz"),
        );
        format!(
            "\n• 速度环自然频率{request}，最终设计值 {:.1} Hz。",
            design.designed_hz
        )
    });
    let notch_hz = f(W_NOTCH_HZ);
    let notch = if notch_hz > 0.0 {
        format!("启用 {notch_hz:.0} Hz 陷波")
    } else {
        "陷波关闭".into()
    };
    let cogging = if next[W_FLAGS] & HAS_COG != 0 {
        "齿槽补偿表已启用"
    } else {
        "齿槽补偿表未启用"
    };
    // 扫转条件来自固件 PIPE_REV_S 和 PIPE_COG_*，设备不回传这些常数。
    Ok((format!(
        "一键校准完成，用时 {} 秒。参数已通过范围校验。
母线电压 {:.1} V，减速比 {}。

电机辨识
• 相电阻 Rs {:.4} Ω，电感 Ld {:.3} mH、Lq {:.3} mH。
• 极对数 {}，编码器方向 {:+}，转矩方向 {:+}。
• 磁链 ψf {:.5} Wb，转矩常数 Kt {:.4} N·m/A。
• 惯量 J {:.6} kg·m²，粘性摩擦系数 B {:.5} N·m·s/rad，库仑摩擦电流 {} mA。

控制环整定
• q 轴电流环设计带宽 {:.0} Hz，q 轴 Kp {:.3}，两轴共用 Ki {:.1}。{frequency}
• 速度环 Kp {:.5}，Ki {:.5}，设计阻尼比 0.9。
• 位置环 Kp {:.3}，Ki {:.4}。运控模式按临界阻尼计算 Kd。
• {cogging}，{notch}。启用的加速度、摩擦和齿槽前馈都叠加到电流指令 Iq。

试验方法
• 电流环以 1 kHz 为设计目标，Kp 达到上限时会降低带宽。d、q 轴用各自的电感计算 Kp。
• 测量 A、B 两相电流零偏，C 相电流由 −Ia−Ib 计算。
• 编码器标定时开环拖转，电机轴约 4 秒一圈。
• 惯量和摩擦在电流环试验中一起辨识。外环整定后，以电机轴约 6 RPM 扫齿槽，正转、反转各 1.2 圈，每个方向的前 0.2 圈用于稳速。",
        started.elapsed().as_secs(),
        info.vbus,
        info.gear,
        f(W_RS),
        f(W_LD) * 1000.0,
        f(W_LQ) * 1000.0,
        enc[0],
        enc[1] as i8,
        enc[2] as i8,
        f(W_PSI),
        f(W_KT),
        f(W_J),
        f(W_B),
        (f(W_COULOMB) * 1000.0).round(),
        f(W_BW),
        f(W_CUR_KP),
        f(W_CUR_KI),
        f(W_VEL_KP),
        f(W_VEL_KI),
        f(W_POS_KP),
        f(W_POS_KI),
    ), design))
}
