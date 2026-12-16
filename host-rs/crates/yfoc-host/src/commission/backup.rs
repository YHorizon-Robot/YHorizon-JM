//! Import the protocol parameter record through the existing staged commit.
use std::fs::{self, OpenOptions};
use std::io::{Read, Write};
use std::path::PathBuf;

use super::*;
use yfoc_protocol::profile::HALF_POSITION_P;

const MAX_FILE_BYTES: u64 = 128 * 1024;

#[derive(Clone, Debug)]
pub struct ImportPreview {
    pub path: PathBuf,
    pub board_name: String,
    pub version: u64,
    pub changed_words: usize,
    pub differences: Vec<ParameterDifference>,
    node: u8,
    board: u8,
    geometry: Geometry,
    before: Words,
    after: Words,
}

#[derive(Clone, Debug)]
pub struct ParameterDifference {
    pub name: &'static str,
    pub current: String,
    pub imported: String,
}

impl ImportPreview {
    pub fn node(&self) -> u8 {
        self.node
    }
}

pub(super) fn profile_crc(words: &Words) -> u32 {
    let mut crc = crc32fast::Hasher::new();
    for word in words {
        crc.update(&word.to_le_bytes());
    }
    crc.finalize()
}

pub(super) fn configuration(info: &Info) -> Value {
    json!({
        "board_id": info.board,
        "gear_ratio_milli": (info.gear * 1000.0).round() as u32,
        "pole_pair_hint": info.pole_hint,
        "encoder_cpr": info.cpr as u32,
        "dual_encoder": info.dual,
        "vernier_teeth": info.teeth,
        "vernier_direction": info.aux_dir as i8,
    })
}

fn parse_profile(document: &Value, info: &Info, live: &Words) -> Result<(u64, Words), String> {
    if document["schema"].as_str() != Some("yfoc.motor-parameters") {
        return Err("请选择 YFOC 电机参数 JSON 文件".into());
    }
    let version = document["version"].as_u64().ok_or("参数文件缺少版本")?;
    let after = match version {
        2 => legacy_gains(document, info, live)?,
        3 => {
            if document["device_configuration"] != configuration(info) {
                return Err("文件的板型、减速比或编码器配置与目标节点不匹配".into());
            }
            let words = document["profile_words"]
                .as_array()
                .filter(|words| words.len() == WORDS)
                .ok_or("参数文件必须包含完整的 173 字参数记录")?;
            let mut profile = [0; WORDS];
            for (index, (destination, word)) in profile.iter_mut().zip(words).enumerate() {
                *destination = word
                    .as_u64()
                    .and_then(|value| u32::try_from(value).ok())
                    .ok_or_else(|| format!("参数字 {index} 不是 32 位无符号整数"))?;
            }
            if document["profile_crc32"].as_u64() != Some(u64::from(profile_crc(&profile))) {
                return Err("参数文件 CRC 不一致，请重新导出".into());
            }
            profile
        }
        _ => return Err(format!("不支持参数文件 v{version}")),
    };
    check_words(&after)?;
    if live[W_FLAGS] & HAS_ENC != 0 && after[W_FLAGS] & HAS_ENC == 0 {
        return Err("未标定的备份无法覆盖已有编码器标定".into());
    }
    check_inner_loop(info, &after)?;
    Ok((version, after))
}

fn check_inner_loop(info: &Info, profile: &Words) -> Result<(), String> {
    if !info.current_loop && profile[W_FLAGS] & (HAS_CURRENT | HAS_PID) != 0 {
        return Err("请将目标节点切换为电流内环，再导入已整定的参数".into());
    }
    Ok(())
}

fn legacy_gains(document: &Value, info: &Info, live: &Words) -> Result<Words, String> {
    if document["board"].as_str() != Some(board_name(info.board).as_str())
        || !document["gear_ratio"]
            .as_f64()
            .is_some_and(|ratio| (ratio - info.gear).abs() < 0.0005)
    {
        return Err("旧版文件的板型或减速比与目标节点不匹配".into());
    }
    if document["operating_inner_loop"].as_str() != Some("current")
        || !info.current_loop
        || live[W_FLAGS] & (HAS_ENC | HAS_CURRENT | HAS_PID) != HAS_ENC | HAS_CURRENT | HAS_PID
        || document["velocity_pi"]["autotuned"].as_bool() != Some(true)
        || document["position_pid"]["autotuned"].as_bool() != Some(true)
    {
        return Err("旧版文件仅能恢复已使用电流内环完成整定的速度环、位置环增益".into());
    }
    let [poles, encoder_direction, torque_direction, _] = live[W_ENC].to_le_bytes();
    let encoder = &document["encoder"];
    if encoder["pole_pairs"].as_u64() != Some(u64::from(poles))
        || encoder["encoder_direction"].as_i64() != Some(i64::from(encoder_direction as i8))
        || encoder["torque_direction"].as_i64() != Some(i64::from(torque_direction as i8))
        || encoder["vernier_offset_turns"].is_number() != (live[W_FLAGS] & HAS_AUX != 0)
    {
        return Err("旧版文件的编码器标定方向、极对数或游标配置与目标节点不匹配".into());
    }
    let mut next = *live;
    for (group, field, index) in [
        ("velocity_pi", "kp", W_VEL_KP),
        ("velocity_pi", "ki", W_VEL_KI),
        ("position_pid", "kp", W_POS_KP),
        ("position_pid", "ki", W_POS_KI),
        ("position_pid", "kd", W_POS_KD),
    ] {
        let gain = document[group][field]
            .as_f64()
            .map(|value| value as f32)
            .filter(|value| value.is_finite() && *value >= 0.0)
            .ok_or_else(|| format!("旧版文件增益 {group}.{field} 无效"))?;
        next[index] = gain.to_bits();
    }
    let effective_kp = document["position_velocity_kp"]
        .as_f64()
        .map(|value| value as f32)
        .ok_or("旧版文件缺少位置模式下的速度 Kp")?;
    let velocity_kp = f32::from_bits(next[W_VEL_KP]);
    if effective_kp != velocity_kp && effective_kp != velocity_kp * 0.5 {
        return Err("旧版文件位置模式下的速度 Kp 与速度环参数不一致".into());
    }
    if velocity_kp != 0.0 && (effective_kp != velocity_kp) != (live[W_FLAGS] & HALF_POSITION_P != 0)
    {
        return Err("旧版文件的位置模式速度增益比例与目标节点不一致".into());
    }
    Ok(next)
}

fn describe_changes(before: &Words, after: &Words) -> Vec<ParameterDifference> {
    let mut differences = Vec::new();
    let mut covered = [false; WORDS];
    for (name, index, unit) in [
        ("相电阻 Rs", W_RS, "Ω"),
        ("d 轴电感", W_LD, "H"),
        ("q 轴电感", W_LQ, "H"),
        ("电流环 Kp", W_CUR_KP, ""),
        ("电流环 Ki", W_CUR_KI, ""),
        ("电角度零偏", W_OFFSET, "rad"),
        ("速度环 Kp", W_VEL_KP, ""),
        ("速度环 Ki", W_VEL_KI, ""),
        ("位置环 Kp", W_POS_KP, ""),
        ("位置环 Ki", W_POS_KI, ""),
        ("位置环 Kd", W_POS_KD, ""),
        ("转矩常数", W_KT, "N·m/A"),
        ("转动惯量", W_J, "kg·m²"),
        ("运控 Kp", W_MIT_KP, ""),
        ("运控 Kd", W_MIT_KD, ""),
    ] {
        covered[index] = true;
        if before[index] != after[index] {
            let display = |word| format!("{:.6e} {unit}", f32::from_bits(word));
            differences.push(ParameterDifference {
                name,
                current: display(before[index]),
                imported: display(after[index]),
            });
        }
    }
    for (name, index, flag) in [
        ("齿槽补偿", W_FLAGS, HAS_COG),
        ("摩擦前馈", W_FLAGS, yfoc_protocol::profile::HAS_FRICTION),
    ] {
        if (before[index] ^ after[index]) & flag != 0 {
            let display = |word| if word & flag != 0 { "启用" } else { "关闭" };
            differences.push(ParameterDifference {
                name,
                current: display(before[index]).into(),
                imported: display(after[index]).into(),
            });
        }
    }
    for (name, range) in [
        ("参数标志", W_FLAGS..W_FLAGS + 1),
        ("编码器方向与极对数", W_ENC..W_ENC + 1),
        ("二阶编码器补偿", W_SIN2..TABLE),
        ("齿槽电流表", TABLE..TABLE_END),
        ("机械模型、前馈与陷波", TABLE_END..W_ECC),
        ("编码器偏心表", W_ECC..WORDS),
    ] {
        let changed = range
            .filter(|&i| !covered[i] && before[i] != after[i])
            .count();
        if changed != 0 {
            differences.push(ParameterDifference {
                name,
                current: "设备记录".into(),
                imported: format!("更新 {changed} 字"),
            });
        }
    }
    differences
}

pub(super) fn preview(
    path: PathBuf,
    node: u8,
    info: &Info,
    before: Words,
) -> Result<ImportPreview, String> {
    let file =
        fs::File::open(&path).map_err(|error| format!("无法打开 {}：{error}", path.display()))?;
    let mut bytes = Vec::new();
    file.take(MAX_FILE_BYTES + 1)
        .read_to_end(&mut bytes)
        .map_err(|error| error.to_string())?;
    if bytes.len() as u64 > MAX_FILE_BYTES {
        return Err("参数文件超过 128 KiB".into());
    }
    let bytes = bytes.strip_prefix(b"\xef\xbb\xbf").unwrap_or(&bytes);
    let document: Value =
        serde_json::from_slice(bytes).map_err(|error| format!("参数 JSON 无效：{error}"))?;
    let (version, after) = parse_profile(&document, info, &before)?;
    Ok(ImportPreview {
        path,
        version,
        node,
        board: info.board,
        board_name: board_name(info.board),
        geometry: info.geometry(),
        changed_words: before.iter().zip(&after).filter(|(a, b)| a != b).count(),
        differences: describe_changes(&before, &after),
        before,
        after,
    })
}

pub(super) fn apply(
    link: &mut Link<'_>,
    info: &Info,
    live: &Words,
    preview: ImportPreview,
    root: &Path,
    progress: &mut dyn FnMut(String),
) -> Result<(Words, PathBuf), String> {
    if link.node != preview.node
        || info.board != preview.board
        || info.geometry() != preview.geometry
        || *live != preview.before
    {
        return Err("目标节点或当前参数已变化，请重新导入并核对差异".into());
    }
    if preview.after == *live {
        return Err("文件参数与当前参数一致".into());
    }
    check_inner_loop(info, &preview.after)?;

    progress("正在备份导入前的设备参数".into());
    let zero = link.info_page(INFO_PAGE_ZERO)?;
    let zero_motor_rad = f32::from_le_bytes(zero[..4].try_into().expect("four bytes"));
    fs::create_dir_all(root)
        .map_err(|error| format!("无法创建备份目录 {}：{error}", root.display()))?;
    let stamp = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap_or_default()
        .as_nanos();
    let path = root.join(format!("node{}-before-import-{stamp}.json", link.node));
    let bytes = export_json(link.node, info, live, zero_motor_rad)?;
    let mut backup = OpenOptions::new()
        .write(true)
        .create_new(true)
        .open(&path)
        .map_err(|error| format!("无法创建备份 {}：{error}", path.display()))?;
    backup
        .write_all(&bytes)
        .and_then(|_| backup.sync_all())
        .map_err(|error| format!("无法写入备份 {}：{error}", path.display()))?;

    progress("正在暂存导入参数".into());
    link.stage(live, &preview.after)?;
    if link.read_staged()? != preview.after {
        return Err("导入参数暂存回读不一致，未提交 Flash".into());
    }
    progress("正在写入 Flash 并完整回读".into());
    link.commit_exact(live, &preview.after)
        .map_err(|error| format!("{error}。导入前备份：{}", path.display()))?;
    Ok((preview.after, path))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn motor() -> (Info, Words) {
        let info = Info {
            board: BOARD_YH_ESC_G4,
            limits: TrialLimits::for_board(BOARD_YH_ESC_G4),
            calibrated: true,
            dual: false,
            current_loop: true,
            pole_hint: 14,
            teeth: [0; 2],
            cpr: 16384.0,
            aux_dir: 0.0,
            aux_tol: 0.0,
            gear: 8.0,
            vbus: 24.0,
            kt: 0.0,
            stored_flags: 0,
            abs_unknown: false,
        };
        let mut words: Words = [0; WORDS];
        words[W_FLAGS] = HAS_ENC | HAS_RL | HAS_CURRENT | HAS_PID;
        words[W_ENC] = u32::from_le_bytes([14, 1, 255, 0]);
        words[W_VEL_KP] = 0.1f32.to_bits();
        (info, words)
    }

    #[test]
    fn legacy_recovery_copies_only_outer_gains() {
        let (info, live) = motor();
        let mut source = live;
        source[W_VEL_KP] = 0.25f32.to_bits();
        source[W_CUR_KP] = 1.5f32.to_bits();
        source[W_OFFSET] = 0.75f32.to_bits();
        let mut document: Value =
            serde_json::from_slice(&export_json(1, &info, &source, 100.0).unwrap()).unwrap();
        document["version"] = json!(2);
        let (version, restored) = parse_profile(&document, &info, &live).unwrap();
        let mut expected = live;
        expected[W_VEL_KP] = source[W_VEL_KP];
        assert_eq!(version, 2);
        assert_eq!(restored, expected);
        document["encoder"]["torque_direction"] = json!(1);
        assert!(parse_profile(&document, &info, &live).is_err());
    }

    #[test]
    fn full_profile_rejects_corruption_and_device_configuration_mismatch() {
        let (info, live) = motor();
        let bytes = export_json(1, &info, &live, 0.0).unwrap();
        let mut document: Value = serde_json::from_slice(&bytes).unwrap();
        document["profile_words"][W_VEL_KP] = json!(0);
        assert!(parse_profile(&document, &info, &live)
            .unwrap_err()
            .contains("CRC"));
        let mut document: Value = serde_json::from_slice(&bytes).unwrap();
        document["device_configuration"]["encoder_cpr"] = json!(65536);
        assert!(parse_profile(&document, &info, &live)
            .unwrap_err()
            .contains("不匹配"));
    }
}
