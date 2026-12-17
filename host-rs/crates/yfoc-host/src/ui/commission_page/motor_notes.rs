//! 各型号电机在校准、重算外环前需要核对的要点。

use eframe::egui::{self, Color32, CornerRadius, Frame, Margin, RichText, Ui};

use crate::theme::{self, FIELD, MUTED, STROKE, TEXT, YELLOW};

/** @brief 单个型号的校准提示。 */
pub(super) struct MotorNote {
    /** @brief 设备上报的板卡名。 */
    board: &'static str,
    /** @brief 同一板卡上靠减速比区分型号；为空表示该板卡只配一种电机。 */
    gear: Option<f64>,
    pub model: &'static str,
    pub profile: &'static str,
    /** @brief 实测得出的速度环自然频率，Hz。为空表示用固件自动策略。 */
    pub wn_hz: Option<f32>,
    pub bandwidth: &'static str,
    pub cautions: &'static [&'static str],
}

const NOTES: &[MotorNote] = &[
    MotorNote {
        board: "YH_JM",
        gear: Some(7.75),
        model: "YH-JM-6012",
        profile: "14 对极 · 减速比 7.75 · 仅电机侧编码器 · 额定 12 A / 18 rad/s",
        wn_hz: Some(24.0),
        bandwidth: "默认 24 Hz。速度反馈来自 200 Hz 编码器 PLL，实测超过 32 Hz 时正向出现约 25 Hz 持续振荡；24 Hz 仅一次过冲后跟随指令。",
        cautions: &[
            "指令电流上限 20 A；起转电流约 0.5–0.8 A，库仑摩擦约 0.15 A。",
            "辨识超速保护以 18 rad/s 为基准。",
            "单编码器方案，掉电后不保留多圈位置。",
            "惯量激励已改为从 0.02 A 爬升，新旧参数的惯量与速度 PI 不宜混用。",
        ],
    },
    MotorNote {
        board: "YH_JM",
        gear: Some(8.0),
        model: "YH_JM · WK4310",
        profile: "14 对极 · 减速比 8 · 双编码器游标 30/31 · 持续电流基准 1.7 A / 36 rad/s",
        wn_hz: None,
        bandwidth: "使用自动频率（≤40 Hz）。转子惯量小，不建议手动上调。",
        cautions: &[
            "短时 Iq 上限 3.2 A，热降额后 1.7 A。惯量激励从 0.02 A 爬升，上限 0.70 A。",
            "辨识惯量接近 0 表明加速段已超速，该次结果不应保存。",
            "默认相电阻 3.01 Ω，相电感 0.45 mH。板温无法反映绕组温度，峰值允许时长需单独验证。",
        ],
    },
    MotorNote {
        board: "YH_JM",
        gear: Some(6.0),
        model: "YH-JM-6006",
        profile: "14 对极 · 减速比 6 · 单编码器 · 额定 12 A / 30 rad/s",
        wn_hz: None,
        bandwidth: "使用自动频率（≤40 Hz），尚未做频率扫描验证。",
        cautions: &[
            "指令电流上限 20 A，辨识试验限流 6 A；相电阻低，电感测量按实测电阻限幅约 1 A。",
            "Kt 0.61 Nm/A 未实测，力矩换算与外环结果仅供参考，不作验收依据。",
            "曾出现各极对电角度零点不一致、磁链未测出，需复核磁链步骤结果。",
        ],
    },
    MotorNote {
        board: "YH_JM",
        gear: Some(10.0),
        model: "YH-JM-4310",
        profile: "14 对极 · 减速比 10 · 单编码器 · 额定 6 A / 24 rad/s",
        wn_hz: None,
        bandwidth: "使用自动频率（≤40 Hz），尚未做频率扫描验证。",
        cautions: &[
            "指令电流上限 12 A。",
            "Kt 0.78 Nm/A 未实测，校准结果不作验收依据。",
            "尚未完成整机一键校准，首次运行需全程监视。",
        ],
    },
    MotorNote {
        board: "YH_JM2",
        gear: Some(240.0 / 7.0),
        model: "YH_JM2",
        profile: "14 对极 · 总减速比 240/7（约 34.286）· 双编码器游标 30/31 · 额定 2.5 A / 25 rad/s",
        wn_hz: None,
        bandwidth: "使用自动频率（≤40 Hz）。更改减速比后需重新校准并核对输出轴位置。",
        cautions: &[
            "指令电流上限 5 A。",
            "默认相电阻 0.65 Ω。上电定圈范围为输出轴零点两侧各约 163°，重启后核对位置。",
        ],
    },
];

/**
 * @brief 按设备上报的板卡名和减速比查找型号。
 *
 * 6012、6006、4310 与 WK4310 共用 YH_JM 驱动板，上报的板卡号相同，只能靠减速比区分。
 */
pub(super) fn lookup(board: &str, gear: f64) -> Option<&'static MotorNote> {
    NOTES.iter().find(|note| {
        note.board == board && note.gear.is_none_or(|ratio| (ratio - gear).abs() < 0.01)
    })
}

/** @brief 弹窗内的注意事项卡片。`identity` 为空表示尚未读到节点信息。 */
pub(super) fn show(ui: &mut Ui, identity: Option<(&str, f64)>) {
    Frame::new()
        .fill(FIELD)
        .stroke(egui::Stroke::new(1.0_f32, STROKE))
        .corner_radius(CornerRadius::same(8))
        .inner_margin(Margin::same(12))
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.spacing_mut().item_spacing.y = 4.0;
            let Some((board, gear)) = identity else {
                ui.label(RichText::new("尚未读取节点信息，无法匹配电机型号。").color(MUTED));
                return;
            };
            let Some(note) = lookup(board, gear) else {
                ui.label(RichText::new("未匹配到已知型号").font(theme::bold(14.0)).color(TEXT));
                ui.label(
                    RichText::new(format!(
                        "板卡 {board} · 减速比 {gear:.2}。按自动频率起步，留意电流与转速上限。"
                    ))
                    .size(12.5)
                    .color(MUTED),
                );
                return;
            };
            ui.label(RichText::new(note.model).font(theme::bold(14.0)).color(TEXT));
            ui.label(RichText::new(note.profile).size(12.0).color(MUTED));
            ui.add_space(4.0);
            row(ui, "带宽", note.bandwidth, TEXT);
            for caution in note.cautions {
                row(ui, "注意", caution, YELLOW);
            }
        });
}

#[cfg(test)]
mod tests {
    use super::lookup;

    #[test]
    fn yh_jm_motors_are_told_apart_by_gear() {
        let model = |board, gear| lookup(board, gear).map(|note| note.model);
        assert_eq!(model("YH_JM", 7.75), Some("YH-JM-6012"));
        assert_eq!(model("YH_JM", 8.0), Some("YH_JM · WK4310"));
        assert_eq!(model("YH_JM", 6.0), Some("YH-JM-6006"));
        assert_eq!(model("YH_JM", 10.0), Some("YH-JM-4310"));
        assert_eq!(model("YH_JM2", 34.286), Some("YH_JM2"));
        assert_eq!(model("YH_JM2", 34.29), Some("YH_JM2"));
        assert_eq!(model("YH_JM2", 4.286), None);
        assert_eq!(model("YH_JM2", 31.0), None);
        assert_eq!(model("YH_JM", 5.0), None);
    }
}

fn row(ui: &mut Ui, tag: &str, text: &str, color: Color32) {
    ui.horizontal_top(|ui| {
        ui.spacing_mut().item_spacing.x = 8.0;
        ui.label(RichText::new(tag).size(11.5).color(color.gamma_multiply(0.85)));
        ui.add(egui::Label::new(RichText::new(text).size(12.5).color(TEXT)).wrap());
    });
}
