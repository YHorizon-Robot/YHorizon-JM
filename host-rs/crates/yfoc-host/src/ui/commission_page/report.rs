use std::time::Duration;

use eframe::egui::{self, Align, Color32, Layout, RichText, Stroke, Ui};
use egui_plot::{uniform_grid_spacer, Line, Plot};
use yfoc_protocol::profile::{
    COG_POINTS, EXT_MAGIC, HALF_POSITION_P, HAS_COG, HAS_CURRENT, HAS_ENC, HAS_FRICTION, HAS_PID,
    HAS_RL, WORDS, W_BW, W_ENC, W_EXT_MAGIC, W_FLAGS, W_J, W_KT, W_LD, W_LQ, W_POS_KP, W_PSI, W_RS,
    W_TABLE, W_VEL_KI, W_VEL_KP,
};

use crate::commission::{ImportPreview, OuterDesign, ResponseCurve, ResultView};
use crate::theme::{self, GREEN, MUTED, RED_HI, TEXT, YELLOW};

use super::{surface, Job};

pub(super) enum Icon {
    Calibrate,
    Check,
    Warning,
    Electrical,
    Mechanical,
    Control,
}

pub(super) fn icon(ui: &mut Ui, symbol: Icon, color: Color32, size: f32) {
    let (rect, _) = ui.allocate_exact_size(egui::Vec2::splat(size), egui::Sense::hover());
    let point = |x, y| rect.min + egui::vec2(x, y) * (size / 24.0);
    let stroke = Stroke::new(if size > 32.0 { 2.2_f32 } else { 1.6_f32 }, color);
    let painter = ui.painter();
    let path = |points: &[(f32, f32)]| {
        painter.add(egui::Shape::line(
            points.iter().map(|&(x, y)| point(x, y)).collect(),
            stroke,
        ));
    };
    let circle = |x, y, radius| {
        painter.circle_stroke(point(x, y), size * radius / 24.0, stroke);
    };
    match symbol {
        Icon::Calibrate => calibrate(painter, rect, color),
        Icon::Check => {
            circle(12.0, 12.0, 9.0);
            path(&[(7.5, 12.0), (10.5, 15.0), (16.5, 9.0)]);
        }
        Icon::Warning => {
            circle(12.0, 12.0, 9.0);
            path(&[(12.0, 7.0), (12.0, 12.5)]);
            painter.circle_filled(point(12.0, 16.0), 1.0, color);
        }
        Icon::Electrical => path(&[
            (13.0, 2.0),
            (4.0, 14.0),
            (10.5, 14.0),
            (10.0, 22.0),
            (20.0, 9.0),
            (13.0, 9.0),
            (13.0, 2.0),
        ]),
        Icon::Mechanical => {
            circle(12.0, 12.0, 8.0);
            circle(12.0, 12.0, 2.5);
            path(&[(12.0, 4.0), (12.0, 9.5)]);
            path(&[(5.1, 16.0), (9.8, 13.3)]);
            path(&[(18.9, 16.0), (14.2, 13.3)]);
        }
        Icon::Control => {
            path(&[(3.0, 4.0), (3.0, 20.0), (21.0, 20.0)]);
            path(&[
                (5.0, 16.0),
                (9.0, 16.0),
                (12.0, 7.0),
                (16.0, 12.0),
                (21.0, 8.0),
            ]);
        }
    }
}

/**
 * @brief 一键校准图标：浅色底盘上的表盘，已整定段为实色弧，指针停在目标刻度。
 *
 * 角度按屏幕坐标（y 向下）计，135° 为左下、270° 为正上、405° 为右下，底部留缺口。
 */
fn calibrate(painter: &egui::Painter, rect: egui::Rect, color: Color32) {
    let unit = rect.width() / 24.0;
    let center = rect.center() + egui::vec2(0.0, 0.6 * unit);
    let polar = |degrees: f32, radius: f32| {
        let angle = degrees.to_radians();
        center + egui::vec2(angle.cos(), angle.sin()) * radius * unit
    };
    let arc = |from: f32, to: f32, radius: f32, stroke: Stroke| {
        let steps = ((to - from).abs() / 6.0).ceil().max(2.0) as usize;
        let points = (0..=steps)
            .map(|i| polar(from + (to - from) * i as f32 / steps as f32, radius))
            .collect();
        painter.add(egui::Shape::line(points, stroke));
    };
    let width = (1.9 * unit).max(2.0);
    let needle = 320.0;

    painter.circle_filled(rect.center(), 11.8 * unit, color.gamma_multiply(0.12));
    painter.circle_stroke(
        rect.center(),
        11.8 * unit,
        Stroke::new(1.0_f32, color.gamma_multiply(0.28)),
    );
    arc(needle, 405.0, 7.6, Stroke::new(width, color.gamma_multiply(0.25)));
    arc(135.0, needle, 7.6, Stroke::new(width, color));
    for degrees in [135.0, 202.5, 270.0, 337.5, 405.0] {
        let tint = if degrees <= needle { color } else { color.gamma_multiply(0.4) };
        painter.line_segment(
            [polar(degrees, 4.4), polar(degrees, 5.4)],
            Stroke::new(0.9 * unit, tint),
        );
    }
    painter.line_segment(
        [polar(needle + 180.0, 1.4), polar(needle, 6.0)],
        Stroke::new(1.4 * unit, color),
    );
    painter.circle_filled(center, 1.7 * unit, color);
    painter.circle_filled(center, 0.7 * unit, theme::CARD);
}

pub(super) fn duration(elapsed: Duration) -> String {
    let secs = elapsed.as_secs();
    if secs >= 60 {
        format!("{} 分 {:02} 秒", secs / 60, secs % 60)
    } else {
        format!("{secs} 秒")
    }
}

#[derive(Default)]
pub(super) struct Controls {
    pub restart: bool,
    pub save: bool,
}

pub(super) fn show(
    ui: &mut Ui,
    node: u8,
    job: Job,
    result: &ResultView,
    elapsed: Option<Duration>,
    original_summary: Option<&str>,
    outer_design: Option<OuterDesign>,
    connected: bool,
) -> Controls {
    surface(22)
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let candidate = result.candidate.as_ref();
            let title = if job == Job::Outer {
                "外环重算报告"
            } else {
                "校准报告"
            };
            let (status, tint) = if candidate.is_some() {
                ("候选参数 · 待保存", YELLOW)
            } else {
                ("已写入 Flash · 回读一致", GREEN)
            };
            let mut controls = Controls::default();
            ui.horizontal_wrapped(|ui| {
                icon(
                    ui,
                    if candidate.is_some() {
                        Icon::Warning
                    } else {
                        Icon::Check
                    },
                    tint,
                    32.0,
                );
                ui.vertical(|ui| {
                    ui.spacing_mut().item_spacing.y = 3.0;
                    ui.label(RichText::new(title).font(theme::bold(24.0)));
                    let mut metadata = format!("节点 {node:02}  ·  {}", result.board_name);
                    if let Some(elapsed) = elapsed {
                        metadata.push_str(&format!("  ·  用时 {}", duration(elapsed)));
                    }
                    ui.label(RichText::new(metadata).color(MUTED));
                });
                if ui.available_width() >= 300.0 {
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        report_buttons(ui, &mut controls, connected, candidate.is_some());
                    });
                } else {
                    ui.end_row();
                    report_buttons(ui, &mut controls, connected, candidate.is_some());
                }
            });
            ui.add_space(4.0);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new(status).color(tint).font(theme::bold(14.0)));
                if let Some(design) = outer_design {
                    ui.separator();
                    let requested = design
                        .requested_hz
                        .map_or_else(|| "自动".into(), |hz| format!("{hz:.1} Hz"));
                    ui.label(format!(
                        "速度环自然频率 · 请求 {requested} · 设计 {:.1} Hz",
                        design.designed_hz
                    ))
                    .on_hover_text("设计值来自固件整定器，已计入电流环带宽比例和增益限制。");
                }
            });
            ui.add_space(10.0);
            ui.separator();
            ui.add_space(8.0);

            if ui.available_width() >= 660.0 {
                ui.scope(|ui| {
                    let spacing = ui.spacing().item_spacing.x;
                    ui.spacing_mut().item_spacing.x = 28.0;
                    ui.columns(3, |columns| {
                        for column in columns.iter_mut() {
                            column.spacing_mut().item_spacing.x = spacing;
                        }
                        electrical(&mut columns[0], &result.profile);
                        mechanical(&mut columns[1], &result.profile);
                        control(&mut columns[2], &result.profile);
                    });
                });
            } else {
                electrical(ui, &result.profile);
                ui.add_space(8.0);
                mechanical(ui, &result.profile);
                ui.add_space(8.0);
                control(ui, &result.profile);
            }
            if result.profile[W_FLAGS] & HAS_COG != 0 {
                ui.add_space(12.0);
                ui.separator();
                ui.add_space(6.0);
                cogging_plot(ui, &result.profile);
            }
            if !result.responses.is_empty() {
                ui.collapsing("电流环闭环 Bode 图", |ui| {
                    bode_plot(ui, &result.responses)
                });
            }
            ui.add_space(8.0);
            ui.collapsing("试验详情", |ui| {
                ui.label(result.summary.as_str());
                if let Some(summary) = original_summary {
                    ui.label(summary);
                }
                if result.profile[W_FLAGS] & HALF_POSITION_P != 0 {
                    ui.label("位置模式内层速度 Kp 为速度模式读数的 50%，Ki 不变。");
                }
                let friction = if result.profile[W_FLAGS] & HAS_FRICTION != 0 {
                    "已启用"
                } else {
                    "未启用"
                };
                ui.label(format!("摩擦前馈{friction}。"));
                ui.label("更换电机、编码器或减速器后，请重新校准。");
            });
            controls
        })
        .inner
}

fn report_buttons(ui: &mut Ui, controls: &mut Controls, connected: bool, candidate: bool) {
    if candidate {
        controls.save = theme::primary(ui, connected, "保存并回读")
            .on_disabled_hover_text("请先连接 CAN")
            .clicked();
    }
    controls.restart = ui
        .add_enabled(connected, egui::Button::new("重新校准"))
        .on_disabled_hover_text("请先连接 CAN")
        .clicked();
}

pub(super) fn feedback(ui: &mut Ui, job: Job, result: &Result<ResultView, String>) {
    surface(14).show(ui, |ui| {
        ui.set_width(ui.available_width());
        match result {
            Ok(result) if job == Job::Inspect => {
                icon_heading(ui, Icon::Check, GREEN, "已读取节点");
                ui.horizontal_wrapped(|ui| {
                    ui.spacing_mut().item_spacing.x = 18.0;
                    ui.label(format!("母线 {:.2} V", result.bus_voltage));
                    ui.label(format!("减速比 {}", result.gear_ratio));
                    ui.label(if result.calibrated {
                        "已有电角度标定"
                    } else {
                        "等待电角度标定"
                    });
                    ui.collapsing("节点详情", |ui| {
                        ui.label(&result.summary);
                    });
                });
            }
            Ok(result) => {
                icon_heading(
                    ui,
                    Icon::Check,
                    GREEN,
                    match job {
                        Job::Export => "参数已导出",
                        Job::Import => "参数已导入 · Flash 回读一致",
                        _ => "齿槽补偿已关闭",
                    },
                );
                ui.collapsing("详情", |ui| {
                    ui.label(&result.summary);
                });
            }
            Err(error) => {
                icon_heading(ui, Icon::Warning, RED_HI, job.incomplete());
                ui.label(
                    error
                        .lines()
                        .next()
                        .unwrap_or(error)
                        .split('；')
                        .next()
                        .unwrap_or(error),
                );
                ui.collapsing("诊断详情", |ui| {
                    ui.label(error);
                });
            }
        }
    });
}

pub(super) fn import_preview(ui: &mut Ui, preview: &ImportPreview, connected: bool) -> bool {
    surface(22)
        .show(ui, |ui| {
            ui.set_width(ui.available_width());
            let proceed = ui
                .horizontal_wrapped(|ui| {
                    icon(ui, Icon::Control, MUTED, 28.0);
                    ui.label(RichText::new("参数导入预览").font(theme::bold(24.0)));
                    ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                        theme::primary(ui, connected && preview.changed_words != 0, "继续导入")
                            .clicked()
                    })
                    .inner
                })
                .inner;
            ui.label(
                RichText::new(format!(
                    "节点 {:02}  ·  {}  ·  文件 v{}",
                    preview.node(),
                    preview.board_name,
                    preview.version
                ))
                .color(MUTED),
            );
            if let Some(name) = preview.path.file_name() {
                ui.label(RichText::new(name.to_string_lossy()).color(MUTED))
                    .on_hover_text(preview.path.display().to_string());
            }
            if preview.version == 2 {
                ui.colored_label(YELLOW, "旧版文件仅恢复速度环和位置环增益。");
            }
            ui.label("机械零点和 ADC 电流零偏沿用目标电机当前值。");
            if preview.changed_words == 0 {
                ui.add_space(8.0);
                icon_heading(ui, Icon::Check, GREEN, "文件参数与当前参数一致");
                return false;
            }
            ui.add_space(8.0);
            ui.separator();
            ui.label(
                RichText::new(format!("{} 字将更新", preview.changed_words))
                    .font(theme::bold(15.0)),
            );
            egui::Grid::new("import_differences")
                .num_columns(3)
                .spacing([26.0, 8.0])
                .striped(true)
                .show(ui, |ui| {
                    for title in ["参数", "当前", "导入后"] {
                        ui.label(RichText::new(title).color(MUTED));
                    }
                    ui.end_row();
                    for difference in &preview.differences {
                        ui.label(difference.name);
                        ui.monospace(&difference.current);
                        ui.monospace(&difference.imported);
                        ui.end_row();
                    }
                });
            proceed
        })
        .inner
}

fn icon_heading(ui: &mut Ui, symbol: Icon, color: Color32, title: &str) {
    ui.horizontal(|ui| {
        icon(ui, symbol, color, 20.0);
        ui.label(RichText::new(title).font(theme::bold(15.0)));
    });
}

fn metric(ui: &mut Ui, label: &str, value: Option<String>) {
    ui.horizontal(|ui| {
        ui.label(RichText::new(label).color(MUTED));
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            ui.label(
                RichText::new(value.as_deref().unwrap_or("—"))
                    .monospace()
                    .color(TEXT),
            );
        });
    });
}

fn value(profile: &[u32; WORDS], index: usize, valid: bool) -> Option<f32> {
    let number = f32::from_bits(profile[index]);
    (valid && number.is_finite()).then_some(number)
}

fn electrical(ui: &mut Ui, profile: &[u32; WORDS]) {
    icon_heading(ui, Icon::Electrical, MUTED, "电气参数");
    let rl = profile[W_FLAGS] & HAS_RL != 0;
    let bandwidth = profile[W_FLAGS] & HAS_CURRENT != 0 && profile[W_EXT_MAGIC] == EXT_MAGIC;
    metric(
        ui,
        "相电阻 Rs",
        value(profile, W_RS, rl).map(|v| format!("{v:.4} Ω")),
    );
    metric(
        ui,
        "d 轴电感",
        value(profile, W_LD, rl).map(|v| format!("{:.3} mH", v * 1e3)),
    );
    metric(
        ui,
        "q 轴电感",
        value(profile, W_LQ, rl).map(|v| format!("{:.3} mH", v * 1e3)),
    );
    metric(
        ui,
        "电流环带宽",
        value(profile, W_BW, bandwidth).map(|v| format!("{v:.0} Hz")),
    );
}

fn mechanical(ui: &mut Ui, profile: &[u32; WORDS]) {
    icon_heading(ui, Icon::Mechanical, MUTED, "电机与编码器");
    let ext = profile[W_EXT_MAGIC] == EXT_MAGIC;
    let poles = profile[W_ENC].to_le_bytes()[0];
    metric(
        ui,
        "极对数",
        (profile[W_FLAGS] & HAS_ENC != 0 && poles > 0).then(|| poles.to_string()),
    );
    metric(
        ui,
        "永磁磁链",
        value(profile, W_PSI, ext).map(|v| format!("{:.3} mWb", v * 1e3)),
    );
    metric(
        ui,
        "转矩常数",
        value(profile, W_KT, ext).map(|v| format!("{v:.4} N·m/A")),
    );
    metric(
        ui,
        "转动惯量",
        value(profile, W_J, ext).map(|v| format!("{v:.3e} kg·m²")),
    );
}

fn control(ui: &mut Ui, profile: &[u32; WORDS]) {
    icon_heading(ui, Icon::Control, MUTED, "控制与补偿");
    let pid = profile[W_FLAGS] & HAS_PID != 0;
    metric(
        ui,
        "速度环 Kp",
        value(profile, W_VEL_KP, pid).map(|v| format!("{v:.5}")),
    );
    metric(
        ui,
        "速度环 Ki",
        value(profile, W_VEL_KI, pid).map(|v| format!("{v:.5}")),
    );
    metric(
        ui,
        "位置环 Kp",
        value(profile, W_POS_KP, pid).map(|v| format!("{v:.3}")),
    );
    let cog = if profile[W_FLAGS] & HAS_COG != 0 {
        "启用"
    } else {
        "关闭"
    };
    metric(ui, "齿槽补偿", Some(cog.into()));
}

fn cogging_points(profile: &[u32; WORDS]) -> Vec<[f64; 2]> {
    // Each word carries two signed mA samples. Repeat the first bin at 360°.
    (0..=COG_POINTS)
        .map(|index| {
            let bin = index % COG_POINTS;
            let packed = profile[W_TABLE + bin / 2];
            let milliamps = (packed >> (16 * (bin % 2))) as i16;
            [
                index as f64 * 360.0 / COG_POINTS as f64,
                f64::from(milliamps),
            ]
        })
        .collect()
}

fn cogging_plot(ui: &mut Ui, profile: &[u32; WORDS]) {
    ui.label(RichText::new("齿槽补偿电流").font(theme::bold(15.0)))
        .on_hover_text("校准参数表中的 Iq 前馈电流，按电机轴机械角显示。");
    let points = cogging_points(profile);
    let peak = points.iter().map(|p| p[1].abs()).fold(2.0_f64, f64::max);
    let target_step = peak * 0.5;
    let quantum = 10f64.powf(target_step.log10().floor());
    let step = (target_step / quantum).ceil() * quantum;
    Plot::new("commission_cogging")
        .height(180.0)
        .x_axis_label("电机轴机械角 (°)")
        .y_axis_label("Iq (mA)")
        .y_axis_min_width(42.0)
        .x_grid_spacer(uniform_grid_spacer(|_| [45.0, 90.0, 360.0]))
        .y_grid_spacer(uniform_grid_spacer(move |_| [step, step * 2.0, step * 4.0]))
        .include_y(-step)
        .include_y(step)
        .allow_zoom(false)
        .allow_drag(false)
        .allow_scroll(false)
        .allow_boxed_zoom(false)
        .label_formatter(|_, p| format!("{:.1}°   {:+.0} mA", p.x, p.y))
        .show(ui, |plot| {
            plot.line(Line::new("齿槽补偿", points).color(RED_HI).width(1.8_f32));
        });
}

// Store log10(Hz) as the plot coordinate; labels and tooltips stay in Hz.
fn bode_points(curve: &ResponseCurve) -> Vec<[f64; 3]> {
    let mut points: Vec<_> = curve
        .points
        .iter()
        .filter(|(hz, db, deg)| *hz > 0 && db.is_finite() && deg.is_finite())
        .map(|&(hz, db, deg)| [f64::from(hz).log10(), db, deg])
        .collect();
    points.sort_by(|a, b| a[0].total_cmp(&b[0]));
    points.dedup_by(|a, b| a[0] == b[0]);
    points
}

fn bode_plot(ui: &mut egui::Ui, curves: &[ResponseCurve]) {
    use egui_plot::{GridMark, Line, LineStyle, MarkerShape, Plot, Points};
    let mut series = Vec::new();
    ui.horizontal_wrapped(|ui| {
        for curve in curves {
            let points = bode_points(curve);
            if points.len() < 2 {
                ui.colored_label(
                    YELLOW,
                    format!("{} 轴有效频点不足 2 个，无法绘图。", curve.axis),
                );
                continue;
            }
            let (color, style, marker, label) = if curve.axis == "d" {
                (GREEN, LineStyle::Solid, MarkerShape::Circle, "d 轴 · 实线")
            } else {
                (
                    YELLOW,
                    LineStyle::dashed_dense(),
                    MarkerShape::Diamond,
                    "q 轴 · 虚线",
                )
            };
            ui.colored_label(color, format!("{label}（{} 点）", points.len()));
            series.push((curve.axis, points, color, style, marker));
        }
    });
    if series.is_empty() {
        return;
    }
    ui.colored_label(
        MUTED,
        "由双向电流阶跃估算。悬停查看频点，连线仅供参考。闭环相位不能直接作为开环相位裕度。",
    );
    let shared = ui.id().with("current_loop_bode");
    let mut ticks: Vec<_> = series
        .iter()
        .flat_map(|s| s.1.iter().map(|p| p[0]))
        .collect();
    ticks.sort_by(f64::total_cmp);
    ticks.dedup();
    let spacing = (ticks.last().unwrap() - ticks[0]) * 46.0
        / f64::from((ui.available_width() - 68.0).max(92.0));
    let mut last = f64::NEG_INFINITY;
    ticks.retain(|&x| {
        if x - last < spacing {
            return false;
        }
        last = x;
        true
    });
    for (col, title, unit) in [(1, "幅值 (dB)", "dB"), (2, "相位 (°)", "°")] {
        let mut plot = Plot::new(shared.with(col))
            .height(166.0)
            .link_axis(shared, [true, false])
            .link_cursor(shared, [true, false])
            .allow_zoom(false)
            .allow_boxed_zoom(false)
            .allow_drag(false)
            .allow_scroll(false)
            .include_y(0.0)
            .y_axis_min_width(68.0)
            .y_axis_label(title)
            .x_grid_spacer(|_| {
                ticks
                    .iter()
                    .map(|&value| GridMark {
                        value,
                        step_size: spacing,
                    })
                    .collect()
            })
            .x_axis_formatter(|tick, _| format!("{:.0}", 10f64.powf(tick.value)))
            .label_formatter(move |axis, point| {
                if axis.is_empty() {
                    return String::new();
                }
                format!(
                    "{axis} 轴   {:.0} Hz    {:.2} {unit}",
                    10f64.powf(point.x),
                    point.y
                )
            });
        if col == 2 {
            plot = plot.x_axis_label("频率 (Hz，对数刻度)");
        }
        plot.show(ui, |chart| {
            for (axis, points, color, style, marker) in &series {
                let xy: Vec<_> = points.iter().map(|p| [p[0], p[col]]).collect();
                chart.line(
                    Line::new(format!("{axis}-line"), xy.clone())
                        .color(*color)
                        .style(*style)
                        .allow_hover(false),
                );
                chart.points(
                    Points::new(*axis, xy)
                        .shape(*marker)
                        .radius(3.5_f32)
                        .color(*color),
                );
            }
        });
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cogging_table_preserves_signed_current_and_wraps_at_one_turn() {
        let mut profile = [0; WORDS];
        profile[W_TABLE] = u32::from(15u16) << 16 | u32::from((-60i16) as u16);
        let points = cogging_points(&profile);
        assert_eq!(points[0], [0.0, -60.0]);
        assert_eq!(points[1], [360.0 / COG_POINTS as f64, 15.0]);
        assert_eq!(points[COG_POINTS], [360.0, -60.0]);
    }

    #[test]
    fn bode_filters_invalid_samples_and_uses_one_point_per_log_frequency() {
        let curve = ResponseCurve {
            axis: "d",
            points: vec![
                (100, -4.0, -45.0),
                (0, 0.0, 0.0),
                (50, f64::NAN, 1.0),
                (80, 0.0, f64::INFINITY),
                (10, 0.2, -10.0),
                (10, 0.3, -10.0),
            ],
        };
        assert_eq!(bode_points(&curve), [[1.0, 0.2, -10.0], [2.0, -4.0, -45.0]]);
    }
}
