use std::time::Duration;

use eframe::egui::{self, Align, Color32, Frame, Layout, Margin, RichText, Ui};
use yfoc_protocol::profile::HAS_COG;

use crate::commission::{Action, Candidate, EncoderExcitation, ImportPreview, OuterDesign, Step};
use crate::session::Snapshot;
use crate::theme::{self, MUTED, RED_HI, TEXT, YELLOW};
use crate::worker::CommissionView;

use super::HostApp;

mod motor_notes;
mod report;

const WORKSPACE_WIDTH: f32 = 968.0;
const PIPELINE_HELP: &str =
    "依次测量电流零偏、电阻电感、电流环、编码器、磁链、惯量摩擦、外环及齿槽补偿。";
const FIXTURE: &str = "我已固定电机、卸除负载，并确认输出轴可连续正反转且周围无干涉。";
/** @brief 固件自动策略的速度环自然频率上限，Hz，与 App/pipeline.c 的 PIPE_WN_CAP_HZ 一致。 */
const AUTO_WN_CAP_HZ: f32 = 40.0;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Job {
    Inspect,
    Auto,
    Outer,
    Export,
    PreviewImport,
    Import,
    Save,
    DisableCog,
}

impl Job {
    fn running(self) -> &'static str {
        match self {
            Self::Inspect => "正在读取节点",
            Self::Auto => "正在校准",
            Self::Outer => "正在重算外环",
            Self::Export => "正在导出参数",
            Self::PreviewImport => "正在校验导入文件",
            Self::Import => "正在导入参数",
            Self::Save => "正在保存并回读",
            Self::DisableCog => "正在关闭齿槽补偿",
        }
    }

    fn incomplete(self) -> &'static str {
        match self {
            Self::Inspect => "读取节点未完成",
            Self::Auto => "校准未完成",
            Self::Outer => "外环重算未完成",
            Self::Export => "参数导出未完成",
            Self::PreviewImport => "无法预览导入",
            Self::Import => "导入未确认",
            Self::Save => "保存结果待确认",
            Self::DisableCog => "齿槽补偿状态待确认",
        }
    }
}

enum Dialog {
    Auto {
        fixed: bool,
        auto_save: bool,
        manual_frequency: bool,
        hz: f32,
    },
    Outer {
        fixed: bool,
    },
    Save(Candidate),
    Import {
        preview: Box<ImportPreview>,
        same_motor: bool,
    },
    DisableCog,
}

/** @brief 读取节点完成后要接着打开的确认弹窗。 */
#[derive(Clone, Copy, PartialEq, Eq)]
enum AfterInspect {
    Auto,
    Outer,
}

enum DialogOutcome {
    Pending,
    Cancel,
    Submit(Job, Action, bool),
}

pub(super) struct Pane {
    node: u8,
    dialog: Option<Dialog>,
    job: Option<Job>,
    before_save: Option<SavedReport>,
    outer_frequency_available: Option<bool>,
    /** @brief 当前节点上报的板卡名与减速比，用于匹配电机注意事项。 */
    motor: Option<(String, f64)>,
    after_inspect: Option<AfterInspect>,
    stopping: bool,
    wn_hz: f32,
    rescan_cog: bool,
}

struct SavedReport {
    job: Job,
    summary: String,
    elapsed: Option<Duration>,
    outer_design: Option<OuterDesign>,
}

impl Default for Pane {
    fn default() -> Self {
        Self {
            node: 1,
            dialog: None,
            job: None,
            before_save: None,
            outer_frequency_available: None,
            motor: None,
            after_inspect: None,
            stopping: false,
            wn_hz: AUTO_WN_CAP_HZ,
            rescan_cog: false,
        }
    }
}

impl Pane {
    pub(super) fn select_node(&mut self, node: u8) {
        if self.node != node {
            self.outer_frequency_available = None;
            self.motor = None;
            self.after_inspect = None;
        }
        self.node = node;
        self.dialog = None;
    }

    /** @brief 当前电机实测得出的速度环自然频率，Hz。没有时为空。 */
    fn recommended_hz(&self) -> Option<f32> {
        self.motor
            .as_ref()
            .and_then(|(board, gear)| motor_notes::lookup(board, *gear))
            .and_then(|note| note.wn_hz)
    }

    /** @brief 有实测频率且固件支持指定频率时默认手动，否则用固件自动策略。 */
    fn ask_to_start(&mut self) {
        let recommended = self
            .recommended_hz()
            .filter(|_| self.outer_frequency_available == Some(true));
        self.dialog = Some(Dialog::Auto {
            fixed: false,
            auto_save: false,
            manual_frequency: recommended.is_some(),
            hz: recommended.unwrap_or(AUTO_WN_CAP_HZ),
        });
    }

    fn open(&mut self, next: AfterInspect) {
        match next {
            AfterInspect::Auto => self.ask_to_start(),
            AfterInspect::Outer => {
                self.wn_hz = self.recommended_hz().unwrap_or(AUTO_WN_CAP_HZ);
                self.dialog = Some(Dialog::Outer { fixed: false });
            }
        }
    }

    /** @brief 弹窗所需的节点信息是否已经读到。 */
    fn inspected(&self, next: AfterInspect) -> bool {
        match next {
            AfterInspect::Auto => self.outer_frequency_available.is_some(),
            AfterInspect::Outer => self.motor.is_some(),
        }
    }
}

impl HostApp {
    pub(super) fn commission_screen(&mut self, ui: &mut Ui, snap: &Snapshot, height: f32) {
        let busy = self.link.commission_busy();
        let view = self.link.commission_view();
        if !snap.connected {
            self.commission.outer_frequency_available = None;
            self.commission.motor = None;
            self.commission.after_inspect = None;
            if matches!(self.commission.job, Some(Job::PreviewImport | Job::Inspect)) {
                self.commission.job = None;
            }
        } else if !busy && view.node == Some(self.commission.node) {
            if let Some(Ok(result)) = &view.result {
                let known = self.commission.motor.as_ref().is_some_and(|(board, gear)| {
                    *board == result.board_name && *gear == result.gear_ratio
                });
                if !known {
                    self.commission.motor = Some((result.board_name.clone(), result.gear_ratio));
                }
            }
            if self.commission.job == Some(Job::Inspect) {
                if let Some(result) = &view.result {
                    self.commission.outer_frequency_available = result
                        .as_ref()
                        .ok()
                        .and_then(|result| result.outer_frequency_available);
                    if let Some(next) = self.commission.after_inspect.take() {
                        if result.is_ok() {
                            self.commission.open(next);
                        }
                    }
                }
            }
        }
        if snap.error.is_some() || !snap.connected {
            self.commission.dialog = None;
        }
        let width = ui.available_width().min(WORKSPACE_WIDTH);
        let inset = ((ui.available_width() - width) * 0.5).max(0.0);
        let item_spacing = ui.spacing().item_spacing.x;
        ui.horizontal_top(|ui| {
            if inset > 0.0 {
                ui.spacing_mut().item_spacing.x = 0.0;
                ui.add_space(inset);
            }
            ui.vertical(|ui| {
                ui.spacing_mut().item_spacing.x = item_spacing;
                ui.set_width(width);
                ui.add_space(14.0);
                self.commission_workspace(ui, snap, &view, busy, height);
                ui.add_space(16.0);
            });
        });
        if let Some(DialogOutcome::Submit(job, action, save)) =
            commission_dialog(ui.ctx(), &mut self.commission, snap.connected && !busy)
        {
            self.commission.before_save = if let (Job::Save, Some(previous_job), Some(Ok(result))) =
                (job, self.commission.job, view.result)
            {
                Some(SavedReport {
                    job: previous_job,
                    summary: result.summary,
                    elapsed: view.elapsed,
                    outer_design: result.outer_design,
                })
            } else {
                None
            };
            self.run_commission_job(job, action, save);
        }
    }

    fn commission_workspace(
        &mut self,
        ui: &mut Ui,
        snap: &Snapshot,
        view: &CommissionView,
        busy: bool,
        height: f32,
    ) {
        ui.label(RichText::new("校准与辨识").font(theme::bold(27.0)));
        if snap.devices.iter().any(|dev| dev.cyclic) {
            ui.colored_label(YELLOW, "手动循环正在运行。读取参数、重算或校准会先停止循环并关桥，结束后不会自动恢复。");
        }
        ui.add_space(10.0);
        self.commission_toolbar(ui, snap, busy);

        let node = self.commission.node;
        let active = view.result.as_ref().filter(|_| view.node == Some(node));
        let result = active.and_then(|result| result.as_ref().ok());
        let job = self.commission.job;
        let show_report =
            !busy && result.is_some() && matches!(job, Some(Job::Auto | Job::Outer | Job::Save));
        let import = result
            .and_then(|result| result.import_preview.as_ref())
            .filter(|_| !busy && job == Some(Job::PreviewImport));
        let feedback = !busy && active.is_some() && !show_report && import.is_none();

        ui.add_space(if show_report || import.is_some() {
            20.0
        } else {
            ((height - if feedback { 650.0 } else { 510.0 }) * 0.35 + 24.0).clamp(24.0, 174.0)
        });
        if let Some(preview) = import {
            if report::import_preview(ui, preview, snap.connected) {
                self.commission.dialog = Some(Dialog::Import {
                    preview: preview.clone(),
                    same_motor: false,
                });
            }
        } else if let (Some(result), Some(job)) = (result.filter(|_| show_report), job) {
            let previous = self.commission.before_save.as_ref();
            let elapsed = previous.and_then(|report| report.elapsed).or(view.elapsed);
            let controls = report::show(
                ui,
                node,
                previous.map_or(job, |report| report.job),
                result,
                elapsed,
                previous.map(|report| report.summary.as_str()),
                result
                    .outer_design
                    .or_else(|| previous.and_then(|report| report.outer_design)),
                snap.connected,
            );
            if controls.restart {
                self.request_dialog(AfterInspect::Auto);
            }
            if controls.save {
                if let Some(candidate) = &result.candidate {
                    self.commission.dialog = Some(Dialog::Save(candidate.clone()));
                }
            }
        } else {
            let device = snap
                .devices
                .iter()
                .find(|device| device.id == node && device.online);
            let target = match (device, result) {
                (Some(device), _) => format!("节点 {node:02}  ·  {}", device.board_name),
                (None, Some(result)) => format!("节点 {node:02}  ·  {}", result.board_name),
                (None, None) => format!("节点 {node:02}"),
            };
            self.commission_center(ui, snap, view, &target, busy);
        }

        if feedback {
            if let (Some(active), Some(job)) = (active, job) {
                ui.add_space(12.0);
                report::feedback(ui, job, active);
            }
        }
        if !busy {
            ui.add_space(8.0);
            ui.horizontal(|ui| {
                ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
                    if ui
                        .add_enabled(snap.connected, egui::Button::new("重算外环").frame(false))
                        .on_hover_text("使用已保存的惯量和转矩常数重算速度环、位置环与运控刚度。")
                        .on_disabled_hover_text("请先连接 CAN")
                        .clicked()
                    {
                        self.request_dialog(AfterInspect::Outer);
                    }
                    if result.is_some_and(|result| result.flags & HAS_COG != 0)
                        && ui
                            .add_enabled(
                                snap.connected,
                                egui::Button::new("关闭齿槽补偿").frame(false),
                            )
                            .clicked()
                    {
                        self.commission.dialog = Some(Dialog::DisableCog);
                    }
                });
            });
        }
    }

    fn commission_toolbar(&mut self, ui: &mut Ui, snap: &Snapshot, busy: bool) {
        surface(12).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.add_enabled_ui(!busy, |ui| {
                ui.horizontal_wrapped(|ui| {
                    self.connection_controls(ui, snap);
                    ui.separator();
                    super::labeled(ui, "节点", |ui| {
                        let mut node = self.commission.node;
                        if ui
                            .add(egui::DragValue::new(&mut node).range(1..=63))
                            .changed()
                        {
                            self.commission.select_node(node);
                        }
                    });
                    let node = self.commission.node;
                    ui.vertical(|ui| {
                        ui.add_space(15.0);
                        ui.horizontal(|ui| {
                            if ui
                                .add_enabled(snap.connected, egui::Button::new("读取节点"))
                                .on_disabled_hover_text("请先连接 CAN")
                                .clicked()
                            {
                                self.commission.before_save = None;
                                self.commission.after_inspect = None;
                                self.run_commission_job(
                                    Job::Inspect,
                                    run(node, Step::Inspect),
                                    false,
                                );
                            }
                            if ui
                                .add_enabled(
                                    snap.connected,
                                    egui::Button::new("导入参数").frame(false),
                                )
                                .on_hover_text("选择参数 JSON，先预览差异再确认写入")
                                .clicked()
                            {
                                if let Some(path) = rfd::FileDialog::new()
                                    .add_filter("JSON", &["json"])
                                    .pick_file()
                                {
                                    self.commission.before_save = None;
                                    self.run_commission_job(
                                        Job::PreviewImport,
                                        Action::PreviewImport { node, path },
                                        false,
                                    );
                                }
                            }
                            if ui
                                .add_enabled(
                                    snap.connected,
                                    egui::Button::new("导出参数").frame(false),
                                )
                                .on_hover_text("将设备当前参数导出为 JSON")
                                .clicked()
                            {
                                if let Some(path) = rfd::FileDialog::new()
                                    .add_filter("JSON", &["json"])
                                    .set_file_name(format!("yfoc-motor-{node}.json"))
                                    .save_file()
                                {
                                    self.commission.before_save = None;
                                    self.run_commission_job(
                                        Job::Export,
                                        Action::Export { node, path },
                                        false,
                                    );
                                }
                            }
                        });
                    });
                });
            });
        });
    }

    fn commission_center(
        &mut self,
        ui: &mut Ui,
        snap: &Snapshot,
        view: &CommissionView,
        target: &str,
        busy: bool,
    ) {
        surface(24).show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.vertical_centered(|ui| {
                ui.add_space(4.0);
                if busy {
                    ui.add(egui::Spinner::new().size(36.0).color(RED_HI));
                } else {
                    report::icon(ui, report::Icon::Calibrate, RED_HI, 56.0);
                }
                ui.add_space(6.0);
                let heading = match (busy, self.commission.stopping, self.commission.job) {
                    (true, true, _) => "正在停止",
                    (true, false, Some(job)) => job.running(),
                    (true, false, None) => "正在处理",
                    _ => "一键校准",
                };
                ui.label(RichText::new(heading).font(theme::bold(29.0)));
                if busy {
                    ui.label(RichText::new(target).color(MUTED));
                    let elapsed = view
                        .started
                        .map(|start| start.elapsed())
                        .unwrap_or_default();
                    ui.add_space(4.0);
                    ui.label(RichText::new(&view.progress).color(TEXT));
                    if self.commission.job == Some(Job::Auto) {
                        if let Some(stage) = firmware_stage(&view.progress) {
                            stage_track(ui, stage);
                        }
                    }
                    ui.label(
                        RichText::new(report::duration(elapsed))
                            .size(13.0)
                            .color(MUTED),
                    );
                    ui.add_space(4.0);
                    if theme::danger(ui, !self.commission.stopping, "停止")
                        .on_hover_text("也可按 Esc 停止")
                        .clicked()
                    {
                        self.commission.stopping = true;
                        self.link.cancel_commission();
                    }
                } else {
                    let subtitle = if snap.connected {
                        target
                    } else {
                        "连接 CAN 并选择要校准的节点"
                    };
                    ui.label(RichText::new(subtitle).color(MUTED));
                    ui.add_space(12.0);
                    if primary(ui, snap.connected, "开始校准", [168.0, 42.0])
                        .on_hover_text(PIPELINE_HELP)
                        .on_disabled_hover_text("请先连接 CAN")
                        .clicked()
                    {
                        self.request_dialog(AfterInspect::Auto);
                    }
                }
                ui.add_space(4.0);
            });
        });
    }

    fn run_commission_job(&mut self, job: Job, action: Action, save: bool) {
        self.commission.job = Some(job);
        self.commission.stopping = false;
        if save {
            self.link.start_commission_with_save(action, true);
        } else {
            self.link.start_commission(action);
        }
    }

    /** @brief 节点信息已读到时直接打开弹窗，否则先读取节点再打开。 */
    fn request_dialog(&mut self, next: AfterInspect) {
        if self.commission.inspected(next) {
            self.commission.open(next);
        } else {
            self.commission.after_inspect = Some(next);
            self.commission.before_save = None;
            self.run_commission_job(
                Job::Inspect,
                run(self.commission.node, Step::Inspect),
                false,
            );
        }
    }
}

fn run(node: u8, step: Step) -> Action {
    Action::Run {
        node,
        step,
        excitation: EncoderExcitation::default(),
    }
}

fn surface(padding: i8) -> Frame {
    theme::card().inner_margin(Margin::same(padding))
}

fn primary(ui: &mut Ui, enabled: bool, label: &str, size: [f32; 2]) -> egui::Response {
    let button = egui::Button::new(
        RichText::new(label)
            .font(theme::bold(15.0))
            .color(Color32::WHITE),
    )
    .fill(theme::RED)
    .stroke(egui::Stroke::NONE)
    .min_size(egui::Vec2::from(size));
    let response = ui.add_enabled(enabled, button);
    if enabled && response.hovered() {
        ui.painter()
            .rect_filled(response.rect, 6, Color32::from_white_alpha(18));
    }
    response
}

fn firmware_stage(progress: &str) -> Option<usize> {
    let (prefix, _) = progress.split_once(' ')?;
    let stage = prefix.strip_suffix("/8")?.parse::<usize>().ok()?;
    (1..=8).contains(&stage).then_some(stage)
}

fn stage_track(ui: &mut Ui, stage: usize) {
    ui.horizontal(|ui| {
        ui.spacing_mut().item_spacing.x = 4.0;
        for index in 1..=8 {
            let (rect, _) = ui.allocate_exact_size(egui::vec2(23.0, 4.0), egui::Sense::hover());
            let color = match index.cmp(&stage) {
                std::cmp::Ordering::Less => theme::GREEN,
                std::cmp::Ordering::Equal => RED_HI,
                std::cmp::Ordering::Greater => theme::STROKE,
            };
            ui.painter().rect_filled(rect, 2, color);
        }
    });
}

fn commission_dialog(
    ctx: &egui::Context,
    pane: &mut Pane,
    connected: bool,
) -> Option<DialogOutcome> {
    let dialog = pane.dialog.as_mut()?;
    let node = pane.node;
    let custom_frequency = pane.outer_frequency_available == Some(true);
    let motor = pane.motor.as_ref().map(|(board, gear)| (board.as_str(), *gear));
    let response = egui::Modal::new(egui::Id::new("commission_dialog"))
        .frame(Frame::popup(&ctx.style()).inner_margin(Margin::same(24)))
        .backdrop_color(Color32::from_black_alpha(168))
        .show(ctx, |ui| {
            ui.set_width((ctx.screen_rect().width() - 80.0).clamp(220.0, 500.0));
            match dialog {
                Dialog::Auto {
                    fixed,
                    auto_save,
                    manual_frequency,
                    hz,
                } => {
                    dialog_title(ui, "开始校准前确认", Some(node));
                    motor_notes::show(ui, motor);
                    ui.add_space(10.0);
                    fixture_check(ui, fixed);
                    ui.add_space(8.0);
                    ui.label(RichText::new("速度环自然频率").font(theme::bold(15.0)));
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(manual_frequency, false, "自动")
                            .on_hover_text(
                                "固件按电流环带宽和增益约束计算，自动策略的频率上限为 40 Hz。",
                            );
                        ui.add_enabled_ui(custom_frequency, |ui| {
                            ui.radio_value(manual_frequency, true, "手动");
                        })
                        .response
                        .on_disabled_hover_text("节点固件不支持在一键校准时指定频率。");
                        if *manual_frequency && custom_frequency {
                            ui.add(
                                egui::DragValue::new(hz)
                                    .range(4.0..=80.0)
                                    .speed(0.1)
                                    .fixed_decimals(1)
                                    .suffix(" Hz"),
                            )
                            .on_hover_text(
                                "可输入 4.0～80.0 Hz。电流环带宽比例和增益限制仍会生效。",
                            );
                        }
                    });
                    ui.add_space(8.0);
                    ui.label(RichText::new("Flash 保存方式").font(theme::bold(15.0)));
                    ui.radio_value(auto_save, false, "查看报告后手动保存");
                    ui.radio_value(auto_save, true, "校验通过后自动写入 Flash 并回读")
                        .on_hover_text("仅对本次校准生效。");
                    dialog_buttons(ui, connected && *fixed, "确认并开始", || {
                        let action = if *manual_frequency && custom_frequency {
                            Action::AutoWithFrequency { node, hz: *hz }
                        } else {
                            run(node, Step::Auto)
                        };
                        DialogOutcome::Submit(Job::Auto, action, *auto_save)
                    })
                }
                Dialog::Outer { fixed } => {
                    dialog_title(ui, "重算外环", Some(node));
                    ui.label("使用已保存的机械参数重算速度环、位置环与运控刚度。");
                    ui.add_space(8.0);
                    motor_notes::show(ui, motor);
                    ui.add_space(10.0);
                    ui.horizontal(|ui| {
                        ui.label("速度环自然频率");
                        ui.add(
                            egui::DragValue::new(&mut pane.wn_hz)
                                .range(4.0..=80.0)
                                .speed(0.1)
                                .max_decimals(1)
                                .suffix(" Hz"),
                        )
                        .on_hover_text("可输入 4.0～80.0 Hz，建议值见上方电机注意事项。");
                    });
                    if ui
                        .checkbox(&mut pane.rescan_cog, "用新速度环重扫齿槽")
                        .on_hover_text("重扫时电机会转动，重算结果可在报告中确认保存。")
                        .changed()
                    {
                        *fixed = false;
                    }
                    if pane.rescan_cog {
                        fixture_check(ui, fixed);
                    }
                    dialog_buttons(
                        ui,
                        connected && (!pane.rescan_cog || *fixed),
                        "开始重算",
                        || {
                            DialogOutcome::Submit(
                                Job::Outer,
                                Action::RedesignOuter {
                                    node,
                                    hz: pane.wn_hz,
                                    cog: pane.rescan_cog,
                                },
                                false,
                            )
                        },
                    )
                }
                Dialog::Save(candidate) => {
                    dialog_title(ui, "写入 Flash", Some(node));
                    ui.label("将报告中的候选参数写入设备 Flash，并完整回读校验。");
                    dialog_buttons(ui, connected, "确认保存", || {
                        DialogOutcome::Submit(Job::Save, Action::Save(candidate.clone()), false)
                    })
                }
                Dialog::Import {
                    preview,
                    same_motor,
                } => {
                    dialog_title(ui, "导入并写入 Flash", Some(node));
                    ui.label("上位机会先备份当前参数，再写入文件中的变更并完整回读。");
                    ui.checkbox(
                        same_motor,
                        "确认备份来自当前这台电机，且编码器与减速器未更换。",
                    );
                    dialog_buttons(
                        ui,
                        connected && *same_motor && preview.node() == node,
                        "确认导入",
                        || {
                            DialogOutcome::Submit(
                                Job::Import,
                                Action::ApplyImport(preview.clone()),
                                false,
                            )
                        },
                    )
                }
                Dialog::DisableCog => {
                    dialog_title(ui, "关闭齿槽补偿", Some(node));
                    ui.label("关闭当前节点的齿槽补偿，并将变更写入 Flash 后回读。");
                    dialog_buttons(ui, connected, "确认关闭并保存", || {
                        DialogOutcome::Submit(Job::DisableCog, Action::DisableCog { node }, false)
                    })
                }
            }
        });
    if response.should_close() {
        pane.dialog = None;
        None
    } else if matches!(response.inner, DialogOutcome::Pending) {
        None
    } else {
        pane.dialog = None;
        Some(response.inner)
    }
}

fn dialog_title(ui: &mut Ui, title: &str, node: Option<u8>) {
    ui.label(RichText::new(title).font(theme::bold(22.0)));
    if let Some(node) = node {
        ui.label(RichText::new(format!("目标节点 {node:02}")).color(MUTED));
    }
    ui.add_space(8.0);
}

fn fixture_check(ui: &mut Ui, fixed: &mut bool) {
    ui.colored_label(YELLOW, "试验会转动电机并暂停总线运动指令。按 Esc 可停止。");
    ui.checkbox(fixed, FIXTURE);
}

fn dialog_buttons(
    ui: &mut Ui,
    enabled: bool,
    label: &str,
    submit: impl FnOnce() -> DialogOutcome,
) -> DialogOutcome {
    ui.add_space(12.0);
    ui.horizontal(|ui| {
        ui.with_layout(Layout::right_to_left(Align::Center), |ui| {
            if theme::primary(ui, enabled, label).clicked() {
                submit()
            } else if ui.button("取消").clicked() {
                DialogOutcome::Cancel
            } else {
                DialogOutcome::Pending
            }
        })
        .inner
    })
    .inner
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn changing_node_discards_confirmation_choices() {
        let mut pane = Pane::default();
        pane.dialog = Some(Dialog::Auto {
            fixed: true,
            auto_save: true,
            manual_frequency: true,
            hz: 30.0,
        });
        pane.select_node(2);
        assert_eq!(pane.node, 2);
        assert!(pane.dialog.is_none());
        pane.ask_to_start();
        assert!(matches!(
            pane.dialog,
            Some(Dialog::Auto {
                fixed: false,
                auto_save: false,
                manual_frequency: false,
                ..
            })
        ));
    }

    #[test]
    fn only_motors_with_a_measured_frequency_default_to_it() {
        let mut pane = Pane::default();
        pane.outer_frequency_available = Some(true);
        pane.motor = Some(("YH_JM".into(), 7.75));
        pane.ask_to_start();
        assert!(matches!(
            pane.dialog,
            Some(Dialog::Auto { manual_frequency: true, hz, .. }) if hz == 24.0
        ));
        pane.open(AfterInspect::Outer);
        assert_eq!(pane.wn_hz, 24.0);

        pane.motor = Some(("YH_JM".into(), 10.0));
        pane.ask_to_start();
        assert!(matches!(
            pane.dialog,
            Some(Dialog::Auto { manual_frequency: false, hz, .. }) if hz == AUTO_WN_CAP_HZ
        ));
        pane.open(AfterInspect::Outer);
        assert_eq!(pane.wn_hz, AUTO_WN_CAP_HZ);

        pane.motor = Some(("YH_JM".into(), 7.75));
        pane.outer_frequency_available = Some(false);
        pane.ask_to_start();
        assert!(matches!(
            pane.dialog,
            Some(Dialog::Auto { manual_frequency: false, .. })
        ));
    }
}
