use super::*;
use yfoc_motor_sdk::multi_axis::{Axis, Plan, MAX_AXES};

/** @brief 同步运动要求的总线波特率。 */
const SYNC_BITRATE: u32 = 1_000_000;

#[derive(Default)]
struct Row {
    node: u8,
    first: String,
    second: String,
}

pub(super) struct Pane {
    rows: Vec<Row>,
    two: bool,
    seconds: f64,
    plot_node: u8,
}

impl Default for Pane {
    fn default() -> Self {
        Self {
            rows: vec![Row {
                node: 1,
                ..Row::default()
            }],
            two: false,
            seconds: 1.0,
            plot_node: 1,
        }
    }
}

impl Pane {
    fn plan(&self) -> Result<Plan, String> {
        let mut axes = Vec::new();
        for row in &self.rows {
            let parse = |text: &str, segment| text.trim().parse::<f64>()
                .map_err(|_| format!("请填写节点 {} 的第{segment}段目标", row.node));
            axes.push(Axis {
                node: row.node,
                target: parse(&row.first, 1)?,
                second: self.two.then(|| parse(&row.second, 2)).transpose()?,
            });
        }
        let plan = Plan { axes, seconds: self.seconds };
        plan.validate()?;
        Ok(plan)
    }

    fn add_node(&mut self, node: u8) {
        if self.rows.len() < MAX_AXES && self.rows.iter().all(|row| row.node != node) {
            self.rows.push(Row { node, ..Row::default() });
        }
    }
}

/** @brief 节点在线且反馈未过期时的输出轴位置。 */
fn live_position(snap: &Snapshot, node: u8) -> Option<f64> {
    snap.devices
        .iter()
        .find(|device| device.id == node && device.online && !device.stale)
        .and_then(|device| device.pos)
}

impl HostApp {
    pub(super) fn multi_axis_screen(&mut self, ui: &mut Ui, snap: &Snapshot) {
        let busy = self.link.commission_busy();
        let view = self.link.group_view();
        let online: Vec<u8> = snap
            .devices
            .iter()
            .filter(|device| device.online && !device.stale)
            .map(|device| device.id)
            .collect();
        let wrong_bitrate = snap.connected && self.link.bitrate() != SYNC_BITRATE;

        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            ui.horizontal(|ui| {
                theme::section(ui, "同步位置轨迹");
                ui.label(RichText::new("同步 200 Hz · 每轴反馈 200 Hz · 经典 CAN 1 Mbit/s").size(12.0).color(MUTED));
            });
            ui.add_space(6.0);
            ui.add_enabled_ui(!busy, |ui| {
                ui.horizontal_wrapped(|ui| {
                    self.connection_controls(ui, snap);
                    ui.add_space(6.0);
                    ui.vertical(|ui| {
                        ui.add_space(15.0);
                        if ui
                            .add_enabled(snap.connected, egui::Button::new("扫描节点"))
                            .on_disabled_hover_text("请先连接 CAN")
                            .clicked()
                        {
                            self.link.command(Command::Scan);
                        }
                    });
                });
                if wrong_bitrate {
                    note(ui, "⚠ 当前波特率不是 1 Mbit/s，同步运动会被拒绝。请改为 1 Mbit/s 后重新连接。", YELLOW);
                }
                ui.add_space(10.0);

                ui.horizontal_wrapped(|ui| {
                    ui.label(RichText::new("每段时长").color(MUTED));
                    ui.add(egui::DragValue::new(&mut self.group.seconds).speed(0.05).range(0.2..=60.0).suffix(" s"));
                    ui.add_space(8.0);
                    ui.checkbox(&mut self.group.two, "连续执行第二段");
                });
                ui.add_space(6.0);
                self.axis_table(ui, snap, &view, busy);
                ui.add_space(6.0);
                ui.horizontal_wrapped(|ui| {
                    let room = self.group.rows.len() < MAX_AXES;
                    if ui.add_enabled(room, egui::Button::new("＋ 添加轴")).clicked() {
                        let next = online.iter().copied().chain(1..=63)
                            .find(|node| self.group.rows.iter().all(|row| row.node != *node));
                        if let Some(node) = next {
                            self.group.add_node(node);
                        }
                    }
                    let missing = online.iter().any(|node| self.group.rows.iter().all(|row| row.node != *node));
                    if ui
                        .add_enabled(room && missing, egui::Button::new("添加全部在线节点"))
                        .on_hover_text(format!("最多 {MAX_AXES} 轴"))
                        .on_disabled_hover_text("没有未加入的在线节点")
                        .clicked()
                    {
                        if self.group.rows.len() == 1
                            && self.group.rows[0].first.trim().is_empty()
                            && !online.contains(&self.group.rows[0].node)
                        {
                            self.group.rows.clear();
                        }
                        for node in &online {
                            self.group.add_node(*node);
                        }
                    }
                    let any_live = self.group.rows.iter().any(|row| live_position(snap, row.node).is_some());
                    if ui
                        .add_enabled(any_live, egui::Button::new("全部填入当前位置"))
                        .on_hover_text("以当前位置作为目标，便于在此基础上修改")
                        .clicked()
                    {
                        for row in &mut self.group.rows {
                            if let Some(pos) = live_position(snap, row.node) {
                                row.first = format!("{pos:.3}");
                                row.second.clone_from(&row.first);
                            }
                        }
                    }
                });
            });

            ui.add_space(10.0);
            ui.separator();
            ui.add_space(6.0);
            let plan = self.group.plan();
            ui.horizontal(|ui| {
                if busy {
                    if theme::danger(ui, true, "■ 停止同步运动")
                        .on_hover_text("取消轨迹并关桥，也可按 Esc")
                        .clicked()
                    {
                        self.link.cancel_commission();
                    }
                    ui.add(egui::Spinner::new().color(RED_HI));
                    ui.label(RichText::new("运行中，参数已锁定").color(MUTED));
                } else {
                    let ready = snap.connected && !wrong_bitrate && plan.is_ok();
                    if theme::primary(ui, ready, "▶ 开始同步运动").clicked() {
                        if let Ok(plan) = &plan {
                            self.group.plot_node = plan.axes[0].node;
                            self.link.start_group(plan.clone());
                        }
                    }
                    let hint = if !snap.connected {
                        Some(("请先连接 CAN".to_owned(), MUTED))
                    } else if wrong_bitrate {
                        Some(("波特率需为 1 Mbit/s".to_owned(), YELLOW))
                    } else {
                        plan.as_ref().err().map(|err| (err.clone(), YELLOW))
                    };
                    if let Some((text, color)) = hint {
                        ui.label(RichText::new(text).size(12.5).color(color));
                    }
                }
            });
            note(ui, "目标为输出轴绝对位置。开始时先停止总线上的手动驱动，全部节点就绪后同时起动，到位后关桥。", MUTED);
        });
        ui.add_space(10.0);
        self.sync_feedback(ui, &view, busy);
    }

    fn axis_table(&mut self, ui: &mut Ui, snap: &Snapshot, view: &crate::worker::GroupView, busy: bool) {
        let mut remove = None;
        let can_remove = self.group.rows.len() > 1;
        let two = self.group.two;
        egui::Grid::new("sync_targets")
            .striped(true)
            .spacing([12.0, 6.0])
            .show(ui, |ui| {
                for head in ["节点", "当前位置 (rad)", "第一段目标 (rad)"] {
                    ui.label(RichText::new(head).size(12.0).color(MUTED));
                }
                if two {
                    ui.label(RichText::new("第二段目标 (rad)").size(12.0).color(MUTED));
                }
                ui.end_row();
                let nodes: Vec<u8> = self.group.rows.iter().map(|row| row.node).collect();
                for (i, row) in self.group.rows.iter_mut().enumerate() {
                    let live = live_position(snap, row.node);
                    let duplicate = nodes.iter().filter(|node| **node == row.node).count() > 1;
                    ui.horizontal(|ui| {
                        theme::dot(ui, if duplicate { RED_HI } else if live.is_some() { GREEN } else { MUTED });
                        if ui.add(egui::DragValue::new(&mut row.node).range(1..=63)).changed() {
                            row.first.clear();
                            row.second.clear();
                        }
                    })
                    .response
                    .on_hover_text(if duplicate {
                        "节点重复"
                    } else if live.is_some() {
                        "在线"
                    } else {
                        "未在线或反馈过期"
                    });
                    let pos = if busy {
                        view.latest.iter().find(|s| s.node == row.node).map(|s| s.position)
                    } else {
                        live
                    };
                    ui.monospace(pos.map_or_else(|| "—".into(), |p| format!("{p:.3}")));
                    ui.add(egui::TextEdit::singleline(&mut row.first).desired_width(100.0).hint_text("rad"));
                    if two {
                        ui.add(egui::TextEdit::singleline(&mut row.second).desired_width(100.0).hint_text("rad"));
                    }
                    ui.horizontal(|ui| {
                        if ui
                            .add_enabled(pos.is_some(), egui::Button::new("填入当前").small())
                            .on_hover_text("以当前位置作为目标")
                            .clicked()
                        {
                            if let Some(p) = pos {
                                row.first = format!("{p:.3}");
                                row.second.clone_from(&row.first);
                            }
                        }
                        if ui
                            .add_enabled(can_remove, egui::Button::new("✕").small().frame(false))
                            .on_hover_text("移除该轴")
                            .clicked()
                        {
                            remove = Some(i);
                        }
                    });
                    ui.end_row();
                }
            });
        if let Some(i) = remove {
            self.group.rows.remove(i);
        }
    }

    fn sync_feedback(&mut self, ui: &mut Ui, view: &crate::worker::GroupView, busy: bool) {
        theme::card().show(ui, |ui| {
            ui.set_width(ui.available_width());
            let (state, color) = if busy {
                ("运行中", YELLOW)
            } else if view.message.starts_with("已停止") {
                ("已停止", RED_HI)
            } else if !view.latest.is_empty() {
                ("完成", GREEN)
            } else {
                ("空闲", MUTED)
            };
            ui.horizontal(|ui| {
                theme::section(ui, "同步反馈");
                theme::badge(ui, state, color);
                if let Some(first) = view.latest.first() {
                    ui.label(
                        RichText::new(format!("周期 {} · {:.2} s", first.cycle, f64::from(first.cycle) * 0.005))
                            .size(12.0)
                            .color(MUTED),
                    );
                }
            });
            ui.label(RichText::new(if view.message.is_empty() { "等待启动" } else { &view.message }).color(
                if state == "已停止" { RED_HI } else { TEXT },
            ));
            if view.latest.is_empty() {
                return;
            }
            ui.add_space(6.0);
            egui::Grid::new("sync_measurements")
                .striped(true)
                .spacing([16.0, 4.0])
                .show(ui, |ui| {
                    for h in ["轴（点选查看曲线）", "参考 (rad)", "实测 (rad)", "误差 (rad)", "速度 (rad/s)"] {
                        ui.label(RichText::new(h).size(12.0).color(MUTED));
                    }
                    ui.end_row();
                    for sample in &view.latest {
                        ui.selectable_value(&mut self.group.plot_node, sample.node, format!("节点 {}", sample.node));
                        for x in [
                            sample.reference,
                            sample.position,
                            sample.reference - sample.position,
                            sample.velocity,
                        ] {
                            ui.monospace(format!("{x:.3}"));
                        }
                        ui.end_row();
                    }
                });
            ui.add_space(6.0);
            Plot::new("sync_position")
                .height(210.0)
                .legend(Legend::default())
                .x_axis_label("时间 (s)")
                .y_axis_label(format!("节点 {} 输出轴 (rad)", self.group.plot_node))
                .show(ui, |plot| {
                    for (label, actual) in [("参考", false), ("实测", true)] {
                        let points: Vec<[f64; 2]> = view
                            .history
                            .iter()
                            .filter_map(|r| r.iter().find(|s| s.node == self.group.plot_node))
                            .map(|s| {
                                [
                                    f64::from(s.cycle) * 0.005,
                                    if actual { s.position } else { s.reference },
                                ]
                            })
                            .collect();
                        plot.line(Line::new(label, points));
                    }
                });
        });
    }
}
