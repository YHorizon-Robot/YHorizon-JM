//! 后台收发线程。界面只拿快照和下命令，避免阻塞绘制。

use std::sync::mpsc::{self, Receiver, Sender};
use std::collections::VecDeque;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use yfoc_can::{open, CanBus, Frame};
use yfoc_protocol::{pack_mgmt, CAN_BROADCAST, CMD_DISABLE};

use crate::commission::{self, Action, ResultView, Step};
use yfoc_motor_sdk::multi_axis::{self, Event, Plan, Sample};
use crate::session::{BusSession, Command, Snapshot};

enum UiEvent {
    Connect { interface: String, channel: String, bitrate: u32 },
    Disconnect,
    Cmd(Command),
    Commission(Action, bool),
    Group(Plan),
    AckError,
    Shutdown,
}

#[derive(Clone, Default)]
pub struct CommissionView {
    pub progress: String,
    pub started: Option<Instant>,
    pub elapsed: Option<Duration>,
    pub node: Option<u8>,
    pub result: Option<Result<ResultView, String>>,
}

#[derive(Default)]
struct CommissionLink {
    busy: AtomicBool,
    cancel: AtomicBool,
    view: Mutex<CommissionView>,
    group: Mutex<GroupView>,
}

#[derive(Default, Clone)]
pub struct GroupView {
    pub message: String,
    pub latest: Vec<Sample>,
    pub history: VecDeque<Vec<Sample>>,
}

/**
 * @brief 取锁，忽略中毒。
 *
 * 这些锁只保护界面视图；工作线程 panic 后界面仍要能读出最后状态，不能跟着崩溃。
 */
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

/// 界面持有的总线手柄。
pub struct HostLink {
    tx: Sender<UiEvent>,
    // 从连接请求入队到适配器关闭。UI 快照可能比实际连接状态晚一帧。
    can_in_use: Arc<AtomicBool>,
    bitrate: AtomicU32,
    commission: Arc<CommissionLink>,
    snap: Arc<Mutex<Arc<Snapshot>>>,
    join: Option<JoinHandle<()>>,
}

impl HostLink {
    /// 启动后台线程。
    pub fn spawn() -> Self {
        let (tx, rx) = mpsc::channel();
        let snap = Arc::new(Mutex::new(Arc::new(Snapshot::default())));
        let snap_worker = Arc::clone(&snap);
        let can_in_use = Arc::new(AtomicBool::new(false));
        let worker_in_use = Arc::clone(&can_in_use);
        let commission = Arc::new(CommissionLink::default());
        let bench = Arc::clone(&commission);
        let join = thread::spawn(move || worker(rx, &snap_worker, &worker_in_use, &bench));
        Self { tx, snap, can_in_use, bitrate: AtomicU32::new(0), commission, join: Some(join) }
    }

    /// 后台线程已经退出（只会因 panic 发生，正常退出须经 [`Self::shutdown`]）。
    pub fn worker_dead(&self) -> bool {
        self.join.as_ref().is_some_and(JoinHandle::is_finished)
    }

    /// 打开适配器。后台线程已异常退出时先重建线程，作为重新连接的入口。
    pub fn connect(&mut self, interface: String, channel: String, bitrate: u32) {
        self.revive();
        if self.can_in_use.swap(true, Ordering::AcqRel) { return; }
        self.bitrate.store(bitrate, Ordering::Release);
        if self.tx.send(UiEvent::Connect { interface, channel, bitrate }).is_err() {
            self.can_in_use.store(false, Ordering::Release);
        }
    }

    pub fn can_in_use(&self) -> bool {
        self.can_in_use.load(Ordering::Acquire)
    }

    /// 最近一次连接使用的波特率。
    pub fn bitrate(&self) -> u32 {
        self.bitrate.load(Ordering::Acquire)
    }

    /// 断开。直接电流节点会先收到 0 A。
    pub fn disconnect(&self) {
        self.cancel_commission();
        let _ = self.tx.send(UiEvent::Disconnect);
    }

    /// 交给会话的命令。
    pub fn command(&self, command: Command) {
        if self.commission_busy() {
            if matches!(command, Command::StopAll) { self.cancel_commission(); }
            else { return; }
        }
        let _ = self.tx.send(UiEvent::Cmd(command));
    }

    pub fn commission_busy(&self) -> bool {
        self.commission.busy.load(Ordering::Acquire)
    }

    pub fn commission_view(&self) -> CommissionView {
        lock(&self.commission.view).clone()
    }

    pub fn start_commission(&self, action: Action) {
        self.start_commission_with_save(action, false);
    }

    pub fn start_commission_with_save(&self, action: Action, save: bool) {
        if self.commission.busy.swap(true, Ordering::AcqRel) { return; }
        self.commission.cancel.store(false, Ordering::Release);
        *lock(&self.commission.view) = CommissionView {
            started: Some(Instant::now()), elapsed: None, progress: "正在连接试验接口".into(), node: Some(action.node()), result: None,
        };
        if self.tx.send(UiEvent::Commission(action, save)).is_err() {
            self.commission.busy.store(false, Ordering::Release);
        }
    }

    pub fn group_view(&self) -> GroupView {
        lock(&self.commission.group).clone()
    }

    pub fn start_group(&self, plan: Plan) {
        if self.commission.busy.swap(true, Ordering::AcqRel) { return; }
        let mut view = lock(&self.commission.group);
        *view = GroupView::default();
        if self.bitrate.load(Ordering::Acquire) != 1_000_000 {
            view.message = "请按 1 Mbit/s 重新连接 CAN".into();
            self.commission.busy.store(false, Ordering::Release);
            return;
        }
        self.commission.cancel.store(false, Ordering::Release);
        view.message = "正在检查节点与轨迹限值".into();
        if self.tx.send(UiEvent::Group(plan)).is_err() {
            view.message = "CAN 工作线程已退出".into();
            self.commission.busy.store(false, Ordering::Release);
        }
    }

    pub fn cancel_commission(&self) {
        self.commission.cancel.store(true, Ordering::Release);
    }

    /// 关闭错误弹窗。后台线程已异常退出时由此重建，弹窗随旧快照一起消失。
    pub fn ack_error(&mut self) {
        if !self.revive() {
            let _ = self.tx.send(UiEvent::AckError);
        }
    }

    /// 取最新快照，只增加引用计数。
    pub fn snapshot(&self) -> Arc<Snapshot> {
        Arc::clone(&lock(&self.snap))
    }

    /// 后台线程已异常退出时换一个新线程。返回是否重建。
    fn revive(&mut self) -> bool {
        if !self.worker_dead() {
            return false;
        }
        *self = Self::spawn();
        true
    }

    /// 通知线程退出并等待。
    pub fn shutdown(&mut self) {
        self.cancel_commission();
        let _ = self.tx.send(UiEvent::Shutdown);
        if let Some(join) = self.join.take() {
            let _ = join.join();
        }
    }
}

impl Drop for HostLink {
    fn drop(&mut self) {
        self.shutdown();
    }
}

/**
 * @brief 工作线程持有的总线与共享状态。
 *
 * 线程 panic 展开时 Drop 仍会执行：尽力广播 DISABLE 关桥、关闭适配器，发布带错误的断开快照，
 * 并释放连接与试验占用，避免界面永久显示“忙”或“已连接”。正常退出时由 Shutdown 事件收尾。
 */
struct WorkerState<'a> {
    bus: Option<Box<dyn CanBus>>,
    snap: &'a Mutex<Arc<Snapshot>>,
    can_in_use: &'a AtomicBool,
    bench: &'a CommissionLink,
}

impl Drop for WorkerState<'_> {
    fn drop(&mut self) {
        if !thread::panicking() {
            return;
        }
        if let Some(mut bus) = self.bus.take() {
            let _ = bus.send(&Frame { id: CAN_BROADCAST, data: pack_mgmt(CMD_DISABLE, 0, 0) });
            let _ = bus.shutdown();
        }
        *lock(self.snap) = Arc::new(Snapshot {
            link_text: "未连接".into(),
            error: Some("CAN 工作线程异常退出，已广播 DISABLE 并关闭适配器。请重新连接".into()),
            ..Snapshot::default()
        });
        {
            let mut view = lock(&self.bench.view);
            if view.started.take().is_some() {
                view.result = Some(Err("CAN 工作线程异常退出".into()));
            }
        }
        lock(&self.bench.group).message = "已停止 · CAN 工作线程异常退出".into();
        self.can_in_use.store(false, Ordering::Release);
        self.bench.busy.store(false, Ordering::Release);
    }
}

fn worker(rx: Receiver<UiEvent>, snap: &Mutex<Arc<Snapshot>>, can_in_use: &AtomicBool, bench: &CommissionLink) {
    let mut session = BusSession::new();
    let mut state = WorkerState { bus: None, snap, can_in_use, bench };
    let origin = Instant::now();
    let mut last_pub = Instant::now();
    loop {
        let now_us = || origin.elapsed().as_micros() as u64;
        let wait = if state.bus.is_some() {
            Duration::from_micros(session.next_wait_us(now_us()).clamp(200, 4_000))
        } else {
            Duration::from_millis(40)
        };
        match rx.recv_timeout(wait) {
            Ok(event) => {
                if !handle(&mut session, &mut state.bus, event, now_us(), can_in_use, bench) {
                    publish(&session, snap, now_us());
                    break;
                }
            }
            Err(mpsc::RecvTimeoutError::Timeout) => {}
            Err(mpsc::RecvTimeoutError::Disconnected) => break,
        }
        while let Ok(event) = rx.try_recv() {
            if !handle(&mut session, &mut state.bus, event, now_us(), can_in_use, bench) {
                publish(&session, snap, now_us());
                return;
            }
        }
        if let Some(bus) = state.bus.as_mut() {
            session.poll(now_us(), bus);
        }
        if session.link_lost() {
            if let Some(mut lost) = state.bus.take() {
                session.disconnect(lost.as_mut(), now_us());
                let _ = lost.shutdown();
            }
            session.set_error("CAN 适配器连续收发失败，已断开。请检查适配器与线缆后重新连接");
            can_in_use.store(false, Ordering::Release);
        }
        if last_pub.elapsed() >= Duration::from_millis(16) {
            publish(&session, snap, now_us());
            last_pub = Instant::now();
        }
    }
}

fn handle(session: &mut BusSession, bus: &mut Option<Box<dyn CanBus>>, event: UiEvent, now_us: u64, can_in_use: &AtomicBool, bench: &CommissionLink) -> bool {
    match event {
        UiEvent::Shutdown => {
            if let Some(bus) = bus.as_mut() {
                session.disconnect(bus, now_us);
                let _ = bus.shutdown();
            }
            false
        }
        UiEvent::Connect { interface, channel, bitrate } => {
            if let Some(existing) = bus.as_mut() {
                session.disconnect(existing, now_us);
                let _ = existing.shutdown();
            }
            *bus = None;
            match open(&interface, &channel, bitrate) {
                Ok(opened) => {
                    *bus = Some(opened);
                    session.connect_reset(format!("{interface}:{channel}  {bitrate}"));
                }
                Err(err) => {
                    session.set_error(err.message);
                    can_in_use.store(false, Ordering::Release);
                }
            }
            true
        }
        UiEvent::Disconnect => {
            *lock(&bench.view) = CommissionView::default();
            *lock(&bench.group) = GroupView::default();
            if let Some(mut existing) = bus.take() {
                session.disconnect(existing.as_mut(), now_us);
                let _ = existing.shutdown();
                drop(existing);
                can_in_use.store(false, Ordering::Release);
            }
            true
        }
        UiEvent::AckError => {
            session.ack_error();
            true
        }
        UiEvent::Group(plan) => {
            let result = if let Some(bus) = bus.as_mut() {
                // Quiesce the manual session and its queues before exclusive bus ownership.
                plan.validate().and_then(|_| session.command(Command::StopAll, now_us, bus))
                    .and_then(|_| multi_axis::execute(bus.as_mut(), &plan, &bench.cancel, |evt| {
                        let mut view = lock(&bench.group);
                        match evt {
                            Event::Status(s) => view.message = s,
                            Event::Cycle(samples) => {
                                if samples.first().is_some_and(|s| s.cycle % 10 == 0) {
                                    if view.history.len() >= 240 { view.history.pop_front(); }
                                    view.history.push_back(samples.clone());
                                }
                                view.latest = samples;
                            }
                        }
                    }))
            } else { Err("请先连接 CAN".into()) };
            lock(&bench.group).message = result.unwrap_or_else(|e|format!("已停止 · {e}"));
            bench.busy.store(false, Ordering::Release);
            true
        }
        UiEvent::Commission(action, save) => {
            let result = if let Some(bus) = bus.as_mut() {
                let read_only = matches!(
                    action,
                    Action::Run { step: Step::Inspect, .. } | Action::Export { .. } | Action::PreviewImport { .. }
                );
                let stopped = if read_only {
                    session.stop_for_profile_read(bus.as_mut(), now_us)
                } else {
                    session.command(Command::StopAll, now_us, bus)
                };
                stopped.and_then(|_| commission::execute_ui(bus.as_mut(), action, save, &bench.cancel, |message| {
                    lock(&bench.view).progress = message;
                }))
            } else { Err("请先连接 CAN".into()) };
            let mut view = lock(&bench.view);
            view.elapsed = view.started.take().map(|start| start.elapsed());
            view.result = Some(result);
            drop(view);
            bench.busy.store(false, Ordering::Release);
            true
        }
        UiEvent::Cmd(command) => {
            if command.is_view() {
                session.view_command(command, now_us);
                return true;
            }
            if !session.is_connected() {
                session.set_error("请先连接 CAN");
                return true;
            }
            let Some(bus) = bus.as_mut() else {
                session.set_error("请先连接 CAN");
                return true;
            };
            if let Err(err) = session.command(command, now_us, bus) {
                session.set_error(err);
            }
            true
        }
    }
}

fn publish(session: &BusSession, snap: &Mutex<Arc<Snapshot>>, now_us: u64) {
    let fresh = Arc::new(session.snapshot(now_us));
    *lock(snap) = fresh;
}
