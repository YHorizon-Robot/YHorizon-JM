use super::*;
use super::offline::execute;
use std::f64::consts::TAU;
use yfoc_can::CanError;

const MOTOR_NODE: u8 = 1;
const SAMPLES_PER_SWEEP: u16 = 740;
const EXPECTED_SIN: f32 = -0.004;
const EXPECTED_COS: f32 = 0.027;

#[derive(Clone, Copy, PartialEq, Eq)]
enum Scenario {
    Valid,
    NoHarmonic,
    BadHeldOut,
    Stopped,
    Cancelled,
    MismatchedFirmware,
    CorruptReadback,
    LostCommitAck,
    SavedButApplyFailed,
    BadAux,
    WrongTorqueDirection,
    RetryInitialHarmonic,
    RetryHeldOutHarmonic,
    InconsistentAtEveryVoltage,
    DamagedInitialSample,
    DamagedHeldOutSample,
    TransportHeldOut,
}

struct AutoEncoderBus<'a> {
    cancel: &'a AtomicBool,
    scenario: Scenario,
    saved: Words,
    staged: Words,
    zero_motor_rad: f32,
    reported_calibrated: Option<bool>,
    dual: bool,
    reply: Option<Frame>,
    lose_reply: bool,
    trials: Vec<(u8, i8)>,
    trial_mv: Vec<i16>,
    voltages: [u16; 3],
    writes: Vec<usize>,
    commits: usize,
    readback_words: usize,
    stops: usize,
    drive_held: bool,
}

impl<'a> AutoEncoderBus<'a> {
    fn new(scenario: Scenario, cancel: &'a AtomicBool) -> Self {
        let mut profile = [0; WORDS];
        profile[0] = HAS_ENC | HAS_AUX | HAS_RL | HAS_CURRENT | HAS_PID | HAS_COG;
        profile[1..6]
            .copy_from_slice(&[0.277_f32, 0.000114, 0.000147, 0.35, 690.0].map(f32::to_bits));
        profile[6] = u32::from_le_bytes([14, 1, 1, 8]);
        profile[7] = 2.61_f32.to_bits();
        profile[8..13].copy_from_slice(&[0.017_f32, 0.127, 30.0, 0.0, 0.45].map(f32::to_bits));
        profile[13..16].copy_from_slice(&[
            0.001_f32.to_bits(),
            0.007_f32.to_bits(),
            HARMONIC_MAGIC,
        ]);
        for (index, value) in profile[TABLE..].iter_mut().enumerate() {
            *value = index as u32;
        }
        Self {
            cancel,
            scenario,
            saved: profile,
            staged: [0; WORDS],
            zero_motor_rad: -12.345,
            reported_calibrated: None,
            dual: true,
            reply: None,
            lose_reply: false,
            trials: Vec::new(),
            trial_mv: Vec::new(),
            voltages: [247, 200, 261],
            writes: Vec::new(),
            commits: 0,
            readback_words: 0,
            stops: 0,
            drive_held: false,
        }
    }

    fn sample(&self, index: u16) -> [u16; 3] {
        let &(kind, direction) = self.trials.last().expect("START precedes samples");
        if kind == DIR {
            let step = match self.scenario {
                Scenario::BadAux => i16::from(self.saved[6].to_le_bytes()[2] as i8) * 10,
                Scenario::WrongTorqueDirection => -10,
                _ => 10,
            };
            return [(step * index as i16) as u16, 0, 0];
        }
        let mv = *self.trial_mv.last().unwrap();
        let held_out = self.trials.iter().zip(&self.trial_mv)
            .filter(|((kind, _), voltage)| *kind == ENC && **voltage == mv).count() >= 3;
        let raw_turns = (3907.0
            + if held_out { 1535.0 } else { 0.0 }
            + f64::from(direction) * f64::from(index) * 24.0)
            / 16384.0;
        let raw = raw_turns * TAU;
        let gain = match (self.scenario, held_out) {
            (Scenario::NoHarmonic, _) => 0.0,
            (Scenario::BadHeldOut, true) => -1.0,
            (Scenario::RetryHeldOutHarmonic, true) if mv <= self.voltages[0] as i16 => -1.0,
            (Scenario::RetryInitialHarmonic, _) if direction < 0 && mv <= self.voltages[0] as i16 => 0.20,
            (Scenario::InconsistentAtEveryVoltage, _) if direction < 0 => 0.20,
            _ => 1.0,
        };
        let correction = gain
            * (f64::from(EXPECTED_SIN) * (2.0 * raw).sin()
                + f64::from(EXPECTED_COS) * (2.0 * raw).cos());
        let elec_turns = (14.0 * (raw + correction) + 2.9 + 0.20 * f64::from(direction)) / TAU;
        let aux_turns = if self.scenario == Scenario::BadAux {
            0.0
        } else {
            (0.0625 - 32.0 * raw_turns) / 31.0
        };
        let code = |turns: f64, range: f64| (turns.rem_euclid(1.0) * range).round() as u32 as u16;
        let damaged = index == 25 && (self.scenario == Scenario::DamagedInitialSample
            || (self.scenario == Scenario::DamagedHeldOutSample && held_out));
        [
            if damaged { u16::MAX } else { code(raw_turns, 16384.0) % 16384 },
            code(aux_turns, 16384.0) % 16384,
            code(elec_turns, 65536.0),
        ]
    }
}

impl CanBus for AutoEncoderBus<'_> {
    fn send(&mut self, frame: &Frame) -> Result<(), CanError> {
        assert_eq!(frame.id, 0x200 + u32::from(MOTOR_NODE));
        if let Some(ack) = disable_ack(frame) {
            self.reply = Some(ack);
            return Ok(());
        }
        if frame.data[0] == yfoc_protocol::CMD_GET_STATUS {
            assert!(self.scenario == Scenario::SavedButApplyFailed);
            self.reply = Some(Frame {
                id: yfoc_protocol::ids(MOTOR_NODE).status,
                data: [yfoc_protocol::STATE_FAULT, yfoc_protocol::FAULT_ENCODER as u8, 0, 0, 0, 0, 0, 0],
            });
            return Ok(());
        }
        let [op, seq, arg, variant, a, b, c, d] = frame.data;
        let mut reply = [op, seq, 0, 0, 0, 0, 0, 0];
        match (op, arg) {
            (INFO, 0) => {
                let calibrated = u8::from(
                    self.reported_calibrated
                        .unwrap_or(self.saved[0] & HAS_ENC != 0),
                );
                let (dual, main_teeth, aux_teeth) = if self.dual { (2, 32, 31) } else { (0, 0, 0) };
                reply[2..].copy_from_slice(&[
                    1,
                    1,
                    12 | dual | calibrated,
                    14,
                    main_teeth,
                    aux_teeth,
                ]);
            }
            (INFO, 1) => {
                reply[2..4].copy_from_slice(&[14, 1]);
                reply[4..6].copy_from_slice(&7750_u16.to_le_bytes());
                reply[6..].copy_from_slice(&400_u16.to_le_bytes());
            }
            (INFO, 2) => {
                reply[2..4].copy_from_slice(&24000_u16.to_le_bytes());
                reply[4..6].copy_from_slice(&1200_u16.to_le_bytes());
                reply[6] = self.saved[0] as u8;
            }
            (INFO, 3) => reply[2..6].copy_from_slice(&self.zero_motor_rad.to_le_bytes()),
            (INFO, 4) => {
                for (out, mv) in reply[2..].chunks_exact_mut(2).zip(self.voltages) {
                    out.copy_from_slice(&mv.to_le_bytes());
                }
            }
            (INFO, 5) => {
                if self.scenario == Scenario::MismatchedFirmware {
                    reply[2..6].copy_from_slice(&0xdead_beef_u32.to_le_bytes());
                } else {
                    reply[2..6].copy_from_slice(&HARMONIC_MAGIC.to_le_bytes());
                    reply[6..8].copy_from_slice(&HARMONIC_MAX_MRAD.to_le_bytes());
                }
            }
            (INFO, page @ 6..=7) => reply[2..].copy_from_slice(&info_page(page, TrialLimits::for_board(BOARD_YH_ESC_G4))),
            (PROFILE, 0) => {
                assert!(!self.drive_held, "PROFILE read while trial holds drive");
                self.staged = self.saved;
            }
            (PROFILE, 1) => {
                assert!(!self.drive_held, "PROFILE commit while trial holds drive");
                let final_trial = self.trials.len() - 5;
                assert_eq!(
                    &self.trials[final_trial..],
                    [(ENC, 1), (ENC, -1), (ENC, 1), (ENC, -1), (DIR, 0)]
                );
                assert!(self.trials[..final_trial].iter().all(|(kind, _)| *kind == ENC));
                assert!(self.trial_mv[final_trial..final_trial+4]
                    .iter().all(|mv| *mv == self.trial_mv[final_trial]));
                let bytes: Vec<u8> = self
                    .staged
                    .iter()
                    .flat_map(|word| word.to_le_bytes())
                    .collect();
                assert_eq!(u32::from_le_bytes([a, b, c, d]), crc32fast::hash(&bytes));
                self.saved = self.staged;
                if self.scenario == Scenario::CorruptReadback {
                    self.saved[TABLE + 50] ^= 1;
                }
                self.commits += 1;
                if self.scenario == Scenario::LostCommitAck {
                    self.lose_reply = true;
                    self.cancel.store(true, Ordering::Relaxed);
                }
                if self.scenario == Scenario::SavedButApplyFailed {
                    reply[0] |= 0x80;
                    reply[2] = 5;
                }
            }
            (READ, index) => {
                if self.commits != 0 {
                    self.readback_words += 1;
                }
                reply[2..6].copy_from_slice(&self.staged[usize::from(index)].to_le_bytes())
            }
            (WRITE, index) => {
                let index = usize::from(index);
                self.staged[index] = u32::from_le_bytes([a, b, c, d]);
                self.writes.push(index);
            }
            (START, kind) => {
                if kind == ENC {
                    assert_eq!(
                        &self.staged[13..16],
                        &[0; 3],
                        "each raw sweep disables correction"
                    );
                } else {
                    assert_eq!(kind, DIR);
                    assert_ne!(self.staged[7], self.saved[7]);
                    if matches!(
                        self.scenario,
                        Scenario::BadAux | Scenario::WrongTorqueDirection
                    ) {
                        assert_eq!(
                            self.staged[6], self.saved[6],
                            "main-only DIR keeps saved alignment basis"
                        );
                    }
                    let marker = if self.scenario == Scenario::NoHarmonic {
                        0
                    } else {
                        HARMONIC_MAGIC
                    };
                    assert_eq!(
                        self.staged[15], marker,
                        "direction validates the final staged correction"
                    );
                }
                self.trials.push((kind, variant as i8));
                self.trial_mv.push(i16::from_le_bytes([a, b]));
                self.drive_held = true;
            }
            (STATUS, _) => {
                let &(kind, _) = self.trials.last().expect("START precedes status");
                let count = if kind == ENC { SAMPLES_PER_SWEEP } else { 8 };
                let [lo, hi] = count.to_le_bytes();
                reply[2..].copy_from_slice(&if self.scenario == Scenario::Stopped
                    && self.trials.len() == 3
                {
                    [4, kind, 0, 0, 11, 1]
                } else {
                    [3, kind, lo, hi, 0, 1]
                });
            }
            (SAMPLE, _) => {
                let index = u16::from_le_bytes([arg, variant]);
                if self.scenario == Scenario::TransportHeldOut && self.trials.len() == 3 && index == 10 {
                    return Err(CanError::new("independent encoder sample transport failed"));
                }
                if self.scenario == Scenario::Cancelled && self.trials.len() == 3 && index == 10 {
                    self.cancel.store(true, Ordering::Relaxed);
                }
                for (out, word) in reply[2..].chunks_exact_mut(2).zip(self.sample(index)) {
                    out.copy_from_slice(&word.to_le_bytes());
                }
            }
            (STOP, _) => {
                self.stops += 1;
                self.drive_held = false;
            }
            _ => panic!("unexpected auto-encoder operation {op:#x}, argument {arg}"),
        }
        self.reply = Some(Frame {
            id: 0x480 + u32::from(MOTOR_NODE),
            data: reply,
        });
        Ok(())
    }

    fn recv_timeout(&mut self, _: Duration) -> Result<Option<Frame>, CanError> {
        if std::mem::take(&mut self.lose_reply) {
            self.reply = None;
            return Err(CanError::new("commit acknowledgement lost"));
        }
        Ok(self.reply.take())
    }

    fn shutdown(&mut self) -> Result<(), CanError> {
        Ok(())
    }
}

fn run_auto(bus: &mut AutoEncoderBus<'_>) -> Result<ResultView, String> {
    run_encoder_step(bus, Step::EncoderAuto)
}

fn run_encoder_step(bus: &mut AutoEncoderBus<'_>, step: Step) -> Result<ResultView, String> {
    let cancel = bus.cancel;
    execute(
        bus,
        Action::Run {
            node: MOTOR_NODE,
            step,
            excitation: EncoderExcitation {
                sweep_mv: Some(329),
                direction_mv: Some(200),
            },
        },
        cancel,
        |_| {},
    )
}

#[test]
fn encoder_auto_validates_a_fresh_pair_before_one_full_commit() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::Valid, &cancel);
    let before = bus.saved;
    let zero = bus.zero_motor_rad;
    let result = run_auto(&mut bus).unwrap();
    assert!(result.candidate.is_none());
    assert_eq!(
        bus.trials,
        [(ENC, 1), (ENC, -1), (ENC, 1), (ENC, -1), (DIR, 0)]
    );
    assert_eq!(bus.commits, 1);
    assert!(!bus.drive_held);
    assert_eq!(bus.saved[15], HARMONIC_MAGIC);
    assert!((f32::from_bits(bus.saved[13]) - EXPECTED_SIN).abs() < 0.001);
    assert!((f32::from_bits(bus.saved[14]) - EXPECTED_COS).abs() < 0.001);
    assert_eq!(bus.saved[0], before[0] & !HAS_COG);
    assert_eq!(bus.saved[1..6], before[1..6]);
    assert_eq!(bus.saved[8..13], before[8..13]);
    assert_eq!(bus.saved[TABLE..], before[TABLE..]);
    assert_eq!(bus.zero_motor_rad, zero);
}

#[test]
fn encoder_auto_aborts_without_saving_when_validation_is_unavailable() {
    for scenario in [Scenario::BadHeldOut, Scenario::Stopped, Scenario::Cancelled] {
        let cancel = AtomicBool::new(false);
        let mut bus = AutoEncoderBus::new(scenario, &cancel);
        let before = bus.saved;
        assert!(run_auto(&mut bus).is_err());
        assert!(bus.trials.len() >= 3);
        assert!(bus.trials.iter().all(|&(kind, _)| kind == ENC));
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
        assert!(!bus.drive_held);
        assert!(bus.stops >= 1);
    }
}

#[test]
fn encoder_auto_keeps_zero_correction_for_clean_sweeps() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::NoHarmonic, &cancel);
    let result = run_auto(&mut bus).unwrap();
    assert!(result.candidate.is_none());
    assert_eq!(bus.commits, 1);
    assert_eq!(bus.saved[13..16], [0; 3]);
}

#[test]
fn encoder_auto_commissions_a_fresh_motor_without_saved_gains() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::Valid, &cancel);
    bus.saved = [0; WORDS];
    run_auto(&mut bus).unwrap();
    assert_eq!(bus.commits, 1);
    assert_eq!(bus.saved[0], HAS_ENC | HAS_AUX);
    assert_eq!(bus.saved[1..6], [0; 5]);
    assert_eq!(bus.saved[8..13], [0; 5]);
    assert_eq!(bus.saved[15], HARMONIC_MAGIC);
}

#[test]
fn encoder_auto_rejects_mismatched_firmware_before_start() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::MismatchedFirmware, &cancel);
    let before = bus.saved;
    assert!(run_auto(&mut bus).unwrap_err().contains("补偿"));
    assert!(bus.trials.is_empty());
    assert!(bus.writes.is_empty());
    assert_eq!(bus.commits, 0);
    assert_eq!(bus.saved, before);
}

#[test]
fn encoder_auto_verifies_inactive_table_words_on_readback() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::CorruptReadback, &cancel);
    assert!(run_auto(&mut bus).unwrap_err().contains("回读"));
    assert_eq!(bus.commits, 1);
}

#[test]
fn encoder_auto_reads_back_flash_but_reports_lost_application_confirmation() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::LostCommitAck, &cancel);
    let error = run_auto(&mut bus).unwrap_err();
    assert!(cancel.load(Ordering::Relaxed));
    assert!(error.contains("参数已保存并回读一致"));
    assert!(error.contains("设备应用结果未确认"));
    assert_eq!(bus.commits, 1);
    assert_eq!(bus.readback_words, WORDS);
    assert_eq!(bus.saved[15], HARMONIC_MAGIC);
}

#[test]
fn encoder_auto_reports_an_explicit_fault_even_when_flash_was_written() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::SavedButApplyFailed, &cancel);
    let error = run_auto(&mut bus).unwrap_err();
    assert!(error.contains("驱动故障或传感器未就绪") && error.contains("ENCODER_FAULT"));
    assert!(error.contains("回读与提交值一致") && error.contains("应用未确认"));
    assert_eq!(bus.commits, 1);
    assert_eq!(bus.readback_words, WORDS);
    assert_eq!(bus.saved[15], HARMONIC_MAGIC);
    assert_eq!(bus.saved, bus.staged);
}

#[test]
fn encoder_comp_auto_keeps_saved_alignment_when_aux_sweep_is_bad() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::BadAux, &cancel);
    bus.saved[6] = u32::from_le_bytes([14, 1, (-1_i8) as u8, (-92_i8) as u8]);
    let before = bus.saved;
    let zero = bus.zero_motor_rad;
    let result = run_encoder_step(&mut bus, Step::EncoderCompAuto).unwrap();
    assert!(result.candidate.is_none());
    assert_eq!(
        bus.trials,
        [(ENC, 1), (ENC, -1), (ENC, 1), (ENC, -1), (DIR, 0)]
    );
    assert_eq!(bus.commits, 1);
    assert_eq!(bus.readback_words, WORDS);
    assert_eq!(bus.saved[0], before[0] & !HAS_COG);
    assert_eq!(bus.saved[1..7], before[1..7]);
    assert_ne!(bus.saved[7], before[7]);
    assert_eq!(bus.saved[8..13], before[8..13]);
    assert!((f32::from_bits(bus.saved[13]) - EXPECTED_SIN).abs() < 0.001);
    assert!((f32::from_bits(bus.saved[14]) - EXPECTED_COS).abs() < 0.001);
    assert_eq!(bus.saved[15], HARMONIC_MAGIC);
    assert_eq!(bus.saved[TABLE..], before[TABLE..]);
    assert_eq!(bus.zero_motor_rad, zero);

    let mut full_calibration = AutoEncoderBus::new(Scenario::BadAux, &cancel);
    full_calibration.saved = before;
    let error = run_auto(&mut full_calibration).unwrap_err();
    assert!(error.contains("游标"), "{error}");
    assert_eq!(full_calibration.commits, 0);
    assert_eq!(full_calibration.saved, before);
}

#[test]
fn encoder_comp_auto_preserves_the_single_encoder_alignment_word() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::Valid, &cancel);
    bus.dual = false;
    bus.saved[0] &= !HAS_AUX;
    bus.saved[6] = u32::from_le_bytes([14, 1, 1, 109]);
    let before = bus.saved;
    run_encoder_step(&mut bus, Step::EncoderCompAuto).unwrap();
    assert_eq!(bus.commits, 1);
    assert_eq!(bus.saved[0], before[0] & !HAS_COG);
    assert_eq!(bus.saved[6], before[6]);
}

#[test]
fn encoder_comp_auto_requires_valid_saved_alignment_before_moving() {
    let cancel = AtomicBool::new(false);
    for (flags, axis, reported_calibrated) in [
        (HAS_ENC | HAS_AUX, [14, 1, 1, 8], false),
        (HAS_AUX, [14, 1, 1, 8], true),
        (HAS_ENC, [14, 1, 1, 8], true),
        (HAS_ENC | HAS_AUX, [1, 1, 1, 8], true),
        (HAS_ENC | HAS_AUX, [31, 1, 1, 8], true),
        (HAS_ENC | HAS_AUX, [14, 0, 1, 8], true),
        (HAS_ENC | HAS_AUX, [14, 1, 0, 8], true),
    ] {
        let mut bus = AutoEncoderBus::new(Scenario::Valid, &cancel);
        bus.saved[0] = flags;
        bus.saved[6] = u32::from_le_bytes(axis);
        bus.reported_calibrated = Some(reported_calibrated);
        let before = bus.saved;
        assert!(
            run_encoder_step(&mut bus, Step::EncoderCompAuto).is_err(),
            "invalid {flags:#x}/{axis:?}"
        );
        assert!(bus.trials.is_empty());
        assert!(bus.writes.is_empty());
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
    }
}

#[test]
fn encoder_comp_auto_rejects_different_pole_pairs_or_encoder_direction() {
    let cancel = AtomicBool::new(false);
    for axis in [[13, 1, 1, 8], [14, (-1_i8) as u8, 1, 8]] {
        let mut bus = AutoEncoderBus::new(Scenario::Valid, &cancel);
        bus.saved[6] = u32::from_le_bytes(axis);
        let before = bus.saved;
        let error = run_encoder_step(&mut bus, Step::EncoderCompAuto).unwrap_err();
        assert!(
            error.contains("极对数") || error.contains("方向"),
            "{error}"
        );
        assert_eq!(&bus.trials[..2], &[(ENC, 1), (ENC, -1)]);
        assert!(bus.trials.iter().all(|&(kind, _)| kind == ENC));
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
    }
}

#[test]
fn encoder_comp_auto_rejects_a_torque_direction_mismatch_without_saving() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::WrongTorqueDirection, &cancel);
    let before = bus.saved;
    let error = run_encoder_step(&mut bus, Step::EncoderCompAuto).unwrap_err();
    assert!(error.contains("转矩方向"), "{error}");
    assert_eq!(
        bus.trials,
        [(ENC, 1), (ENC, -1), (ENC, 1), (ENC, -1), (DIR, 0)]
    );
    assert_eq!(bus.commits, 0);
    assert_eq!(bus.saved, before);
    assert!(!bus.drive_held);
}

fn configure_4310_budget(bus: &mut AutoEncoderBus<'_>) {
    bus.dual = false;
    bus.saved[0] &= !HAS_AUX;
    bus.saved[1] = 0.525851_f32.to_bits();
    bus.voltages = [808, 475, 855];
}

fn run_default_auto(bus: &mut AutoEncoderBus<'_>, step: Step) -> (Result<ResultView, String>, Vec<String>) {
    let cancel = bus.cancel;
    let mut messages = Vec::new();
    let result = execute(bus, Action::Run { node: MOTOR_NODE, step,
        excitation: EncoderExcitation::default() }, cancel, |message| messages.push(message));
    (result, messages)
}

#[test]
fn encoder_auto_retries_complete_harmonic_validation_within_the_measured_current_budget() {
    for (scenario, first_attempt_sweeps) in [
        (Scenario::RetryInitialHarmonic, 2), (Scenario::RetryHeldOutHarmonic, 4),
    ] {
        for step in [Step::EncoderAuto, Step::EncoderCompAuto] {
            let cancel = AtomicBool::new(false);
            let mut bus = AutoEncoderBus::new(scenario, &cancel);
            configure_4310_budget(&mut bus);
            let before = bus.saved;
            let (result, messages) = run_default_auto(&mut bus, step);
            let result = result.unwrap();
            assert!(result.summary.contains("扫转 867 mV"), "{}", result.summary);
            let mut expected = vec![808; first_attempt_sweeps];
            expected.extend([867, 867, 867, 867, 475]);
            assert_eq!(bus.trial_mv, expected);
            assert!(messages.iter().any(|message| message.contains("重新辨识和独立验证")));
            let stage = if first_attempt_sweeps == 2 { "初次正反扫转" } else { "初次对独立正向重复性" };
            assert!(messages.iter().any(|message| message.contains(stage)), "{messages:?}");
            assert_eq!(bus.commits, 1);
            assert!((f32::from_bits(bus.saved[13]) - EXPECTED_SIN).abs() < 0.001);
            assert!((f32::from_bits(bus.saved[14]) - EXPECTED_COS).abs() < 0.001);
            assert_eq!(bus.saved[1..6], before[1..6]);
            assert_eq!(bus.saved[8..13], before[8..13]);
            assert_eq!(bus.saved[TABLE..], before[TABLE..]);
            assert_eq!(bus.saved[0], before[0] & !HAS_COG);
            assert!(!bus.drive_held);
        }
    }
}

#[test]
fn encoder_auto_does_not_save_or_silently_disable_harmonic_after_bounded_quality_retries() {
    for measured_resistance in [true, false] {
        let cancel = AtomicBool::new(false);
        let mut bus = AutoEncoderBus::new(Scenario::InconsistentAtEveryVoltage, &cancel);
        configure_4310_budget(&mut bus);
        if !measured_resistance { bus.saved[0] &= !HAS_RL; }
        let before = bus.saved;
        let (result, _) = run_default_auto(&mut bus, Step::EncoderAuto);
        let error = result.unwrap_err();
        assert!(error.contains("已用尽有界激励档"), "{error}");
        assert!(error.contains("初次正反扫转方向相关二阶分量"), "{error}");
        assert!(error.contains("上限") && error.contains("幅值"));
        let expected = if measured_resistance { vec![808,808,867,867] }
                       else { vec![808,808,1077,1077,1269,1269] };
        assert_eq!(bus.trial_mv, expected);
        assert!(bus.trials.iter().all(|(kind, _)| *kind == ENC));
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
        assert!(!bus.drive_held);
    }
}

#[test]
fn encoder_auto_explicit_voltage_never_increases_on_harmonic_quality_failure() {
    let cancel = AtomicBool::new(false);
    let mut bus = AutoEncoderBus::new(Scenario::InconsistentAtEveryVoltage, &cancel);
    let before = bus.saved;
    let error = run_auto(&mut bus).unwrap_err();
    assert!(error.contains("329 mV") && error.contains("方向相关二阶分量"));
    assert_eq!(bus.trial_mv, [329,329]);
    assert_eq!(bus.commits, 0);
    assert_eq!(bus.saved, before);
}

#[test]
fn encoder_auto_never_raises_voltage_after_corrupt_samples_transport_fault_or_cancel() {
    for scenario in [Scenario::DamagedInitialSample, Scenario::DamagedHeldOutSample,
        Scenario::TransportHeldOut, Scenario::Stopped, Scenario::Cancelled] {
        let cancel = AtomicBool::new(false);
        let mut bus = AutoEncoderBus::new(scenario, &cancel);
        configure_4310_budget(&mut bus);
        let before = bus.saved;
        let (result, messages) = run_default_auto(&mut bus, Step::EncoderAuto);
        let error = result.unwrap_err();
        assert!(error.contains("未提高激励"), "{error}");
        assert!(bus.trial_mv.iter().all(|mv| *mv == 808));
        assert!(bus.trials.iter().all(|(kind, _)| *kind == ENC));
        assert!(!messages.iter().any(|message| message.contains("重新辨识和独立验证")));
        assert_eq!(bus.commits, 0);
        assert_eq!(bus.saved, before);
        assert!(!bus.drive_held);
    }
}
