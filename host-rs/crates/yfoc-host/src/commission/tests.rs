use super::*;
use super::offline::execute;

#[test]
fn encoder_harmonic_preview_commit_clear_and_format_check() {
    use yfoc_can::CanError;

    struct ProfileBus {
        saved: Words, staged: Words, reply: Option<Frame>,
        page5: [u8; 6], written: Vec<usize>, commits: usize, corrupt_readback: bool,
    }
    impl CanBus for ProfileBus {
        fn send(&mut self, frame: &Frame) -> Result<(), CanError> {
            let [op, seq, arg, _, a, b, c, d] = frame.data;
            let mut reply = [op, seq, 0, 0, 0, 0, 0, 0];
            match (op, arg) {
                (INFO, 0) => reply[2..].copy_from_slice(&[1, 1, 1, 14, 0, 0]),
                (INFO, 1) => {
                    reply[2] = 14;
                    reply[4..6].copy_from_slice(&7750_u16.to_le_bytes());
                }
                (INFO, 2) => reply[6] = self.saved[0] as u8,
                (INFO, 5) => reply[2..].copy_from_slice(&self.page5),
                (INFO, 4 | 6 | 7) => reply[2..].copy_from_slice(&info_page(arg, TrialLimits::for_board(BOARD_YH_JM))),
                (PROFILE, 0) => self.staged = self.saved,
                (PROFILE, 1) => {
                    let bytes: Vec<_> = self.staged.iter().flat_map(|v| v.to_le_bytes()).collect();
                    assert_eq!(u32::from_le_bytes([a,b,c,d]), crc32fast::hash(&bytes));
                    self.saved = self.staged;
                    if self.corrupt_readback { self.saved[TABLE + 50] ^= 1; }
                    self.commits += 1;
                }
                (READ, i) => reply[2..6].copy_from_slice(&self.staged[usize::from(i)].to_le_bytes()),
                (WRITE, i) => {
                    self.staged[usize::from(i)] = u32::from_le_bytes([a,b,c,d]);
                    self.written.push(usize::from(i));
                }
                _ => panic!("unexpected command {op:#x}, argument {arg}"),
            }
            self.reply = Some(Frame { id: 0x481, data: reply });
            Ok(())
        }
        fn recv_timeout(&mut self, _: Duration) -> Result<Option<Frame>, CanError> { Ok(self.reply.take()) }
        fn shutdown(&mut self) -> Result<(), CanError> { Ok(()) }
    }

    let mut original = std::array::from_fn(|i| 0x00300001 + i as u32);
    original[0] = HAS_ENC | HAS_RL; // Inactive table words must survive as well.
    original[13..16].fill(0);
    let mut bus = ProfileBus {
        saved: original, staged: [0; WORDS], reply: None, page5: [0; 6],
        written: vec![], commits: 0, corrupt_readback: false,
    };
    let cancel = AtomicBool::new(false);
    let run = |bus: &mut ProfileBus, action| execute(bus, action, &cancel, |_| {});
    let action = |s, c| Action::EncoderHarmonic { node: 1, correction: EncoderHarmonic::new(s, c).unwrap() };
    assert!(run(&mut bus, action(-0.00457, 0.02750)).is_err());
    bus.page5[..4].copy_from_slice(&HARMONIC_MAGIC.to_le_bytes());
    bus.page5[4..].copy_from_slice(&50_u16.to_le_bytes());
    let mut expected = original;
    expected[13..16].copy_from_slice(&[(-0.00457f32).to_bits(), 0.02750f32.to_bits(), HARMONIC_MAGIC]);
    let candidate = run(&mut bus, action(-0.00457, 0.02750)).unwrap().candidate.unwrap();
    assert_eq!(candidate.after, expected);
    assert!(bus.written.is_empty());
    assert_eq!(bus.commits, 0);
    bus.page5[4] = 51;
    assert!(run(&mut bus, Action::Save(candidate.clone())).is_err());
    assert!(bus.written.is_empty());
    bus.page5[4] = 50;
    run(&mut bus, Action::Save(candidate)).unwrap();
    assert_eq!(bus.saved, expected);
    assert_eq!(bus.written, [13, 14, 15]);
    assert!(run(&mut bus, action(-0.00457, 0.02750)).unwrap().candidate.is_none());
    assert_eq!(bus.commits, 1);
    let clear = run(&mut bus, action(-0.0, 0.0)).unwrap().candidate.unwrap();
    run(&mut bus, Action::Save(clear)).unwrap();
    assert_eq!(bus.saved, original);
    let candidate = run(&mut bus, action(0.0, 0.05)).unwrap().candidate.unwrap();
    bus.corrupt_readback = true;
    assert!(run(&mut bus, Action::Save(candidate)).unwrap_err().contains("完整参数回读"));
}

#[test]
fn encoder_harmonic_cli_requires_a_finite_bounded_pair() {
    use crate::cli::Args;
    use clap::Parser;

    let parsed = |step, s, c| Args::try_parse_from([
        "yfoc-host", "--commission", step, "--encoder-harmonic-sin-rad", s,
        "--encoder-harmonic-cos-rad", c,
    ]);
    assert!(Args::try_parse_from(["yfoc-host", "--commission", "encoder-comp"]).is_err());
    assert!(Args::try_parse_from(["yfoc-host", "--commission", "encoder-comp",
                                  "--encoder-harmonic-sin-rad", "0"]).is_err());
    let args = parsed("encoder-comp", "-0.00457", "0.02750").unwrap();
    assert!(!args.commission_arm && !args.commission_save);
    assert_eq!(args.commission, Some(Step::EncoderComp));
    assert_eq!(args.encoder_harmonic_sin_rad, Some(-0.00457));
    for (s, c) in [(0.04, 0.04), (0.0, f32::INFINITY), (f32::NAN, 0.0)] {
        assert!(EncoderHarmonic::new(s, c).is_err());
    }
}

#[test]
fn encoder_excitation_defaults_and_board_limits() {
    let default = EncoderExcitation::default();
    let g4 = TrialLimits::for_board(BOARD_YH_ESC_G4);
    let jm = TrialLimits::for_board(BOARD_YH_JM);
    let jm2 = TrialLimits::for_board(yfoc_protocol::BOARD_YH_JM2);
    assert_eq!(default.resolve(g4).unwrap(), (260, 200));
    assert_eq!(default.resolve(jm).unwrap(), (4320, 2200));
    assert_eq!(default.resolve(jm2).unwrap(), (2900, 1500));
    assert_eq!([g4.resistance_mv, jm.resistance_mv, jm2.resistance_mv], [300, 4750, 2500]);
    let custom = EncoderExcitation {
        sweep_mv: Some(250),
        direction_mv: Some(230),
    };
    assert_eq!(custom.resolve(g4).unwrap(), (250, 230));
    assert!(custom.resolve(jm2).is_err());
    assert!(EncoderExcitation {
        sweep_mv: Some(149),
        ..custom
    }
    .resolve(g4)
    .is_err());
    assert!(EncoderExcitation {
        direction_mv: Some(3010),
        ..custom
    }
    .resolve(g4)
    .is_err());
}

#[test]
fn encoder_excitation_is_sent_for_both_sweeps_and_direction_check() {
    let (mut host, mut device) = yfoc_can::virtual_pair();
    let responder = thread::spawn(move || {
        let mut trials = Vec::new();
        loop {
            let frame = device
                .recv_timeout(Duration::from_secs(1))
                .unwrap()
                .unwrap();
            let [op, seq, a, b, c, d, _, _] = frame.data;
            let mut reply = [0; 8];
            reply[..2].copy_from_slice(&[op, seq]);
            match op {
                INFO => match a {
                    0 => reply[2..].copy_from_slice(&[1, 1, 12, 14, 0, 0]),
                    1 => {
                        reply[2] = 14;
                        reply[4..6].copy_from_slice(&7750_u16.to_le_bytes());
                    }
                    2 => reply[2..4].copy_from_slice(&24000_u16.to_le_bytes()), // Unknown Kt.
                    4 => {
                        for (dst, mv) in reply[2..].chunks_exact_mut(2).zip([281_u16, 200, 297]) {
                            dst.copy_from_slice(&mv.to_le_bytes());
                        }
                    }
                    5..=7 => reply[2..].copy_from_slice(&info_page(a, TrialLimits::for_board(BOARD_YH_ESC_G4))),
                    _ => panic!("unknown INFO page {a}"),
                },
                START => trials.push((a, b as i8, i16::from_le_bytes([c, d]))),
                STATUS => {
                    let kind = trials.last().unwrap().0;
                    let count = if kind == DIR { 8_u16 } else { 256 };
                    let [lo, hi] = count.to_le_bytes();
                    reply[2..].copy_from_slice(&[3, kind, lo, hi, 0, 1]);
                }
                SAMPLE => {
                    let index = i32::from(u16::from_le_bytes([a, b]));
                    let &(kind, direction, _) = trials.last().unwrap();
                    let (angle, electrical) = if kind == DIR {
                        ((10 * index) as u16, 0)
                    } else {
                        let counts = index * 76 * i32::from(direction);
                        (counts.rem_euclid(16384) as u16, (counts * 4 * 14) as u16)
                    };
                    reply[2..4].copy_from_slice(&angle.to_le_bytes());
                    reply[6..8].copy_from_slice(&electrical.to_le_bytes());
                }
                WRITE => (),
                STOP => return trials,
                _ => panic!("unexpected request {op:#x}"),
            }
            device
                .send(&Frame {
                    id: 0x481,
                    data: reply,
                })
                .unwrap();
        }
    });
    let cancel = AtomicBool::new(false);
    let mut link = Link {
        bus: &mut host,
        node: 1,
        cancel: &cancel,
        seq: 0,
        token: [1, 0], trace: None,
    };
    let info = link.info().unwrap();
    assert_eq!(info.kt, 0.0);
    assert_eq!(info.limits.resistance_mv, 297);
    let result = encoder(
        &mut link,
        &info,
        &[0; WORDS],
        &mut [0; WORDS],
        EncoderExcitation::default(),
        false,
        false,
        &mut |_| {},
    );
    host.send(&Frame {
        id: 0x201,
        data: [STOP, 0, 0, 0, 0, 0, 0, 0],
    })
    .unwrap();
    assert!(result.unwrap().contains("14 极对"));
    assert_eq!(
        responder.join().unwrap(),
        [(ENC, 1, 281), (ENC, -1, 281), (DIR, 0, 200)]
    );
}

#[test]
fn commissioning_bandwidths_match_validated_boards() {
    assert_eq!(current_bandwidths(1), &[180.0, 260.0, 350.0, 425.0]);
    for board in [2, 3] {
        assert_eq!(current_bandwidths(board), &[180.0, 260.0, 350.0]);
    }
}

#[test]
fn current_pi_score_requires_every_round_and_uses_the_median() {
    let mut c = CurrentCandidate {
        bandwidth: 425.0,
        kp: 2.7,
        ki: 8200.0,
        scores: vec![4.0, 0.1],
    };
    assert_eq!(c.median_score(3), None);
    c.scores.push(3.6);
    assert_eq!(c.median_score(3), Some(3.6));
}

#[test]
fn saving_rl_invalidates_tuning_and_cogging_on_readback_and_export() {
    let mut before = [0; WORDS];
    before[0] = HAS_ENC | HAS_AUX | HAS_RL | HAS_CURRENT | HAS_PID | HAS_COG;
    before[1..6].copy_from_slice(&[3.0, 0.0009, 0.0011, 2.2, 6700.0].map(f32::to_bits));
    before[6] = u32::from_le_bytes([14, 255, 1, 0]);
    before[7] = 0.4f32.to_bits();
    before[8..13].copy_from_slice(&[0.01, 0.1, 30.0, 0.0, 0.0].map(f32::to_bits));
    before[TABLE] = 10;
    let mut after = before;
    set_motor_rl(&mut after, 3.1, 0.001, 0.0012);
    assert_eq!(after[0], HAS_ENC | HAS_AUX | HAS_RL);
    assert_eq!(&after[4..], &before[4..]);

    let (mut host, mut device) = yfoc_can::virtual_pair();
    let responder = thread::spawn(move || {
        let mut saved = before;
        let mut staged = saved;
        loop {
            let frame = device
                .recv_timeout(Duration::from_secs(5))
                .unwrap()
                .unwrap();
            let [op, seq, index, _, a, b, c, d] = frame.data;
            let mut reply = [0; 8];
            reply[..2].copy_from_slice(&[op, seq]);
            match (op, index) {
                (INFO, 0) => reply[2..].copy_from_slice(&[1, 1, 7, 14, 30, 31]),
                (INFO, 1) => {
                    reply[2] = 14;
                    reply[4..6].copy_from_slice(&7750_u16.to_le_bytes());
                }
                (INFO, 2) => reply[6] = saved[0] as u8,
                (INFO, 3) => (),
                (INFO, 4..=7) => reply[2..].copy_from_slice(&info_page(index, TrialLimits::for_board(BOARD_YH_JM))),
                (INFO, INFO_PAGE_PIPE_OUTER) => {
                    reply[0] |= OP_ERROR;
                    reply[2] = ERR_INVALID;
                }
                (PROFILE, 0) => staged = saved,
                (PROFILE, 1) => {
                    let bytes: Vec<_> = staged.iter().flat_map(|v| v.to_le_bytes()).collect();
                    assert_eq!(u32::from_le_bytes([a, b, c, d]), crc32fast::hash(&bytes));
                    saved = staged;
                }
                (WRITE, i) => staged[usize::from(i)] = u32::from_le_bytes([a, b, c, d]),
                (READ, i) => reply[2..6].copy_from_slice(&staged[usize::from(i)].to_le_bytes()),
                _ => panic!("unexpected request {op:#x}, index {index}"),
            }
            device
                .send(&Frame {
                    id: 0x481,
                    data: reply,
                })
                .unwrap();
            if (op, index) == (INFO, 3) {
                return saved;
            }
        }
    });
    let cancel = AtomicBool::new(false);
    let run = |host: &mut dyn CanBus, action| execute(host, action, &cancel, |_| {}).unwrap();
    let initial = run(
        &mut host,
        Action::Run {
            node: 1,
            step: Step::Inspect,
            excitation: EncoderExcitation::default(),
        },
    );
    assert_eq!(initial.flags, before[0]);
    assert!(initial.summary.contains("减速比 7.75，"));
    let candidate = Candidate {
        node: 1,
        board: 1,
        step: Step::Rl,
        responses: Vec::new(),
        geometry: Geometry { gear: 7.75, pole_hint: 14, dual: true, teeth: [30, 31], cpr: 16384.0, aux_dir: 0.0 },
        before,
        after,
    };
    assert_eq!(run(&mut host, Action::Save(candidate)).flags, after[0]);

    let path = std::env::temp_dir().join(format!("yfoc-rl-export-{}.json", std::process::id()));
    run(
        &mut host,
        Action::Export {
            node: 1,
            path: path.clone(),
        },
    );
    let contents = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    let json: Value = serde_json::from_slice(&contents).unwrap();
    assert_eq!(responder.join().unwrap(), after);
    assert_eq!(json["stored_flags"], after[0]);
    assert_eq!(json["encoder"]["pole_pairs"], 14);
    assert_eq!(json["motor_rl"]["phase_resistance_ohm"], 3.1f32 as f64);
    for field in ["current_pi", "velocity_pi", "position_pid"] {
        assert_eq!(json[field]["autotuned"], false);
    }
    assert_eq!(json["cogging"]["enabled"], false);
    assert_eq!(json["cogging"]["iq_ma"], Value::Null);
}

#[test]
fn staging_rejects_non_finite_float_words_only_where_they_are_floats() {
    let mut words = [0; WORDS];
    assert!(check_words(&words).is_ok());
    words[7] = f32::NAN.to_bits();
    assert!(check_words(&words).unwrap_err().contains("参数字 7"));
    words[7] = 0;
    words[13] = f32::INFINITY.to_bits();
    assert!(check_words(&words).is_ok(), "harmonic words are inactive without the marker");
    words[15] = HARMONIC_MAGIC;
    assert!(check_words(&words).is_err());
    words[13] = 0;
    words[W_J] = f32::NAN.to_bits();
    assert!(check_words(&words).is_ok(), "extension words are inactive without PRF2");
    words[W_EXT_MAGIC] = EXT_MAGIC;
    assert!(check_words(&words).unwrap_err().contains(&format!("参数字 {W_J}")));
}

#[test]
fn outer_frequency_packs_deci_hertz_and_rejects_the_edges() {
    assert_eq!(outer_frequency_payload(24.0).unwrap(), [PROFILE_DESIGN, 0, 0xF0, 0x00, 0, 0]);
    assert_eq!(outer_frequency_payload(4.0).unwrap()[2..4], [40, 0]);
    assert_eq!(outer_frequency_payload(80.0).unwrap()[2..4], [0x20, 0x03]);
    assert_eq!(outer_frequency_payload(24.04).unwrap()[2..4], 240_u16.to_le_bytes());
    assert!(outer_frequency_payload(3.9).is_err());
    assert!(outer_frequency_payload(80.1).is_err());
    assert!(outer_frequency_payload(f32::NAN).is_err());
}
