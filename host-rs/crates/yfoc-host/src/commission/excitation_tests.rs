use super::*;

fn motor_voltages() -> TrialLimits {
    let page = |values: [u16; 3]| {
        let mut bytes = [0; 6];
        for (dst, value) in bytes.chunks_exact_mut(2).zip(values) {
            dst.copy_from_slice(&value.to_le_bytes());
        }
        bytes
    };
    TrialLimits::from_info(&page([255, 200, 270]), &page([150, 1000, 250]), true).unwrap()
}

#[test]
fn trial_voltages_use_measured_resistance_when_available() {
    let defaults = motor_voltages();
    let auto = EncoderExcitation::default();
    assert_eq!(auto.sweep_trials(defaults, 255, Some(0.25)), [255, 340, 400]);
    assert_eq!(auto.sweep_trials(defaults, 255, Some(0.20)), [255, 330]);
    let explicit = EncoderExcitation {
        sweep_mv: Some(400),
        ..auto
    };
    assert_eq!(explicit.sweep_trials(defaults, 400, Some(0.25)), [400]);
    assert_eq!(defaults.resistance_trial_mv(None), 270);
    assert_eq!(defaults.resistance_trial_mv(Some(0.25)), 225);
    assert_eq!(defaults.resistance_trial_mv(Some(0.143)), 188);
    assert_eq!(defaults.inductance_trial_mv(0.143), 171);
    assert_eq!(defaults.inductance_trial_mv(0.25), 300);
    assert_eq!(defaults.inductance_trial_mv(0.03), 150);
    let board = TrialLimits::for_board(BOARD_YH_JM);
    assert_eq!(auto.sweep_trials(board, 4320, None), [4320]);
    assert_eq!(board.resistance_trial_mv(Some(0.25)), 4750);
    assert_eq!(board.inductance_trial_mv(0.25), 450);
}

#[test]
fn resistance_consistency_uses_the_same_gate_on_lower_voltage_retry() {
    assert!(!resistance_agrees(0.123, 0.148));
    assert!(resistance_agrees(0.132, 0.148));
}

#[test]
fn encoder_auto_increases_only_on_retryable_fits() {
    for (fault, count) in [(false, 256_u16), (false, 128), (true, 256)] {
        let (mut host, mut device) = yfoc_can::virtual_pair();
        let responder = thread::spawn(move || {
            let mut trials: Vec<(u8, i8, i16)> = Vec::new();
            loop {
                let frame = device.recv_timeout(Duration::from_secs(1)).unwrap().unwrap();
                let [op, seq, a, b, c, d, _, _] = frame.data;
                let mut reply = [op, seq, 0, 0, 0, 0, 0, 0];
                match op {
                    START => trials.push((a, b as i8, i16::from_le_bytes([c, d]))),
                    STATUS => {
                        let kind = trials.last().unwrap().0;
                        let [lo, hi] = if kind == DIR { 8_u16 } else { count }.to_le_bytes();
                        let status = if fault {
                            [4, kind, 0, 0, 11, 1]
                        } else {
                            [3, kind, lo, hi, 0, 1]
                        };
                        reply[2..].copy_from_slice(&status);
                    }
                    SAMPLE => {
                        let index = i32::from(u16::from_le_bytes([a, b]));
                        let &(kind, direction, voltage) = trials.last().unwrap();
                        let (angle, electrical) = if kind == DIR {
                            ((10 * index) as u16, 0)
                        } else {
                            let commanded = index * 76 * i32::from(direction);
                            let raw = if voltage < 400 { commanded / 3 } else { commanded };
                            (raw.rem_euclid(16384) as u16, (commanded * 4 * 14) as u16)
                        };
                        reply[2..4].copy_from_slice(&angle.to_le_bytes());
                        reply[6..8].copy_from_slice(&electrical.to_le_bytes());
                    }
                    WRITE => (),
                    STOP => return trials,
                    _ => panic!("unexpected operation {op:#x}"),
                }
                device.send(&Frame { id: 0x481, data: reply }).unwrap();
            }
        });
        let cancel = AtomicBool::new(false);
        let mut link = Link { bus: &mut host, node: 1, cancel: &cancel, seq: 0, token: [1, 0], trace: None };
        let info = Info {
            board: 1,
            limits: motor_voltages(),
            calibrated: false,
            dual: false,
            current_loop: true,
            pole_hint: 14,
            teeth: [0; 2],
            cpr: 16384.0,
            aux_dir: 1.0,
            aux_tol: 0.4,
            gear: 7.75,
            kt: 0.0,
            vbus: 24.0,
            stored_flags: 0,
            abs_unknown: false,
        };
        let result = encoder(
            &mut link, &info, &[0; WORDS], &mut [0; WORDS],
            EncoderExcitation::default(), false, false, &mut |_| {},
        );
        // The responder exits on STOP, so DISABLE is never acknowledged here.
        let _ = link.stop();
        let trials = responder.join().unwrap();
        if fault {
            assert!(result.unwrap_err().contains("超过试验相电流"));
            assert_eq!(trials, [(ENC, 1, 255)]);
        } else if count < 200 {
            assert!(result.unwrap_err().contains("有效编码器样本"));
            assert_eq!(trials, [(ENC, 1, 255), (ENC, -1, 255)]);
        } else {
            assert!(result.unwrap().contains("扫转 400 mV"));
            assert_eq!(trials, [
                (ENC, 1, 255), (ENC, -1, 255), (ENC, 1, 340), (ENC, -1, 340),
                (ENC, 1, 400), (ENC, -1, 400), (DIR, 0, 200),
            ]);
        }
    }
}
