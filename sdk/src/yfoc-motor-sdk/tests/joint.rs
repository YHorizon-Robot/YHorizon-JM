use std::time::Duration;
use yfoc_motor_sdk::can::{virtual_pair, CanBus, Frame};
use yfoc_motor_sdk::protocol::{self as p, ids, pack_mgmt, pack_position, Ids};
use yfoc_motor_sdk::{ControlMode, Joint};

/// 模拟设备应答 discover：设备信息两页和电流配置三页。
fn answer_discover(peer: &mut dyn CanBus, ids: Ids) {
    for page in [p::DEVICE_INFO_BASIC, p::DEVICE_INFO_EXT] {
        let req = peer.recv_timeout(Duration::from_secs(1)).unwrap().unwrap();
        assert_eq!((req.id, req.data[0], req.data[2]), (ids.mgmt, p::CMD_GET_DEVICE_INFO, page));
        let mut data = pack_mgmt(p::CMD_GET_DEVICE_INFO, req.data[1], 0);
        data[4] = if page == p::DEVICE_INFO_BASIC { 1 } else { p::XCAP_SYNC as u8 };
        data[5] = p::CAP_CURRENT_LOOP;
        peer.send(&Frame { id: ids.ack, data }).unwrap();
    }
    for page in 0..3u8 {
        let req = peer.recv_timeout(Duration::from_secs(1)).unwrap().unwrap();
        assert_eq!((req.id, req.data[0], req.data[2]), (ids.mgmt, p::CMD_GET_CURRENT_CONFIG, page));
        let words: [u16; 3] = match page {
            0 => [2000, 5000, 500],
            1 => [1000, 100, 20000],
            _ => [100, 800, 1],
        };
        let mut data = [page, req.data[1], 0, 0, 0, 0, 0, 0];
        for (i, w) in words.iter().enumerate() {
            data[2 + 2 * i..4 + 2 * i].copy_from_slice(&w.to_le_bytes());
        }
        if page == 2 {
            data[p::CURRENT_CONFIG_TORQUE_EXP_BYTE] = 1;
        }
        peer.send(&Frame { id: ids.current_config, data }).unwrap();
    }
}

#[test]
fn validates_node_and_targets_before_sending() {
    let (mut bus, mut peer) = virtual_pair();
    for id in [0, 64, 255] {
        assert!(Joint::new(&mut bus, id).is_err());
    }
    let mut joint = Joint::new(&mut bus, 63).unwrap();
    for (rad, speed) in [
        (f64::NAN, 0.1),
        (1e9, 0.1),
        (0.0, -2.0),
        (0.0, f64::INFINITY),
    ] {
        assert!(joint.set_position(rad, speed).is_err());
    }
    assert!(joint.set_velocity(f64::NAN).is_err());
    assert_eq!(peer.recv_timeout(Duration::ZERO).unwrap(), None);
}

#[test]
fn position_updates_are_individual_frames_and_stop_is_acknowledged() {
    let (bus, mut peer) = virtual_pair();
    let ids = ids(7);
    let mut joint = Joint::new(bus, 7).unwrap();
    let endpoint = std::thread::spawn(move || {
        let next =
            |bus: &mut dyn CanBus| bus.recv_timeout(Duration::from_secs(1)).unwrap().unwrap();
        answer_discover(&mut peer, ids);
        let cmd = next(&mut peer);
        assert_eq!(cmd.id, ids.mgmt);
        assert_eq!(cmd.data[0], p::CMD_SET_MODE);
        assert_eq!(cmd.data[2], p::MODE_POSITION);
        peer.send(&Frame {
            id: ids.ack,
            data: pack_mgmt(p::CMD_SET_MODE, cmd.data[1], 0),
        })
        .unwrap();
        assert_eq!(next(&mut peer).data[0], p::CMD_GET_STATUS);
        let mut status = [0; 8];
        status[7] = p::MODE_POSITION << 5;
        peer.send(&Frame {
            id: ids.status,
            data: status,
        })
        .unwrap();
        for pos in [0.1, 0.2] {
            assert_eq!(
                next(&mut peer),
                Frame {
                    id: ids.pos,
                    data: pack_position(pos, 1.0)
                }
            );
            let mut feedback = [0; 8];
            feedback[..4].copy_from_slice(&((pos / p::POS_LSB).round() as i32).to_le_bytes());
            peer.send(&Frame {
                id: ids.fb,
                data: feedback,
            })
            .unwrap();
        }
        let disable = next(&mut peer);
        assert_eq!((disable.id, disable.data[0]), (ids.mgmt, p::CMD_DISABLE));
        peer.send(&Frame {
            id: ids.ack,
            data: disable.data,
        })
        .unwrap();
    });
    joint.discover().unwrap();
    assert_eq!(joint.torque_scale().unwrap().exponent(), 1);
    assert!(joint.ext_caps().sync);
    joint.set_mode(ControlMode::Position).unwrap();
    for pos in [0.1, 0.2] {
        joint.set_position(pos, 1.0).unwrap();
        let sample = joint
            .recv_feedback(Duration::from_millis(500))
            .unwrap()
            .unwrap();
        assert!((sample.pos - pos).abs() < 1e-8);
    }
    joint.disable().unwrap();
    endpoint.join().unwrap();
}
