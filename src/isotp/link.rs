use anyhow::{bail, Error};
use std::time::Duration;

use super::bus::CanBus;
use super::frame::{FlowStatus, Pdu};

/// Max payload
const SF_MAX_DATA: usize = 7;
/// Payload bytes first frame
const FF_DATA: usize = 6;
/// Max payload bytes consecutive frame
const CF_DATA: usize = 7;
/// Largest message
const MAX_MESSAGE_LEN: usize = 0xFFF;

/// N_Bs: how long the sender waits for a flow-control frame.
const FC_TIMEOUT: Duration = Duration::from_millis(1000);
/// N_Cr: how long the receiver waits for the next consecutive frame.
const CF_TIMEOUT: Duration = Duration::from_millis(1000);
/// WFTmax: how many FC(Wait) frames in a row the sender accepts.
const MAX_WAIT_FRAMES: u32 = 10;

/// Block size in FC frames (0 = send everything, no further FC).
const RX_BLOCK_SIZE: u8 = 0;
/// STmin in FC frames (0 = no delay between CFs).
const RX_ST_MIN: u8 = 0;

/// Send one complete message.
pub fn send_message(bus: &mut impl CanBus, payload: &[u8]) -> Result<(), Error> {
    if payload.len() <= SF_MAX_DATA {
        return send_pdu(bus, &Pdu::Single { data: payload });
    }
    if payload.len() > MAX_MESSAGE_LEN {
        bail!(
            "message too long for ISO-TP: {} bytes (max {MAX_MESSAGE_LEN})",
            payload.len()
        );
    }

    let (first, rest) = payload.split_at(FF_DATA);
    send_pdu(
        bus,
        &Pdu::First {
            total_len: payload.len() as u16,
            data: first,
        },
    )?;

    let (mut block_size, mut st_min) = wait_for_flow_control(bus)?;
    let mut sent_in_block: u8 = 0;
    let mut sn: u8 = 1;
    for chunk in rest.chunks(CF_DATA) {
        if block_size != 0 && sent_in_block == block_size {
            (block_size, st_min) = wait_for_flow_control(bus)?;
            sent_in_block = 0;
        }
        send_pdu(bus, &Pdu::Consecutive { sn, data: chunk })?;
        sn = sn.wrapping_add(1);
        sent_in_block += 1;
        std::thread::sleep(st_min);
    }
    Ok(())
}
fn send_pdu(bus: &mut impl CanBus, pdu: &Pdu) -> Result<(), Error> {
    let mut vec_data: Vec<u8> = Vec::new();
    pdu.encode(&mut vec_data);
    bus.send(&vec_data)
}
/// Wait for a flow-control frame from the peer.
fn wait_for_flow_control(bus: &mut impl CanBus) -> Result<(u8, Duration), Error> {
    let mut waits = 0;
    loop {
        let frame = bus.recv(FC_TIMEOUT)?;
        let pdu = Pdu::try_from(frame.as_slice())?;
        match pdu {
            Pdu::FlowControl {
                status: FlowStatus::ContinueToSend,
                block_size,
                st_min,
            } => return Ok((block_size, st_min_to_duration(st_min))),
            Pdu::FlowControl {
                status: FlowStatus::Wait,
                ..
            } => {
                waits += 1;
                if waits > MAX_WAIT_FRAMES {
                    bail!("peer sent too many FC(Wait) frames ({waits})");
                }
            }
            Pdu::FlowControl {
                status: FlowStatus::Overflow,
                ..
            } => {
                bail!("peer aborted transfer: FC(Overflow), message too large for its buffer")
            }
            _ => {
                continue;
            }
        }
    }
}

/// Receive one complete message
pub fn recv_message(bus: &mut impl CanBus, timeout: Duration) -> Result<Vec<u8>, Error> {
    // 1. wait for an SF or FF; ignore everything else
    let (total_len, mut buf) = loop {
        let frame = bus.recv(timeout)?;
        let Ok(pdu) = Pdu::try_from(frame.as_slice()) else {
            continue;
        };
        match pdu {
            Pdu::Single { data } => return Ok(data.to_vec()),
            Pdu::First { total_len, data } => break (total_len as usize, data.to_vec()),
            _ => continue,
        }
    };

    send_pdu(
        bus,
        &Pdu::FlowControl {
            status: FlowStatus::ContinueToSend,
            block_size: RX_BLOCK_SIZE,
            st_min: RX_ST_MIN,
        },
    )?;

    let mut expected_sn: u8 = 1;
    while buf.len() < total_len {
        let frame = bus.recv(CF_TIMEOUT)?;
        let Ok(pdu) = Pdu::try_from(frame.as_slice()) else {
            continue;
        };
        match pdu {
            Pdu::Consecutive { sn, data } => {
                if expected_sn == sn {
                    expected_sn = (expected_sn + 1) & 0x0F;
                    let missing = total_len - buf.len();
                    let take = data.len().min(missing);
                    buf.extend_from_slice(&data[..take]);
                } else {
                    bail!("ISO-TP sequence error: expected sn {expected_sn}, got {sn}");
                }
            }
            _ => continue,
        }
    }
    Ok(buf)
}

/// Decode the STmin byte of a flow-control frame (ISO 15765-2):
fn st_min_to_duration(st_min: u8) -> Duration {
    match st_min {
        ..=0x7F => Duration::from_millis(st_min as u64),
        0xF1..=0xF9 => Duration::from_micros((st_min - 0xF0) as u64 * 100),
        _ => Duration::from_millis(127),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::VecDeque;

    /// Fake bus: `recv` hands out prepared frames, `send` records what was sent.
    #[derive(Default)]
    struct MockBus {
        incoming: VecDeque<Vec<u8>>,
        sent: Vec<Vec<u8>>,
    }

    impl MockBus {
        fn with_incoming(frames: &[&[u8]]) -> Self {
            MockBus {
                incoming: frames.iter().map(|f| f.to_vec()).collect(),
                sent: Vec::new(),
            }
        }
    }

    impl CanBus for MockBus {
        fn send(&mut self, data: &[u8]) -> Result<(), Error> {
            self.sent.push(data.to_vec());
            Ok(())
        }

        fn recv(&mut self, _timeout: Duration) -> Result<Vec<u8>, Error> {
            match self.incoming.pop_front() {
                Some(frame) => Ok(frame),
                None => bail!("mock: receive timeout"),
            }
        }
    }

    fn counting_payload(len: usize) -> Vec<u8> {
        (0..len).map(|i| i as u8).collect()
    }

    const FC_CTS_NO_LIMIT: &[u8] = &[0x30, 0x00, 0x00];

    #[test]
    fn st_min_decoding() {
        assert_eq!(st_min_to_duration(0x00), Duration::ZERO);
        assert_eq!(st_min_to_duration(0x14), Duration::from_millis(20));
        assert_eq!(st_min_to_duration(0x7F), Duration::from_millis(127));
        assert_eq!(st_min_to_duration(0xF1), Duration::from_micros(100));
        assert_eq!(st_min_to_duration(0xF9), Duration::from_micros(900));
        assert_eq!(st_min_to_duration(0x80), Duration::from_millis(127)); // reserved
        assert_eq!(st_min_to_duration(0xFA), Duration::from_millis(127)); // reserved
    }

    // ---------- send_message ----------

    #[test]
    fn send_single_frame() {
        let mut bus = MockBus::default();
        send_message(&mut bus, &[1, 2, 3]).unwrap();
        assert_eq!(bus.sent, vec![vec![0x03, 1, 2, 3]]);
    }

    #[test]
    fn send_seven_bytes_is_still_single_frame() {
        let mut bus = MockBus::default();
        send_message(&mut bus, &counting_payload(7)).unwrap();
        assert_eq!(bus.sent, vec![vec![0x07, 0, 1, 2, 3, 4, 5, 6]]);
    }

    #[test]
    fn send_multi_frame() {
        let mut bus = MockBus::with_incoming(&[FC_CTS_NO_LIMIT]);
        send_message(&mut bus, &counting_payload(20)).unwrap();
        assert_eq!(
            bus.sent,
            vec![
                vec![0x10, 0x14, 0, 1, 2, 3, 4, 5],
                vec![0x21, 6, 7, 8, 9, 10, 11, 12],
                vec![0x22, 13, 14, 15, 16, 17, 18, 19],
            ]
        );
    }

    #[test]
    fn send_respects_block_size() {
        // BS = 1: the peer wants a new FC after every single CF.
        let fc_bs1: &[u8] = &[0x30, 0x01, 0x00];
        let mut bus = MockBus::with_incoming(&[fc_bs1, fc_bs1]);
        send_message(&mut bus, &counting_payload(20)).unwrap();
        assert_eq!(bus.sent.len(), 3); // FF + 2 CFs
        assert!(bus.incoming.is_empty(), "both FCs must have been consumed");
    }

    #[test]
    fn send_sequence_number_wraps() {
        // FF (6 bytes) + 17 CFs (7 bytes each)
        let mut bus = MockBus::with_incoming(&[FC_CTS_NO_LIMIT]);
        send_message(&mut bus, &counting_payload(6 + 17 * 7)).unwrap();
        assert_eq!(bus.sent.len(), 18);
        assert_eq!(bus.sent[15][0], 0x2F); // 15th CF: sn 15
        assert_eq!(bus.sent[16][0], 0x20); // 16th CF: sn wraps to 0
        assert_eq!(bus.sent[17][0], 0x21);
    }

    #[test]
    fn send_ignores_non_fc_frames_while_waiting() {
        let mut bus = MockBus::with_incoming(&[&[0x21, 0xAA], FC_CTS_NO_LIMIT]);
        send_message(&mut bus, &counting_payload(10)).unwrap();
        assert_eq!(bus.sent.len(), 2); // FF + 1 CF
    }

    #[test]
    fn send_handles_wait_then_continue() {
        let fc_wait: &[u8] = &[0x31, 0x00, 0x00];
        let mut bus = MockBus::with_incoming(&[fc_wait, fc_wait, FC_CTS_NO_LIMIT]);
        send_message(&mut bus, &counting_payload(10)).unwrap();
        assert_eq!(bus.sent.len(), 2);
        assert!(
            bus.incoming.is_empty(),
            "must wait past both FC(Wait) frames"
        );
    }

    #[test]
    fn send_gives_up_after_too_many_waits() {
        let fc_wait: &[u8] = &[0x31, 0x00, 0x00];
        let waits = vec![fc_wait; MAX_WAIT_FRAMES as usize + 1];
        let mut bus = MockBus::with_incoming(&waits);
        assert!(send_message(&mut bus, &counting_payload(10)).is_err());
    }

    #[test]
    fn send_overflow_is_error() {
        let mut bus = MockBus::with_incoming(&[&[0x32, 0x00, 0x00]]);
        assert!(send_message(&mut bus, &counting_payload(10)).is_err());
    }

    #[test]
    fn send_without_fc_times_out() {
        let mut bus = MockBus::default();
        assert!(send_message(&mut bus, &counting_payload(10)).is_err());
        assert_eq!(bus.sent.len(), 1, "only the FF should have been sent");
    }

    #[test]
    fn send_too_large_is_error() {
        let mut bus = MockBus::default();
        assert!(send_message(&mut bus, &counting_payload(MAX_MESSAGE_LEN + 1)).is_err());
        assert!(bus.sent.is_empty());
    }

    // ---------- recv_message ----------

    const TIMEOUT: Duration = Duration::from_millis(100);

    #[test]
    fn recv_single_frame_with_padding() {
        let mut bus = MockBus::with_incoming(&[&[0x03, 1, 2, 3, 0xCC, 0xCC, 0xCC, 0xCC]]);
        assert_eq!(recv_message(&mut bus, TIMEOUT).unwrap(), vec![1, 2, 3]);
        assert!(bus.sent.is_empty(), "no FC for a single frame");
    }

    #[test]
    fn recv_multi_frame() {
        let mut bus = MockBus::with_incoming(&[
            &[0x10, 0x14, 0, 1, 2, 3, 4, 5],
            &[0x21, 6, 7, 8, 9, 10, 11, 12],
            &[0x22, 13, 14, 15, 16, 17, 18, 19],
        ]);
        assert_eq!(
            recv_message(&mut bus, TIMEOUT).unwrap(),
            counting_payload(20)
        );
        assert_eq!(bus.sent, vec![vec![0x30, RX_BLOCK_SIZE, RX_ST_MIN]]);
    }

    #[test]
    fn recv_strips_padding_from_last_cf() {
        let mut bus = MockBus::with_incoming(&[
            &[0x10, 0x09, 0, 1, 2, 3, 4, 5],
            &[0x21, 6, 7, 8, 0xCC, 0xCC, 0xCC, 0xCC],
        ]);
        assert_eq!(
            recv_message(&mut bus, TIMEOUT).unwrap(),
            counting_payload(9)
        );
    }

    #[test]
    fn recv_wrong_sequence_number_is_error() {
        let mut bus = MockBus::with_incoming(&[
            &[0x10, 0x14, 0, 1, 2, 3, 4, 5],
            &[0x22, 6, 7, 8, 9, 10, 11, 12], // expected sn 1
        ]);
        assert!(recv_message(&mut bus, TIMEOUT).is_err());
    }

    #[test]
    fn recv_ignores_stray_cf_before_start() {
        let mut bus = MockBus::with_incoming(&[&[0x21, 9, 9, 9], &[0x02, 7, 8]]);
        assert_eq!(recv_message(&mut bus, TIMEOUT).unwrap(), vec![7, 8]);
    }

    #[test]
    fn recv_missing_cf_times_out() {
        let mut bus = MockBus::with_incoming(&[&[0x10, 0x14, 0, 1, 2, 3, 4, 5]]);
        assert!(recv_message(&mut bus, TIMEOUT).is_err());
    }

    #[test]
    fn recv_nothing_times_out() {
        let mut bus = MockBus::default();
        assert!(recv_message(&mut bus, TIMEOUT).is_err());
    }
}
