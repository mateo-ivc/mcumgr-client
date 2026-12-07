mod bus;
mod frame;
mod link;

use std::time::Duration;

use anyhow::{bail, Context, Error};

use crate::isotp::bus::SocketCanBus;
use crate::transfer::Transport;

use crate::nmp_hdr::{NmpGroup, NmpHdr, NmpOp};
#[derive(Debug, Clone)]
pub struct IsoTpSpecs {
    pub interface_name: String,
    pub tx_id: u32,
    pub rx_id: u32,
    pub extended: bool,
    pub fd: bool,
    pub tx_dl: u8,
    pub timeout_s: u32,
    pub mtu: usize,
}

impl Default for IsoTpSpecs {
    fn default() -> Self {
        IsoTpSpecs {
            interface_name: String::from("vcan0"),
            tx_id: 0x180,
            rx_id: 0x80,
            extended: false,
            fd: false,
            tx_dl: 8,
            timeout_s: 10,
            mtu: 1024,
        }
    }
}

pub struct IsoTpTransport {
    bus: SocketCanBus,
    timeout: Duration,
    mtu: usize,
    seq: u8,
}

impl IsoTpTransport {
    pub fn new(specs: &IsoTpSpecs) -> Result<Self, Error> {
        let bus = SocketCanBus::open(
            &specs.interface_name,
            specs.tx_id,
            specs.rx_id,
            specs.extended,
        )?;

        Ok(Self {
            bus,
            timeout: Duration::from_secs(specs.timeout_s as u64),
            mtu: specs.mtu,
            seq: 0,
        })
    }

    fn next_seq(&mut self) -> u8 {
        let seq = self.seq;
        self.seq = self.seq.wrapping_add(1);
        seq
    }

    fn encode_smp_header(op: NmpOp, group: NmpGroup, id: u8, len: u16, seq: u8) -> [u8; 8] {
        let version: u8 = 1; // SMP v2
        let byte0 = ((version & 0x03) << 3) | (op as u8 & 0x07);
        [
            byte0,
            0,
            (len >> 8) as u8,
            (len & 0xFF) as u8,
            (group.0 >> 8) as u8,
            (group.0 & 0xFF) as u8,
            seq,
            id,
        ]
    }

    fn decode_smp_header(data: &[u8]) -> Result<NmpHdr, Error> {
        if data.len() < 8 {
            bail!("SMP response too short: {} bytes", data.len());
        }
        let op_val = data[0] & 0x07;
        let len = ((data[2] as u16) << 8) | (data[3] as u16);
        let group_val = ((data[4] as u16) << 8) | (data[5] as u16);
        let seq = data[6];
        let id = data[7];
        let op = match op_val {
            0 => NmpOp::Read,
            1 => NmpOp::ReadRsp,
            2 => NmpOp::Write,
            3 => NmpOp::WriteRsp,
            _ => bail!("Unknown SMP op: {}", op_val),
        };
        Ok(NmpHdr {
            op,
            flags: 0,
            len,
            group: NmpGroup(group_val),
            seq,
            id,
        })
    }
}

impl Transport for IsoTpTransport {
    fn transceive(
        &mut self,
        op: NmpOp,
        group: NmpGroup,
        id: u8,
        body: &[u8],
    ) -> Result<(NmpHdr, serde_cbor::Value), Error> {
        let seq = self.next_seq();
        let header = Self::encode_smp_header(op, group, id, body.len() as u16, seq);
        let mut packet = Vec::with_capacity(8 + body.len());
        packet.extend_from_slice(&header);
        packet.extend_from_slice(body);
        link::send_message(&mut self.bus, &packet)?;
        let response = link::recv_message(&mut self.bus, self.timeout)?;

        let response_header = Self::decode_smp_header(&response)?;

        if response_header.seq != seq {
            bail!(
                "Sequence mismatch: expected {}, got {}",
                seq,
                response_header.seq
            );
        }

        let expected_op_type = match op {
            NmpOp::Read => NmpOp::ReadRsp,
            NmpOp::Write => NmpOp::WriteRsp,
            _ => bail!("unexpected request op type"),
        };

        if response_header.op != expected_op_type || response_header.group != group {
            bail!("wrong response types");
        }

        // Parse CBOR body
        let cbor_data = &response[8..];

        let body: serde_cbor::Value = if cbor_data.is_empty() {
            serde_cbor::Value::Map(std::collections::BTreeMap::new())
        } else {
            serde_cbor::from_slice(cbor_data).with_context(|| "Failed to parse CBOR response")?
        };

        Ok((response_header, body))
    }

    fn set_timeout(&mut self, timeout_ms: u32) -> Result<(), Error> {
        self.timeout = Duration::from_millis(timeout_ms as u64);
        Ok(())
    }

    fn mtu(&self) -> usize {
        self.mtu
    }

    fn max_payload(&self) -> usize {
        self.mtu.saturating_sub(8)
    }

    fn linelength(&self) -> usize {
        self.mtu
    }
}

#[cfg(test)]
mod tests {
    use super::bus::SocketCanBus;
    use super::*;

    #[test]
    #[ignore] // needs vcan0: cargo test isotp -- --ignored
    fn echo_over_vcan() {
        // client:
        let mut client = IsoTpTransport::new(&IsoTpSpecs::default()).unwrap();

        // device: a bus with swapped IDs
        let mut device_bus = SocketCanBus::open("vcan0", 0x80, 0x180, false).unwrap();

        let device = std::thread::spawn(move || {
            let data = link::recv_message(&mut device_bus, Duration::from_secs(2)).unwrap();
            let smp_header = IsoTpTransport::decode_smp_header(&data).unwrap();
            let encoded_header = IsoTpTransport::encode_smp_header(
                NmpOp::WriteRsp,
                smp_header.group,
                smp_header.id,
                smp_header.len,
                smp_header.seq,
            );
            let mut response = encoded_header.to_vec();
            response.extend_from_slice(&data[8..]);
            link::send_message(&mut device_bus, &response).unwrap();
        });

        // a body long enough to need multiple frames
        let body = serde_cbor::to_vec(&serde_cbor::Value::Text("x".repeat(100))).unwrap();
        let (header, response) = client
            .transceive(NmpOp::Write, NmpGroup(0), 0, &body)
            .unwrap();

        device.join().unwrap();
        assert_eq!(header.op, NmpOp::WriteRsp);
        assert_eq!(header.id, 0);
        assert_eq!(header.group, NmpGroup(0));
        assert_eq!(response, serde_cbor::Value::Text("x".repeat(100)));
    }
}
