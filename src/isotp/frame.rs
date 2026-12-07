use anyhow::bail;

use crate::isotp::frame::FlowStatus::{ContinueToSend, Overflow, Wait};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FlowStatus {
    ContinueToSend = 0, // FC flag 0x0
    Wait = 1,           // FC flag 0x1
    Overflow = 2,       // FC flag 0x2
}

impl TryFrom<u8> for FlowStatus {
    type Error = anyhow::Error;

    fn try_from(value: u8) -> Result<Self, Self::Error> {
        match value {
            0_u8 => Ok(ContinueToSend),
            1_u8 => Ok(Wait),
            2_u8 => Ok(Overflow),
            other => Err(anyhow::anyhow!("invalid ISO-TP flow status: {other:#x}")),
        }
    }
}

#[derive(Debug, PartialEq, Eq)]
pub enum Pdu<'a> {
    /// PCI 0x0
    Single { data: &'a [u8] },

    /// PCI 0x1
    First { total_len: u16, data: &'a [u8] },

    /// PCI 0x2
    Consecutive { sn: u8, data: &'a [u8] },

    /// PCI 0x3
    FlowControl {
        status: FlowStatus,
        block_size: u8,
        st_min: u8,
    },
}

impl<'a> TryFrom<&'a [u8]> for Pdu<'a> {
    type Error = anyhow::Error;

    fn try_from(frame: &'a [u8]) -> Result<Self, Self::Error> {
        let Some(&b0) = frame.first() else {
            bail!("empty frame")
        };
        let low = b0 & 0x0F;
        match b0 >> 4 {
            0_u8 => {
                if low == 0 {
                    bail!("single frame with length 0 (CAN FD escape not supported)");
                }
                let data = frame.get(1..1 + low as usize).ok_or_else(|| {
                    anyhow::anyhow!("SF length {low} exceeds frame of {} bytes", frame.len())
                })?;
                Ok(Pdu::Single { data })
            }
            1_u8 => {
                let [_, len_lo, data @ ..] = frame else {
                    bail!("First frame too short: {} bytes", frame.len());
                };
                let total_len = ((low as u16) << 8) | *len_lo as u16;
                Ok(Pdu::First {
                    total_len: (total_len),
                    data,
                })
            }
            2_u8 => Ok(Pdu::Consecutive {
                sn: (low),
                data: (&frame[1..]),
            }),
            3_u8 => {
                let [_, bs, st_min, ..] = *frame else {
                    bail!("flow control frame too short: {} bytes", frame.len());
                };
                Ok(Pdu::FlowControl {
                    status: low.try_into()?,
                    block_size: bs,
                    st_min,
                })
            }
            _ => bail!("unknown header type"),
        }
    }
}

impl<'a> Pdu<'a> {
    pub fn encode(&self, out: &mut Vec<u8>) {
        match self {
            Pdu::Single { data } => {
                let b0 = 0x00 | data.len() as u8;
                debug_assert!(data.len() <= 7);
                out.push(b0);
                out.extend_from_slice(data);
            }
            Pdu::First { total_len, data } => {
                let b0 = 0x10 | ((*total_len >> 8) & 0x0F) as u8;
                out.push(b0);
                out.push(*total_len as u8);
                out.extend_from_slice(data);
            }
            Pdu::Consecutive { sn, data } => {
                let b0 = 0x20 | (*sn & 0x0F);
                out.push(b0);
                out.extend_from_slice(data);
            }
            Pdu::FlowControl {
                status,
                block_size,
                st_min,
            } => {
                let b0 = 0x30 | *status as u8;
                out.push(b0);
                out.push(*block_size);
                out.push(*st_min);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn single_frame() {
        // length 3, then 3 data bytes, then padding
        let raw = [0x03, 0xAA, 0xBB, 0xCC, 0x55, 0x55, 0x55, 0x55];
        assert_eq!(
            Pdu::try_from(&raw[..]).unwrap(),
            Pdu::Single {
                data: &[0xAA, 0xBB, 0xCC]
            }
        );
    }

    fn roundtrip(pdu: Pdu) {
        let mut buf = Vec::new();
        pdu.encode(&mut buf);
        assert_eq!(Pdu::try_from(&buf[..]).unwrap(), pdu);
    }
    #[test]
    fn first_frame() {
        // total length 0x014 = 20, then 6 data bytes
        let raw = [0x10, 0x14, 1, 2, 3, 4, 5, 6];
        assert_eq!(
            Pdu::try_from(&raw[..]).unwrap(),
            Pdu::First {
                total_len: 20,
                data: &[1, 2, 3, 4, 5, 6]
            }
        );
    }

    #[test]
    fn flow_control_too_short_is_error() {
        let raw = [0x30, 0x08];
        assert!(Pdu::try_from(&raw[..]).is_err());
    }
    #[test]
    fn roundtrip_all() {
        roundtrip(Pdu::Single { data: &[1, 2, 3] });
        roundtrip(Pdu::First {
            total_len: 0x123,
            data: &[1, 2, 3, 4, 5, 6],
        });
        roundtrip(Pdu::Consecutive {
            sn: 15,
            data: &[1, 2, 3, 4, 5, 6, 7],
        });
        roundtrip(Pdu::FlowControl {
            status: FlowStatus::Wait,
            block_size: 8,
            st_min: 20,
        });
    }
}
