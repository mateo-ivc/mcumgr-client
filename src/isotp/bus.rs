use anyhow::anyhow;
use anyhow::bail;
use anyhow::Error;
use socketcan::BlockingCan;
use socketcan::CanFrame;
use socketcan::EmbeddedFrame;
use socketcan::{
    id::{CAN_EFF_FLAG, CAN_EFF_MASK, CAN_RTR_FLAG, CAN_SFF_MASK},
    CanFilter, CanSocket, ExtendedId, Id, Socket, SocketOptions, StandardId,
};
use std::time::Duration;
use std::time::Instant;

pub trait CanBus {
    fn send(&mut self, data: &[u8]) -> Result<(), Error>;

    fn recv(&mut self, timeout: Duration) -> Result<Vec<u8>, Error>;
}

pub struct SocketCanBus {
    socket: CanSocket,
    tx_id: Id,
    rx_id: Id,
}

impl SocketCanBus {
    pub fn open(interface: &str, tx_id: u32, rx_id: u32, extended: bool) -> Result<Self, Error> {
        let socket = CanSocket::open(interface)
            .map_err(|e| anyhow!("failed to open CAN interface {interface}: {e}"))?;

        let filter = if extended {
            CanFilter::new(
                (rx_id & CAN_EFF_MASK) | CAN_EFF_FLAG,
                CAN_EFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG,
            )
        } else {
            CanFilter::new(
                rx_id & CAN_SFF_MASK,
                CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG,
            )
        };
        socket
            .set_filters(&[filter])
            .map_err(|e| anyhow!("failed to set CAN filter: {e}"))?;

        Ok(Self {
            socket,
            tx_id: make_id(tx_id, extended)?,
            rx_id: make_id(rx_id, extended)?,
        })
    }
}

fn make_id(id: u32, extended: bool) -> Result<Id, Error> {
    if extended {
        ExtendedId::new(id)
            .map(Id::Extended)
            .ok_or_else(|| anyhow!("invalid extended CAN id 0x{id:X}"))
    } else {
        u16::try_from(id)
            .ok()
            .and_then(StandardId::new)
            .map(Id::Standard)
            .ok_or_else(|| anyhow!("invalid standard CAN id 0x{id:X}"))
    }
}

impl CanBus for SocketCanBus {
    fn recv(&mut self, timeout: Duration) -> Result<Vec<u8>, Error> {
        let deadline = Instant::now() + timeout;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                bail!("ISO-TP receive timeout after {timeout:?}");
            }
            self.socket.set_read_timeout(remaining)?;
            let frame = match self.socket.read_frame() {
                Ok(frame) => frame,
                Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                    bail!("ISO-TP receive timeout after {timeout:?}")
                }
                Err(e) => return Err(e.into()),
            };

            if frame.id() != self.rx_id {
                continue;
            }
            return Ok(frame.data().to_vec());
        }
    }
    fn send(&mut self, data: &[u8]) -> Result<(), Error> {
        if data.len() > 8 {
            bail!("CAN frame payload too long: {} bytes (max 8)", data.len());
        }
        let mut buf = data.to_vec();
        buf.resize(8, 0xCC);
        let frame = CanFrame::new(self.tx_id, buf.as_slice())
            .ok_or_else(|| anyhow::anyhow!("Error creating new CAN Frame"))?;
        self.socket.transmit(&frame)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[ignore] // needs vcan0: cargo test bus -- --ignored
    fn send_and_receive_over_vcan() {
        let mut a = SocketCanBus::open("vcan0", 0x80, 0x180, false).unwrap();
        let mut b = SocketCanBus::open("vcan0", 0x180, 0x80, false).unwrap();

        a.send(&[1, 2, 3]).unwrap();
        let got = b.recv(Duration::from_millis(500)).unwrap();

        assert_eq!(got, vec![1, 2, 3, 0xCC, 0xCC, 0xCC, 0xCC, 0xCC]);
    }
}
