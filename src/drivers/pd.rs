use crate::support::Shared;
use embedded_hal_async::i2c::I2c;

const ADDRESS: u8 = 0x42;
const PD_STATUS0: u8 = 0x00;
const CONTROL1: u8 = 0x02;
const GO_COMMAND: u8 = 0x18;
const SRC_PDO: u8 = 0x19;
const SRC_PDO_5V: u8 = 0x6a;

const ENABLE: u8 = 1 << 3;
const PDO_OFFERED: u8 = 1 << 7;
const PDO_CURRENT: u8 = 0x7f;
const REQUEST_PDO: u8 = 0x01;
const GET_SRC_CAP: u8 = 0x04;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FixedPdo {
    V5 = 1,
    V9 = 2,
    V15 = 4,
    V20 = 5,
}

impl FixedPdo {
    pub fn volts(self) -> u8 {
        match self {
            Self::V5 => 5,
            Self::V9 => 9,
            Self::V15 => 15,
            Self::V20 => 20,
        }
    }
}

pub struct Husb238a<I: 'static> {
    bus: Shared<I>,
}

impl<I: I2c> Husb238a<I> {
    pub fn new(bus: Shared<I>) -> Self {
        Self { bus }
    }

    /// Returns whether ENABLE stuck: the write is ACKed even when the chip ignores it (seen right after power-up).
    pub async fn enable(&mut self) -> Result<bool, I::Error> {
        let mut bus = self.bus.lock().await;
        for _ in 0..10 {
            let control = read(&mut *bus, CONTROL1).await?;
            if control & ENABLE != 0 {
                return Ok(true);
            }
            write(&mut *bus, CONTROL1, control | ENABLE).await?;
        }
        Ok(false)
    }

    /// The PDO registers read empty until the source's capabilities arrive; every source offers 5 V.
    pub async fn capabilities_received(&mut self) -> Result<bool, I::Error> {
        Ok(read(&mut *self.bus.lock().await, SRC_PDO_5V).await? & PDO_OFFERED != 0)
    }

    /// Asks the source to resend its capabilities; it only advertises for a few seconds after plug-in.
    pub async fn request_capabilities(&mut self) -> Result<(), I::Error> {
        write(&mut *self.bus.lock().await, GO_COMMAND, GET_SRC_CAP).await
    }

    pub async fn max_current_ma(&mut self, pdo: FixedPdo) -> Result<Option<u16>, I::Error> {
        let capability = read(&mut *self.bus.lock().await, SRC_PDO_5V + pdo as u8 - 1).await?;
        let current_ma = u16::from(capability & PDO_CURRENT) * 100;
        Ok((capability & PDO_OFFERED != 0).then_some(current_ma))
    }

    /// Volts of the explicit contract in force, if any (PD_STATUS0 bits 7:4, per the HUSB238 register map).
    pub async fn contract_volts(&mut self) -> Result<Option<u8>, I::Error> {
        let status = read(&mut *self.bus.lock().await, PD_STATUS0).await?;
        Ok(match status >> 4 {
            1 => Some(5),
            2 => Some(9),
            3 => Some(12),
            4 => Some(15),
            5 => Some(18),
            6 => Some(20),
            _ => None,
        })
    }

    pub async fn request(&mut self, pdo: FixedPdo) -> Result<(), I::Error> {
        let mut bus = self.bus.lock().await;
        write(&mut *bus, SRC_PDO, (pdo as u8) << 3).await?;
        write(&mut *bus, GO_COMMAND, REQUEST_PDO).await
    }
}

async fn read<I: I2c>(bus: &mut I, register: u8) -> Result<u8, I::Error> {
    let mut value = [0];
    bus.write_read(ADDRESS, &[register], &mut value).await?;
    Ok(value[0])
}

async fn write<I: I2c>(bus: &mut I, register: u8, value: u8) -> Result<(), I::Error> {
    bus.write(ADDRESS, &[register, value]).await
}
