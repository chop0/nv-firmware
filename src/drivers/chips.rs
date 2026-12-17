//! I2C parts used on the MW board and PULSAR. Each wraps a [`Device`]: an address on the shared bus.
//! Never send an I2C General Call Reset on this bus: it would reload every MCP4728's stored settings.
use crate::{
    anyhow,
    drivers::baseboard::I2CBus,
    error::Result,
    support::{AlarmExt, Shared},
};
use embedded_hal_async::i2c::I2c;
use rp235x_hal::timer::Alarm;

#[derive(Clone, Copy)]
pub struct Device {
    bus: Shared<I2CBus>,
    address: u8,
}

impl Device {
    pub fn new(bus: Shared<I2CBus>, address: u8) -> Self {
        Self { bus, address }
    }

    pub fn address(&self) -> u8 {
        self.address
    }

    pub async fn write(&self, bytes: &[u8]) -> Result<()> {
        let result = self.bus.lock().await.write(self.address, bytes).await;
        result.map_err(|error| anyhow!("I2C 0x{:02x}: {error:?}", self.address))
    }

    pub async fn read(&self, buffer: &mut [u8]) -> Result<()> {
        let result = self.bus.lock().await.read(self.address, buffer).await;
        result.map_err(|error| anyhow!("I2C 0x{:02x}: {error:?}", self.address))
    }

    pub async fn write_read(&self, bytes: &[u8], buffer: &mut [u8]) -> Result<()> {
        let result = self.bus.lock().await.write_read(self.address, bytes, buffer).await;
        result.map_err(|error| anyhow!("I2C 0x{:02x}: {error:?}", self.address))
    }

    /// Whether anything acknowledges this address.
    pub async fn present(&self) -> bool {
        self.read(&mut [0]).await.is_ok()
    }

    async fn read_u16(&self, register: u8) -> Result<u16> {
        let mut bytes = [0; 2];
        self.write_read(&[register], &mut bytes).await?;
        Ok(u16::from_be_bytes(bytes))
    }
}

/// One channel of an MCP4728 quad 12-bit DAC.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct DacChannel {
    pub code: u16,
    /// Internal 2.048 V reference; otherwise VDD.
    pub internal_reference: bool,
    /// Gain of 2 (internal reference only).
    pub gain2: bool,
    /// 0 = on; 1 to 3 = off with 1 kΩ, 100 kΩ or 500 kΩ to ground.
    pub power_down: u8,
}

impl DacChannel {
    /// Internal 2.048 V reference, gain 1: 0.5 mV per code.
    pub const fn internal(code: u16) -> Self {
        Self {
            code,
            internal_reference: true,
            gain2: false,
            power_down: 0,
        }
    }

    fn decode(bytes: [u8; 2]) -> Self {
        Self {
            code: u16::from(bytes[0] & 0x0f) << 8 | u16::from(bytes[1]),
            internal_reference: bytes[0] & 0x80 != 0,
            gain2: bytes[0] & 0x10 != 0,
            power_down: (bytes[0] >> 5) & 0b11,
        }
    }

    fn encode(self) -> [u8; 2] {
        let high = u8::from(self.internal_reference) << 7
            | (self.power_down & 0b11) << 5
            | u8::from(self.gain2) << 4
            | (self.code >> 8) as u8 & 0x0f;
        [high, self.code as u8]
    }
}

pub struct Mcp4728 {
    device: Device,
}

impl Mcp4728 {
    pub fn new(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
        }
    }

    pub fn device(&self) -> Device {
        self.device
    }

    /// (live settings, stored power-up settings) for channels 0 to 3.
    pub async fn read(&self) -> Result<([DacChannel; 4], [DacChannel; 4])> {
        let mut bytes = [0; 24];
        self.device.read(&mut bytes).await?;
        // Six bytes per channel: status, live setting (2), status, stored setting (2).
        let channel = |i: usize, offset: usize| DacChannel::decode([bytes[i * 6 + offset], bytes[i * 6 + offset + 1]]);
        Ok((
            core::array::from_fn(|i| channel(i, 1)),
            core::array::from_fn(|i| channel(i, 4)),
        ))
    }

    /// Sets one channel's output now (Multi-Write with UDAC = 0, so LDAC doesn't matter).
    pub async fn write(&self, channel: u8, value: DacChannel) -> Result<()> {
        let [high, low] = value.encode();
        self.device.write(&[0x40 | (channel & 0b11) << 1, high, low]).await
    }

    /// Changes only the code of one channel, keeping its reference, gain and power-down settings.
    pub async fn set_code(&self, channel: u8, code: u16) -> Result<()> {
        let (live, _) = self.read().await?;
        self.write(
            channel,
            DacChannel {
                code,
                ..live[channel as usize & 0b11]
            },
        )
        .await
    }

    /// Sets one channel now and stores it as its power-up setting (Single Write). EEPROM wears; use rarely.
    pub async fn store(&self, channel: u8, value: DacChannel) -> Result<()> {
        let [high, low] = value.encode();
        self.device.write(&[0x58 | (channel & 0b11) << 1, high, low]).await?;
        // The EEPROM write takes up to 50 ms; the first status byte's top bit is RDY.
        for _ in 0..2000 {
            let mut status = [0];
            self.device.read(&mut status).await?;
            if status[0] & 0x80 != 0 {
                return Ok(());
            }
        }
        Err(anyhow!(
            "MCP4728 0x{:02x}: EEPROM write never finished",
            self.device.address
        ))
    }
}

/// 24-series EEPROM.
pub struct Eeprom {
    device: Device,
    wide_address: bool,
    page: usize,
}

impl Eeprom {
    /// 2 kbit, one address byte, 8-byte pages.
    pub fn c24c02(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
            wide_address: false,
            page: 8,
        }
    }

    /// 64 kbit, two address bytes, 32-byte pages.
    pub fn m24c64(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
            wide_address: true,
            page: 32,
        }
    }

    pub async fn read(&self, offset: u16, buffer: &mut [u8]) -> Result<()> {
        let address = offset.to_be_bytes();
        let address = if self.wide_address { &address[..] } else { &address[1..] };
        self.device.write_read(address, buffer).await
    }

    pub async fn write(&self, offset: u16, data: &[u8], alarm: &mut impl Alarm) -> Result<()> {
        let mut offset = usize::from(offset);
        let mut data = data;
        while !data.is_empty() {
            let take = data.len().min(self.page - offset % self.page);
            let mut bytes = [0; 34]; // two address bytes and the largest page
            let address = (offset as u16).to_be_bytes();
            let header = if self.wide_address { &address[..] } else { &address[1..] };
            bytes[..header.len()].copy_from_slice(header);
            bytes[header.len()..header.len() + take].copy_from_slice(&data[..take]);
            self.device.write(&bytes[..header.len() + take]).await?;
            alarm.delay_us(5_000).await; // page write time
            offset += take;
            data = &data[take..];
        }
        Ok(())
    }
}

/// TCA9534 8-bit I/O expander.
pub struct Tca9534 {
    device: Device,
}

impl Tca9534 {
    pub const INPUT: u8 = 0x00;
    pub const OUTPUT: u8 = 0x01;
    pub const POLARITY: u8 = 0x02;
    /// 1 = input, 0 = output.
    pub const CONFIG: u8 = 0x03;

    pub fn new(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
        }
    }

    pub async fn write(&self, register: u8, value: u8) -> Result<()> {
        self.device.write(&[register, value]).await
    }

    pub async fn read(&self, register: u8) -> Result<u8> {
        let mut value = [0];
        self.device.write_read(&[register], &mut value).await?;
        Ok(value[0])
    }
}

/// PAC1934 four-channel power monitor, at its power-up settings (unipolar, 32 V and 100 mV full scale).
pub struct Pac1934 {
    device: Device,
}

#[derive(Clone, Copy, Debug)]
pub struct PowerReading {
    pub bus_mv: u32,
    /// Voltage across the sense resistor.
    pub sense_uv: u32,
}

impl Pac1934 {
    const REFRESH_V: u8 = 0x1f; // latch new readings without clearing the accumulators
    const VBUS: u8 = 0x07;
    const VSENSE: u8 = 0x0b;

    pub fn new(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
        }
    }

    /// Latest readings of channels 0 to 3 (the datasheet's 1 to 4).
    pub async fn read(&self, alarm: &mut impl Alarm) -> Result<[PowerReading; 4]> {
        self.device.write(&[Self::REFRESH_V]).await?;
        alarm.delay_us(1_000).await; // results settle 1 ms after a refresh
        let mut readings = [PowerReading { bus_mv: 0, sense_uv: 0 }; 4];
        for (channel, reading) in readings.iter_mut().enumerate() {
            let bus = self.device.read_u16(Self::VBUS + channel as u8).await?;
            let sense = self.device.read_u16(Self::VSENSE + channel as u8).await?;
            reading.bus_mv = u32::from(bus) * 32_000 / 65_536;
            reading.sense_uv = u32::from(sense) * 100_000 / 65_536;
        }
        Ok(readings)
    }
}

/// ADS1015 12-bit ADC, used differentially in single-shot mode at ±0.512 V full scale.
pub struct Ads1015 {
    device: Device,
}

impl Ads1015 {
    pub fn new(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
        }
    }

    /// `pair` 0 = AIN0 − AIN1, 1 = AIN2 − AIN3. Returns microvolts.
    pub async fn read_differential(&self, pair: u8) -> Result<i32> {
        let mux: u16 = if pair == 0 { 0b000 } else { 0b011 };
        // Start | mux | PGA ±0.512 V | single shot | 1600 SPS | comparator off
        let config = 1 << 15 | mux << 12 | 0b100 << 9 | 1 << 8 | 0b100 << 5 | 0b11;
        let [high, low] = config.to_be_bytes();
        self.device.write(&[0x01, high, low]).await?;
        for _ in 0..100 {
            if self.device.read_u16(0x01).await? & 1 << 15 != 0 {
                let raw = self.device.read_u16(0x00).await? as i16 >> 4;
                return Ok(i32::from(raw) * 250); // 0.25 mV per step
            }
        }
        Err(anyhow!(
            "ADS1015 0x{:02x}: conversion never finished",
            self.device.address
        ))
    }
}

/// TMP75 temperature sensor at its power-up resolution.
pub struct Tmp75 {
    device: Device,
}

impl Tmp75 {
    pub fn new(bus: Shared<I2CBus>, address: u8) -> Self {
        Self {
            device: Device::new(bus, address),
        }
    }

    pub async fn millicelsius(&self) -> Result<i32> {
        let raw = self.device.read_u16(0x00).await? as i16 >> 4;
        Ok(i32::from(raw) * 625 / 10) // 0.0625 °C per step
    }
}
