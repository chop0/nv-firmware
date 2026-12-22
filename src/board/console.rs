//! USB: a serial console and a drive (see [`crate::storage`]) on one device. [`serve`] runs it alongside the
//! apps; the interrupt only wakes it.
use crate::{
    storage::Drive,
    support::{Mutex, next_event},
};
use core::fmt;
use cortex_m::peripheral::NVIC;
use rp235x_hal::{pac::Interrupt, usb::UsbBus};
use usb_device::{class_prelude::UsbBusAllocator, prelude::*};
use usbd_serial::SerialPort;

pub(crate) struct Usb {
    device: UsbDevice<'static, UsbBus>,
    serial: SerialPort<'static, UsbBus>,
    drive: Drive,
    /// The last line ended with CR: drop an LF straight after it (terminals often send both).
    after_cr: bool,
}

pub(crate) static USB: Mutex<Option<Usb>> = Mutex::new(None);

/// Call from `USBCTRL_IRQ`: hand the work to [`serve`].
pub fn on_interrupt() {
    NVIC::mask(Interrupt::USBCTRL_IRQ);
    cortex_m::asm::sev();
}

/// Runs the USB device forever. Run it next to the apps: `join(console::serve(), apps::menu(board))`.
pub async fn serve() {
    loop {
        {
            let mut usb = USB.lock().await;
            let usb = usb.as_mut().expect("USB not started");
            usb.device.poll(&mut [&mut usb.serial, usb.drive.class()]);
            usb.drive.serve().await; // keeps the lock while it writes flash
        }
        unsafe { NVIC::unmask(Interrupt::USBCTRL_IRQ) };
        next_event().await;
    }
}

async fn with_usb<R>(f: impl FnOnce(&mut Usb) -> R) -> R {
    f(USB.lock().await.as_mut().expect("USB not started"))
}

/// A handle on the USB serial port: copy it to whoever needs to talk.
#[derive(Clone, Copy)]
pub struct Console(());

impl Console {
    /// Once per boot: the bus allocator lives in a static.
    pub(super) async fn start(bus: UsbBus) -> Self {
        let bus: &'static UsbBusAllocator<UsbBus> =
            cortex_m::singleton!(: UsbBusAllocator<UsbBus> = UsbBusAllocator::new(bus)).unwrap();
        let serial = SerialPort::new(bus);
        let drive = Drive::new(bus).await;
        let device = UsbDeviceBuilder::new(bus, UsbVidPid(0x2e8a, 0x000a)) // Raspberry Pi's Pico CDC ID
            .strings(&[StringDescriptors::default().manufacturer("nv").product("nv-firmware").serial_number("0")])
            .unwrap()
            .composite_with_iads() // console + drive
            .build();
        *USB.lock().await = Some(Usb {
            device,
            serial,
            drive,
            after_cr: false,
        });
        Console(())
    }

    /// Whether the host has enumerated the device.
    pub async fn configured(&self) -> bool {
        with_usb(|usb| usb.device.state() == UsbDeviceState::Configured).await
    }

    /// Waits until a terminal opens the port (sets DTR).
    pub async fn connected(&mut self) {
        while !with_usb(|usb| usb.serial.dtr()).await {
            next_event().await;
        }
    }

    // ponytail: waits forever if the terminal closes mid-write; add a DTR check here if that bites.
    pub async fn write(&mut self, mut bytes: &[u8]) {
        while !bytes.is_empty() {
            match with_usb(|usb| usb.serial.write(bytes)).await {
                Ok(written) => bytes = &bytes[written..],
                Err(_) => next_event().await,
            }
        }
    }

    pub async fn write_str(&mut self, text: &str) {
        self.write(text.as_bytes()).await
    }

    /// `console.print(format_args!(...)).await`; output past 256 bytes is cut off.
    pub async fn print(&mut self, args: fmt::Arguments<'_>) {
        let mut line = Line {
            bytes: [0; 256],
            len: 0,
        };
        let _ = fmt::write(&mut line, args);
        self.write(&line.bytes[..line.len]).await
    }

    /// Reads at least one byte.
    pub async fn read(&mut self, buffer: &mut [u8]) -> usize {
        loop {
            match self.try_read(buffer).await {
                0 => next_event().await,
                count => return count,
            }
        }
    }

    /// Whatever has already arrived, without waiting for more: 0 if nothing has.
    pub async fn try_read(&mut self, buffer: &mut [u8]) -> usize {
        with_usb(|usb| {
            let mut count = usb.serial.read(buffer).unwrap_or(0);
            if count > 0 && core::mem::take(&mut usb.after_cr) && buffer[0] == b'\n' {
                buffer.copy_within(1..count, 0);
                count -= 1;
            }
            count
        })
        .await
    }

    /// Reads a line with echo and backspace, up to Enter. Input that doesn't fit `buffer` or isn't UTF-8 is dropped.
    pub async fn read_line<'a>(&mut self, buffer: &'a mut [u8]) -> &'a str {
        let mut len = 0;
        loop {
            let mut byte = [0];
            self.read(&mut byte).await;
            match byte[0] {
                b'\r' => {
                    with_usb(|usb| usb.after_cr = true).await;
                    break;
                }
                b'\n' => break,
                0x08 | 0x7f if len > 0 => {
                    len -= 1;
                    self.write(b"\x08 \x08").await;
                }
                0x20..=0x7e if len < buffer.len() => {
                    buffer[len] = byte[0];
                    len += 1;
                    self.write(&byte).await;
                }
                _ => {}
            }
        }
        self.write(b"\r\n").await;
        core::str::from_utf8(&buffer[..len]).unwrap_or("")
    }
}

struct Line {
    bytes: [u8; 256],
    len: usize,
}

impl fmt::Write for Line {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        let take = text.len().min(self.bytes.len() - self.len);
        self.bytes[self.len..self.len + take].copy_from_slice(&text.as_bytes()[..take]);
        self.len += take;
        Ok(())
    }
}
