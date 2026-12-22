//! The console: everything printed goes to RTT (over SWD) at once and to the USB serial port when a terminal has
//! it open. Print with [`log!`](crate::log) anywhere, or with a [`Console`] where you can await.
//!
//! - `log!("PD: {volts} V")` never waits. If the USB terminal can't keep up, it loses the oldest output.
//! - `console.print(format_args!(...)).await` waits for an open USB terminal to take it all.
//!
//! With no terminal open the newest [`BACKLOG`] bytes are kept and sent when one opens, so it gets the boot log
//! and the menu. Input comes from the USB terminal only.
//!
//! USB also carries a drive (see [`crate::storage`]). [`serve`] runs the device alongside the apps; the interrupt
//! only wakes it.
use crate::{
    storage::Drive,
    support::{Mutex, next_event},
};
use core::{
    cell::RefCell,
    fmt::{self, Write},
    sync::atomic::{AtomicBool, Ordering},
};
use cortex_m::{interrupt, peripheral::NVIC};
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

/// `log!("...", args)`: one line to the console, from anywhere, without waiting.
#[macro_export]
macro_rules! log {
    ($($arg:tt)*) => { $crate::board::console::log(format_args!($($arg)*)) };
}

pub fn log(args: fmt::Arguments) {
    let _ = writeln!(Unawaited, "{args}\r");
}

/// Output the USB terminal hasn't taken yet.
pub const BACKLOG: usize = 2048;

struct Backlog {
    bytes: [u8; BACKLOG],
    start: usize,
    len: usize,
}

static QUEUE: interrupt::Mutex<RefCell<Backlog>> = interrupt::Mutex::new(RefCell::new(Backlog {
    bytes: [0; BACKLOG],
    start: 0,
    len: 0,
}));
/// A terminal has the USB serial port open (DTR).
static TERMINAL: AtomicBool = AtomicBool::new(false);

impl Backlog {
    /// The oldest bytes, as far as the end of the buffer.
    fn front(&self) -> &[u8] {
        &self.bytes[self.start..(self.start + self.len).min(BACKLOG)]
    }

    fn drop_front(&mut self, count: usize) {
        self.start = (self.start + count) % BACKLOG;
        self.len -= count;
    }
}

/// Queues `bytes` for USB and returns how many it took: all of them if `overwrite`, at the cost of the oldest.
fn queue(bytes: &[u8], overwrite: bool) -> usize {
    let taken = interrupt::free(|cs| {
        let mut queue = QUEUE.borrow(cs).borrow_mut();
        let room = if overwrite { bytes.len() } else { BACKLOG - queue.len };
        let taken = bytes.len().min(room);
        for &byte in &bytes[..taken] {
            if queue.len == BACKLOG {
                queue.drop_front(1);
            }
            let end = (queue.start + queue.len) % BACKLOG;
            queue.bytes[end] = byte;
            queue.len += 1;
        }
        taken
    });
    cortex_m::asm::sev(); // run `serve`
    taken
}

fn rtt(bytes: &[u8]) {
    if let Ok(text) = core::str::from_utf8(bytes) {
        rtt_target::rprint!("{}", text);
    }
}

/// Where [`log`] writes.
struct Unawaited;

impl Write for Unawaited {
    fn write_str(&mut self, text: &str) -> fmt::Result {
        rtt(text.as_bytes());
        queue(text.as_bytes(), true);
        Ok(())
    }
}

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
            // DTR alone stays set when the host sleeps or the cable goes: nothing would take the output then.
            let open = usb.serial.dtr() && usb.device.state() == UsbDeviceState::Configured;
            TERMINAL.store(open, Ordering::Relaxed);
            if open {
                interrupt::free(|cs| {
                    let mut queue = QUEUE.borrow(cs).borrow_mut();
                    while let Ok(sent @ 1..) = usb.serial.write(queue.front()) {
                        queue.drop_front(sent);
                    }
                });
            }
            usb.drive.serve().await; // keeps the lock while it writes flash
        }
        unsafe { NVIC::unmask(Interrupt::USBCTRL_IRQ) };
        next_event().await;
    }
}

async fn with_usb<R>(f: impl FnOnce(&mut Usb) -> R) -> R {
    f(USB.lock().await.as_mut().expect("USB not started"))
}

/// A handle on the console: copy it to whoever needs to talk.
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

    /// To RTT at once; to USB, waiting for an open terminal to take it all.
    pub async fn write(&mut self, mut bytes: &[u8]) {
        rtt(bytes);
        loop {
            bytes = &bytes[queue(bytes, !TERMINAL.load(Ordering::Relaxed))..];
            if bytes.is_empty() {
                return;
            }
            next_event().await;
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
