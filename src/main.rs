#![no_std]
#![no_main]

use core::{
    future::Future,
    pin::pin,
    ptr, task,
    task::{RawWaker, RawWakerVTable, Waker},
};
use cortex_m::asm;
use hal::{
    async_utils::AsyncPeripheral,
    pac::{self, interrupt},
};
use nv_firmware::{
    apps,
    board::{Board, console},
    drivers::baseboard::I2CBus,
    hal,
    support::join,
};
use panic_halt as _;
use rtt_target::rprintln;

core::arch::global_asm!(include_str!("boot.s"));

#[used]
#[unsafe(link_section = ".start_block")]
static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

#[rp235x_hal::entry]
fn main() -> ! {
    rtt_target::rtt_init_print!();

    let mut firmware = pin!(async {
        match Board::start().await {
            Ok(board) => {
                join(console::serve(), apps::menu(board)).await;
            }
            Err(error) => rprintln!("Board start failed: {}", error.as_str()),
        }
    });
    let mut context = task::Context::from_waker(&EVENT_WAKER);

    while firmware.as_mut().poll(&mut context).is_pending() {
        asm::wfe();
    }
    rprintln!("Firmware finished");

    loop {
        asm::wfi();
    }
}

#[interrupt]
fn I2C0_IRQ() {
    I2CBus::on_interrupt();
}

#[interrupt]
fn IO_IRQ_BANK0() {
    nv_firmware::drivers::baseboard::signals::on_interrupt();
}

#[interrupt]
fn USBCTRL_IRQ() {
    console::on_interrupt();
}

#[interrupt]
fn TIMER0_IRQ_0() {
    // Clear (not mask) so the next AlarmExt::delay can fire again; the future checks `finished()` itself.
    unsafe { (*pac::TIMER0::ptr()).intr().write(|w| w.alarm_0().clear_bit_by_one()) };
    EVENT_WAKER.wake_by_ref();
}

#[interrupt]
fn DMA_IRQ_0() {
    // Writing one clears the completion interrupt for each playback channel.
    unsafe { (*pac::DMA::ptr()).ints0().write(|w| w.bits(0b11)) };
    EVENT_WAKER.wake_by_ref();
}

static EVENT_WAKER: Waker = unsafe { Waker::new(ptr::null(), &EVENT_WAKER_VTABLE) };
static EVENT_WAKER_VTABLE: RawWakerVTable = RawWakerVTable::new(
    |_| RawWaker::new(ptr::null(), &EVENT_WAKER_VTABLE),
    |_| asm::sev(),
    |_| asm::sev(),
    |_| {},
);
