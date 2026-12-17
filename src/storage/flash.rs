//! The W25Q128JV at full quad speed.
//!
//! - Reads (XIP): EBh quad I/O in continuous-read mode. The first read sends EBh with mode bits A0h, after which
//!   the flash expects only addresses: no command byte per access. That's faster than any of the boot ROM's modes.
//! - Program: 32h quad page program (data on four lines). Erase: 20h, 4 KiB (there is no quad erase).
//!
//! The JV has no QPI mode (4-4-4, command 38h, was the older FV), so 1-4-4 reads and 1-1-4 programs are as quad as
//! it gets. All code and data live in RAM (memory.x), so nothing else reads flash while it's busy.
use crate::pac;
use rp235x_hal::{Clock, clocks::SystemClock, rom_data};

const XIP_BASE: usize = 0x1000_0000;
const XIP_UNCACHED: usize = 0x1400_0000;
/// The part does 133 MHz on EBh; stay under that on an untuned board.
const MAX_SCK_HZ: u32 = 100_000_000;
/// Read sample delay: pad round trip plus the flash's clock-to-output time.
/// ponytail: estimated, not measured. Raise it if reads come back wrong at the overclocked profile.
const SAMPLE_DELAY_NS: u32 = 4;

const WRITE_ENABLE: u8 = 0x06;
const READ_STATUS_1: u8 = 0x05;
const READ_STATUS_2: u8 = 0x35;
const WRITE_STATUS_2: u8 = 0x31;
const QUAD_ENABLE: u8 = 1 << 1; // status register 2
const SECTOR_ERASE: u8 = 0x20;
const QUAD_PAGE_PROGRAM: u8 = 0x32;
const QUAD_IO_READ: u8 = 0xeb;
const CONTINUOUS: u8 = 0xa0; // mode bits M5:4 = 10b
pub const PAGE: usize = 256;

fn qmi() -> &'static pac::qmi::RegisterBlock {
    unsafe { &*pac::QMI::ptr() }
}

/// Once per boot, before anything reads the storage region: quad enable on, quad XIP on.
pub(crate) fn init(system_clock: &SystemClock) {
    set_timing(system_clock);
    with_direct_mode(|| {
        let status = command_read(READ_STATUS_2);
        if status & QUAD_ENABLE == 0 {
            // Non-volatile: only ever happens once per board.
            command(WRITE_ENABLE, None, &[]);
            command(WRITE_STATUS_2, None, &[status | QUAD_ENABLE]);
            wait_ready();
        }
    });
}

/// SCK and read sampling for the current clk_sys. Call after every clk_sys change.
pub(crate) fn set_timing(system_clock: &SystemClock) {
    set_timing_for(system_clock.freq().to_Hz());
}

/// Before a clk_sys change: timing that's safe at `hz` and slower. The drive can be read mid-change.
pub(crate) fn set_timing_for(hz: u32) {
    let clkdiv = hz.div_ceil(MAX_SCK_HZ).max(2); // EBh needs at least two system clocks per SCK
    let rxdelay = (SAMPLE_DELAY_NS * 2 * hz.div_ceil(1_000_000)).div_ceil(1000).min(7);
    qmi().m0_timing().modify(|_, w| unsafe { w.clkdiv().bits(clkdiv as u8).rxdelay().bits(rxdelay as u8) });
}

/// `len` bytes at `offset` from the start of flash, through the cache.
pub fn read(offset: usize, len: usize) -> &'static [u8] {
    unsafe { core::slice::from_raw_parts((XIP_BASE + offset) as *const u8, len) }
}

/// Erases the 4 KiB sector at `offset`.
pub fn erase(offset: usize) {
    with_direct_mode(|| {
        command(WRITE_ENABLE, None, &[]);
        command(SECTOR_ERASE, Some(offset as u32), &[]);
        wait_ready();
    });
}

/// Programs whole pages at `offset` (both multiples of 256). `data` must be in RAM.
pub fn program(offset: usize, data: &[u8]) {
    with_direct_mode(|| {
        for (i, page) in data.chunks(PAGE).enumerate() {
            command(WRITE_ENABLE, None, &[]);
            quad_program((offset + i * PAGE) as u32, page);
            wait_ready();
        }
    });
}

/// Takes the flash out of continuous-read mode for direct commands, then puts quad XIP back and drops stale cache.
fn with_direct_mode(f: impl FnOnce()) {
    let timing = qmi().m0_timing().read().bits();
    unsafe {
        rom_data::connect_internal_flash();
        rom_data::flash_exit_xip(); // also clears continuous-read mode in the flash
    }
    let clkdiv = timing as u8; // CLKDIV is the low byte
    qmi().direct_csr().write(|w| unsafe { w.en().set_bit().clkdiv().bits(clkdiv.max(2)) });
    while qmi().direct_csr().read().busy().bit_is_set() {}

    f();

    qmi().direct_csr().write(|w| w.en().clear_bit());
    unsafe { rom_data::flash_flush_cache() };
    qmi().m0_timing().write(|w| unsafe { w.bits(timing) });
    enter_quad_xip();
}

/// EBh quad I/O, 4 dummy clocks, continuous mode. One uncached read sends the command; later reads skip it.
fn enter_quad_xip() {
    use pac::qmi::m0_rfmt::{DUMMY_LEN_A, PREFIX_LEN_A, SUFFIX_LEN_A};
    let qmi = qmi();
    qmi.m0_rcmd().write(|w| unsafe { w.prefix().bits(QUAD_IO_READ).suffix().bits(CONTINUOUS) });
    qmi.m0_rfmt().write(|w| {
        w.prefix_width().s().addr_width().q().suffix_width().q().dummy_width().q().data_width().q();
        w.prefix_len().variant(PREFIX_LEN_A::_8).suffix_len().variant(SUFFIX_LEN_A::_8);
        w.dummy_len().variant(DUMMY_LEN_A::_16)
    });
    unsafe { core::ptr::read_volatile(XIP_UNCACHED as *const u32) };
    qmi.m0_rfmt().modify(|_, w| w.prefix_len().variant(PREFIX_LEN_A::NONE));
}

/// Single-width command, optional 24-bit address, then single-width `data`.
fn command(opcode: u8, address: Option<u32>, data: &[u8]) {
    selected(|| {
        send(opcode, false);
        if let Some(address) = address {
            address.to_be_bytes()[1..].iter().for_each(|&b| send(b, false));
        }
        data.iter().for_each(|&b| send(b, false));
    });
}

fn command_read(opcode: u8) -> u8 {
    selected(|| {
        send(opcode, false);
        tx(0, false, false);
    });
    while qmi().direct_csr().read().rxempty().bit_is_set() {}
    qmi().direct_rx().read().bits() as u8
}

fn quad_program(address: u32, page: &[u8]) {
    selected(|| {
        send(QUAD_PAGE_PROGRAM, false);
        address.to_be_bytes()[1..].iter().for_each(|&b| send(b, false));
        page.iter().for_each(|&b| send(b, true));
    });
}

fn wait_ready() {
    while command_read(READ_STATUS_1) & 1 != 0 {}
}

fn selected(f: impl FnOnce()) {
    let qmi = qmi();
    qmi.direct_csr().modify(|_, w| w.assert_cs0n().set_bit());
    f();
    while qmi.direct_csr().read().txempty().bit_is_clear() || qmi.direct_csr().read().busy().bit_is_set() {}
    qmi.direct_csr().modify(|_, w| w.assert_cs0n().clear_bit());
}

fn send(byte: u8, quad: bool) {
    tx(byte, quad, true);
}

/// `discard`: don't queue the byte clocked in meanwhile.
fn tx(byte: u8, quad: bool, discard: bool) {
    let qmi = qmi();
    while qmi.direct_csr().read().txfull().bit_is_set() {}
    qmi.direct_tx().write(|w| unsafe {
        let w = w.data().bits(u16::from(byte)).oe().set_bit().nopush().bit(discard);
        if quad { w.iwidth().q() } else { w.iwidth().s() }
    });
}
