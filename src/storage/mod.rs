//! A small FAT drive in the last 1 MiB of flash, shown to the computer over USB mass storage for sequence files.
//! The computer owns the file system; [`ftl`] spreads its writes over the flash.
//!
//! ponytail: the firmware doesn't read the files yet (the sequence format isn't defined). When it does, read the
//! volume through `Drive::disk` with a FAT reader such as embedded-sdmmc, and only while the computer isn't writing.
pub mod flash;
pub mod ftl;

use ftl::{BLOCK, BLOCKS, Flash, Ftl, SECTOR};
use rp235x_hal::usb::UsbBus;
use usb_device::{bus::UsbBusAllocator, class::UsbClass};
use usbd_storage::{
    subclass::{
        Command,
        scsi::{Scsi, ScsiCommand},
    },
    transport::{
        TransportError,
        bbb::{BulkOnly, BulkOnlyError},
    },
};

/// Last 1 MiB of the 16 MiB W25Q128. The image itself sits at the start and runs from RAM.
const REGION: usize = 15 * 1024 * 1024;

const _: () = assert!(REGION + ftl::SECTORS * SECTOR == 16 * 1024 * 1024);

struct Region;

impl Flash for Region {
    fn read(&self, at: usize, len: usize) -> &[u8] {
        flash::read(REGION + at, len)
    }
    async fn erase(&mut self, sector: usize) {
        flash::erase(REGION + sector * SECTOR).await;
    }
    async fn program(&mut self, at: usize, data: &[u8]) {
        flash::program(REGION + at, data).await;
    }
}

type Transport = BulkOnly<'static, UsbBus, &'static mut [u8]>;

/// The USB mass-storage side of the device. [`crate::board::console`] polls it.
pub struct Drive {
    scsi: Scsi<Transport>,
    disk: Ftl<Region>,
    /// Bytes of the current READ/WRITE moved so far.
    done: usize,
    /// The block being received.
    staging: [u8; BLOCK],
    /// SCSI sense key for the next REQUEST SENSE.
    sense: u8,
    /// `staging` is complete and goes to this block before the command carries on.
    pending: Option<usize>,
}

impl Drive {
    /// Once per boot. Formats the volume the first time.
    pub(crate) async fn new(bus: &'static UsbBusAllocator<UsbBus>) -> Self {
        let buffer: &'static mut [u8; BLOCK] = cortex_m::singleton!(: [u8; BLOCK] = [0; BLOCK]).unwrap();
        let scsi = Scsi::new(bus, 64, 0, &mut buffer[..]).unwrap();
        let mut disk = Ftl::mount(Region);
        if disk.is_blank() {
            format(&mut disk).await;
        }
        Self {
            scsi,
            disk,
            done: 0,
            staging: [0; BLOCK],
            sense: 0,
            pending: None,
        }
    }

    pub(crate) fn class(&mut self) -> &mut dyn UsbClass<UsbBus> {
        &mut self.scsi
    }

    /// Handles whatever the computer has asked for. A block write takes ~1 ms; now and then cleanup adds a ~50 ms
    /// erase. Other tasks run meanwhile, but USB (console included) waits.
    pub(crate) async fn serve(&mut self) {
        let Self {
            scsi,
            disk,
            done,
            staging,
            sense,
            pending,
        } = self;
        loop {
            // The poll callback can't wait, so it leaves full blocks here and the command resumes at the next poll.
            if let Some(lba) = pending.take() {
                disk.write(lba, staging).await;
            }
            // An incomplete transfer (WouldBlock) carries on at the next poll.
            let mut in_command = false;
            let _ = scsi.poll(|command| {
                in_command = true;
                let _ = handle(command, disk, done, staging, sense, pending);
            });
            // The callback runs on every poll while a command's data moves. Not called: no transfer in progress,
            // so one the host gave up on (reset, unplug) mustn't leave its offset for the next.
            if !in_command {
                *done = 0;
            }
            if pending.is_none() {
                return;
            }
        }
    }
}

const ILLEGAL_REQUEST: u8 = 0x05;
const PREVENT_ALLOW_MEDIUM_REMOVAL: u8 = 0x1e;
const START_STOP_UNIT: u8 = 0x1b;
const SYNCHRONIZE_CACHE: u8 = 0x35;
const VERIFY: u8 = 0x2f;

#[rustfmt::skip]
const INQUIRY: [u8; 36] = [
    0x00, 0x80, 0x04, 0x02, 31, 0, 0, 0, // disk, removable, SPC-2
    b'n', b'v', b' ', b' ', b' ', b' ', b' ', b' ',
    b'S', b'e', b'q', b'u', b'e', b'n', b'c', b'e', b's', b' ', b' ', b' ', b' ', b' ', b' ', b' ',
    b'0', b'.', b'1', b' ',
];

fn handle(
    mut command: Command<'_, ScsiCommand, Scsi<Transport>>,
    disk: &mut Ftl<Region>,
    done: &mut usize,
    staging: &mut [u8; BLOCK],
    sense: &mut u8,
    pending: &mut Option<usize>,
) -> Result<(), TransportError<BulkOnlyError>> {
    let last = (BLOCKS - 1) as u32;
    let kind = command.kind;
    match kind {
        ScsiCommand::TestUnitReady => command.pass(),
        ScsiCommand::Inquiry {
            evpd: false, alloc_len, ..
        } => reply(command, &INQUIRY, alloc_len.into())?,
        ScsiCommand::RequestSense { alloc_len, .. } => {
            let mut data = [0; 18];
            (data[0], data[2], data[7], data[12]) = (0x70, *sense, 10, if *sense != 0 { 0x20 } else { 0 });
            *sense = 0;
            reply(command, &data, alloc_len.into())?
        }
        ScsiCommand::ReadCapacity10 => {
            let mut data = [0; 8];
            data[..4].copy_from_slice(&last.to_be_bytes());
            data[4..].copy_from_slice(&(BLOCK as u32).to_be_bytes());
            reply(command, &data, 8)?
        }
        ScsiCommand::ReadCapacity16 { alloc_len } => {
            let mut data = [0; 32];
            data[..8].copy_from_slice(&u64::from(last).to_be_bytes());
            data[8..12].copy_from_slice(&(BLOCK as u32).to_be_bytes());
            reply(command, &data, alloc_len as usize)?
        }
        ScsiCommand::ReadFormatCapacities { alloc_len } => {
            let mut data = [0, 0, 0, 8, 0, 0, 0, 0, 0x02, 0, 0, 0]; // one formatted-media descriptor
            data[4..8].copy_from_slice(&(BLOCKS as u32).to_be_bytes());
            data[9..12].copy_from_slice(&(BLOCK as u32).to_be_bytes()[1..]);
            reply(command, &data, alloc_len.into())?
        }
        ScsiCommand::ModeSense6 { alloc_len, .. } => reply(command, &[3, 0, 0, 0], alloc_len.into())?,
        ScsiCommand::ModeSense10 { alloc_len, .. } => reply(command, &[0, 6, 0, 0, 0, 0, 0, 0], alloc_len.into())?,
        ScsiCommand::Read { lba, len } | ScsiCommand::Write { lba, len } => {
            if (lba as u64).checked_add(len as u64).is_none_or(|end| end > BLOCKS as u64) {
                *sense = ILLEGAL_REQUEST;
                command.fail();
                return Ok(());
            }
            if pending.is_some() {
                return Ok(()); // staging is still waiting to be written
            }
            let (lba, total) = (lba as usize, len as usize * BLOCK);
            if *done < total {
                let (block, at) = (lba + *done / BLOCK, *done % BLOCK);
                if let ScsiCommand::Read { .. } = kind {
                    *done += command.write_data(&disk.block(block)[at..])?;
                } else {
                    let count = command.read_data(&mut staging[at..])?;
                    *done += count;
                    if count > 0 && *done % BLOCK == 0 {
                        *pending = Some(block);
                        return Ok(()); // pass only once it's written
                    }
                }
            }
            if *done >= total {
                *done = 0;
                command.pass();
            }
        }
        ScsiCommand::Unknown {
            cmd: PREVENT_ALLOW_MEDIUM_REMOVAL | START_STOP_UNIT | SYNCHRONIZE_CACHE | VERIFY,
        } => command.pass(), // writes are never cached
        _ => {
            *sense = ILLEGAL_REQUEST;
            command.fail()
        }
    }
    Ok(())
}

fn reply(
    mut command: Command<'_, ScsiCommand, Scsi<Transport>>,
    data: &[u8],
    alloc_len: usize,
) -> Result<(), TransportError<BulkOnlyError>> {
    let data = &data[..data.len().min(alloc_len)];
    command.try_write_data_all(data)?;
    command.pass();
    Ok(())
}

// FAT12, one block per cluster, 64 root entries.
const ROOT_BLOCKS: usize = 64 * 32 / BLOCK;
const FAT_BLOCKS: usize = fat_blocks();
const CLUSTERS: usize = BLOCKS - 1 - ROOT_BLOCKS - 2 * FAT_BLOCKS;

/// Smallest FAT that covers the clusters left over once it's taken its own space.
const fn fat_blocks() -> usize {
    let mut fat = 1;
    while (BLOCKS - 1 - ROOT_BLOCKS - 2 * fat + 2) * 3 / 2 + 1 > fat * BLOCK {
        fat += 1;
    }
    fat
}

const _: () = assert!(CLUSTERS < 4085, "FAT12 limit");

/// An empty FAT12 volume labelled SEQUENCES. Blocks never written read as zeros, so only these need writing.
async fn format(disk: &mut Ftl<Region>) {
    let mut boot = [0; BLOCK];
    boot[..11].copy_from_slice(b"\xeb\x3c\x90MSWIN4.1");
    boot[11..13].copy_from_slice(&(BLOCK as u16).to_le_bytes());
    boot[13] = 1; // blocks per cluster
    boot[14..16].copy_from_slice(&1u16.to_le_bytes()); // reserved blocks
    boot[16] = 2; // FATs
    boot[17..19].copy_from_slice(&64u16.to_le_bytes()); // root entries
    boot[19..21].copy_from_slice(&(BLOCKS as u16).to_le_bytes());
    boot[21] = 0xf8; // fixed disk
    boot[22..24].copy_from_slice(&(FAT_BLOCKS as u16).to_le_bytes());
    boot[24..26].copy_from_slice(&1u16.to_le_bytes()); // blocks per track
    boot[26..28].copy_from_slice(&1u16.to_le_bytes()); // heads
    boot[36] = 0x80; // drive number
    boot[38] = 0x29; // extended boot signature
    boot[39..43].copy_from_slice(&0x4e56_0001u32.to_le_bytes()); // volume serial
    boot[43..54].copy_from_slice(b"SEQUENCES  ");
    boot[54..62].copy_from_slice(b"FAT12   ");
    boot[510..512].copy_from_slice(&[0x55, 0xaa]);
    disk.write(0, &boot).await;

    let mut fat = [0; BLOCK];
    fat[..3].copy_from_slice(&[0xf8, 0xff, 0xff]);
    disk.write(1, &fat).await;
    disk.write(1 + FAT_BLOCKS, &fat).await;

    let mut root = [0; BLOCK];
    root[..11].copy_from_slice(b"SEQUENCES  ");
    root[11] = 0x08; // volume label
    disk.write(1 + 2 * FAT_BLOCKS, &root).await;
}
