//! Wear-levelled 512-byte blocks on NOR flash, for a FAT volume.
//!
//! NOR flash only erases whole 4 KiB sectors, and programming can only clear bits, so blocks are never rewritten
//! in place. Each sector is 7 data slots plus an entry table:
//!
//! | 0..3584           | 3584..3640                          | rest   |
//! |-------------------|-------------------------------------|--------|
//! | 7 × 512-byte data | 7 × (block, !block, sequence) entry | unused |
//!
//! A write programs the block into the next erased slot, then its entry (~1 ms, no erase). Newer sequence numbers
//! win at mount, and a slot only counts once its entry is in, so losing power mid-write keeps the old copy.
//! When erased sectors run low, the sector with the fewest live blocks is copied out and erased. New sectors are
//! taken round-robin, which spreads erases.
//!
//! ponytail: dynamic wear levelling only: sectors full of data that never changes stay put. Fine for a volume of
//! small files that get rewritten; move the oldest sector now and then if that ever matters.

pub const BLOCK: usize = 512;
pub const SECTOR: usize = 4096;
pub const SECTORS: usize = 256;
/// Visible capacity. FAT never says which blocks it has freed, so a used volume looks full; an eighth of the region
/// stays spare so cleanup finds mostly-dead sectors (random rewrites of a full volume: ~1 erase per 2 writes;
/// with 4 spare sectors it was ~1 per write).
pub const BLOCKS: usize = (SECTORS - 32) * SLOTS;

const SLOTS: usize = 7;
const ENTRIES: usize = SLOTS * BLOCK;
const ENTRY: usize = 8;
const PAGE: usize = 256;
const NONE: u16 = u16::MAX;

static ZEROS: [u8; BLOCK] = [0; BLOCK];

#[allow(async_fn_in_trait)] // single-threaded executor, no Send needed
pub trait Flash {
    /// `len` bytes at `at` in the region, as they read now.
    fn read(&self, at: usize, len: usize) -> &[u8];
    async fn erase(&mut self, sector: usize);
    /// Clears bits only; `at` and `data.len()` are multiples of 256. `data` must not be in flash.
    async fn program(&mut self, at: usize, data: &[u8]);
}

pub struct Ftl<F> {
    flash: F,
    /// Slot holding each block's latest copy.
    map: [u16; BLOCKS],
    /// Per sector: latest copies in it, and erased slots left at its end.
    live: [u8; SECTORS],
    free: [u8; SECTORS],
    /// The sector being filled.
    active: Option<usize>,
    /// Where to look for the next erased sector.
    next: usize,
    sequence: u32,
}

impl<F: Flash> Ftl<F> {
    pub fn mount(flash: F) -> Self {
        let mut ftl = Self {
            flash,
            map: [NONE; BLOCKS],
            live: [0; SECTORS],
            free: [0; SECTORS],
            active: None,
            next: 0,
            sequence: 0,
        };
        let mut sequences = [0u32; BLOCKS];
        for sector in 0..SECTORS {
            for index in 0..SLOTS {
                let slot = sector * SLOTS + index;
                let Some((lba, sequence)) = ftl.entry(slot) else {
                    continue;
                };
                if ftl.map[lba] == NONE || sequence > sequences[lba] {
                    if ftl.map[lba] != NONE {
                        ftl.live[usize::from(ftl.map[lba]) / SLOTS] -= 1;
                    }
                    ftl.map[lba] = slot as u16;
                    ftl.live[sector] += 1;
                    sequences[lba] = sequence;
                }
                if sequence >= ftl.sequence {
                    ftl.sequence = sequence;
                    ftl.next = sector + 1;
                }
            }
            // Only untouched slots at the end are usable; anything else (a torn write) waits for cleanup.
            ftl.free[sector] =
                (0..SLOTS).rev().take_while(|&index| ftl.untouched(sector * SLOTS + index)).count() as u8;
        }
        // Carry on filling the newest sector. After power loss mid-cleanup it holds the spare erased sector's
        // remaining room, which the next write's cleanup needs.
        let newest = (ftl.next + SECTORS - 1) % SECTORS;
        if ftl.sequence > 0 && ftl.free[newest] > 0 {
            ftl.active = Some(newest);
        }
        ftl
    }

    /// Nothing has ever been written.
    pub fn is_blank(&self) -> bool {
        self.map.iter().all(|&slot| slot == NONE)
    }

    /// Block `lba` (< [`BLOCKS`]); never-written blocks read as zeros.
    pub fn block(&self, lba: usize) -> &[u8] {
        match self.map[lba] {
            NONE => &ZEROS,
            slot => self.flash.read(data_at(usize::from(slot)), BLOCK),
        }
    }

    /// Writes block `lba` (< [`BLOCKS`]). `data` must be in RAM.
    pub async fn write(&mut self, lba: usize, data: &[u8; BLOCK]) {
        // Keep one erased sector back so cleanup always has somewhere to copy to. None left means power failed
        // mid-cleanup; the active sector has room for the next one (mount picked it).
        loop {
            let erased = self.free.iter().filter(|&&f| usize::from(f) == SLOTS).count();
            if erased == 0 || (erased == 1 && self.active.is_none_or(|s| self.free[s] == 0)) {
                self.clean().await;
            } else {
                break;
            }
        }
        self.put(lba, data).await;
    }

    async fn put(&mut self, lba: usize, data: &[u8; BLOCK]) {
        let slot = self.take_slot();
        self.flash.program(data_at(slot), data).await;
        self.sequence += 1;
        let mut page = [0xff; PAGE];
        let at = slot % SLOTS * ENTRY;
        page[at..at + 2].copy_from_slice(&(lba as u16).to_le_bytes());
        page[at + 2..at + 4].copy_from_slice(&(!(lba as u16)).to_le_bytes());
        page[at + 4..at + 8].copy_from_slice(&self.sequence.to_le_bytes());
        self.flash.program(slot / SLOTS * SECTOR + ENTRIES, &page).await;

        if self.map[lba] != NONE {
            self.live[usize::from(self.map[lba]) / SLOTS] -= 1;
        }
        self.map[lba] = slot as u16;
        self.live[slot / SLOTS] += 1;
    }

    fn take_slot(&mut self) -> usize {
        loop {
            if let Some(sector) = self.active.filter(|&s| self.free[s] > 0) {
                self.free[sector] -= 1;
                return sector * SLOTS + (SLOTS - 1 - usize::from(self.free[sector]));
            }
            let sector = (0..SECTORS).map(|i| (self.next + i) % SECTORS).find(|&s| usize::from(self.free[s]) == SLOTS);
            let sector = sector.expect("an erased sector is always kept back");
            self.active = Some(sector);
            self.next = sector + 1;
        }
    }

    /// Copies the live blocks out of the sector with the fewest, then erases it.
    async fn clean(&mut self) {
        let victim = (0..SECTORS)
            .filter(|&s| Some(s) != self.active && usize::from(self.free[s]) < SLOTS)
            .min_by_key(|&s| self.live[s])
            .expect("something to clean");
        let mut copies = [(0, [0; BLOCK]); SLOTS]; // flash can't be read while it's being programmed
        let mut count = 0;
        for slot in victim * SLOTS..(victim + 1) * SLOTS {
            if let Some((lba, _)) = self.entry(slot).filter(|&(lba, _)| usize::from(self.map[lba]) == slot) {
                copies[count].0 = lba;
                copies[count].1.copy_from_slice(self.flash.read(data_at(slot), BLOCK));
                count += 1;
            }
        }
        let erased = self.free.iter().filter(|&&f| usize::from(f) == SLOTS).count();
        let room = self.active.map_or(0, |s| usize::from(self.free[s])) + erased * SLOTS;
        // Only after power failed mid-cleanup more than once (each failure can waste a slot): no room anywhere,
        // so rewrite the victim in place.
        // ponytail: losing power during this in-place rewrite loses its blocks; it needs repeated failures first.
        let in_place = count > room;
        if in_place {
            self.erase(victim).await;
            self.active = Some(victim);
            copies[..count].iter().for_each(|&(lba, _)| self.map[lba] = NONE);
        }
        for (lba, data) in &copies[..count] {
            self.put(*lba, data).await;
        }
        if !in_place {
            self.erase(victim).await;
        }
    }

    async fn erase(&mut self, sector: usize) {
        self.flash.erase(sector).await;
        self.free[sector] = SLOTS as u8;
        self.live[sector] = 0;
    }

    fn entry(&self, slot: usize) -> Option<(usize, u32)> {
        let bytes = self.flash.read(slot / SLOTS * SECTOR + ENTRIES + slot % SLOTS * ENTRY, ENTRY);
        let half = |at: usize| u16::from_le_bytes([bytes[at], bytes[at + 1]]);
        let (lba, check) = (half(0), half(2));
        let sequence = u32::from_le_bytes(bytes[4..8].try_into().unwrap());
        (lba == !check && usize::from(lba) < BLOCKS && sequence != u32::MAX).then_some((usize::from(lba), sequence))
    }

    fn untouched(&self, slot: usize) -> bool {
        let entry = self.flash.read(slot / SLOTS * SECTOR + ENTRIES + slot % SLOTS * ENTRY, ENTRY);
        entry.iter().chain(self.flash.read(data_at(slot), BLOCK)).all(|&b| b == 0xff)
    }
}

fn data_at(slot: usize) -> usize {
    slot / SLOTS * SECTOR + slot % SLOTS * BLOCK
}

#[cfg(test)]
mod tests {
    use super::*;
    use core::future::Future;

    struct Ram {
        bytes: Vec<u8>,
        erases: Vec<u32>,
        /// Simulate power loss: drop the next entry-table program.
        tear: bool,
        /// Simulate power loss: programs and erases left before the power goes.
        power: usize,
    }

    impl Flash for &mut Ram {
        fn read(&self, at: usize, len: usize) -> &[u8] {
            &self.bytes[at..at + len]
        }
        async fn erase(&mut self, sector: usize) {
            if self.power == 0 {
                return;
            }
            self.power -= 1;
            self.erases[sector] += 1;
            self.bytes[sector * SECTOR..(sector + 1) * SECTOR].fill(0xff);
        }
        async fn program(&mut self, at: usize, data: &[u8]) {
            assert!(at % PAGE == 0 && data.len() % PAGE == 0);
            if self.tear && at % SECTOR == ENTRIES {
                self.tear = false;
                return;
            }
            if self.power == 0 {
                return;
            }
            self.power -= 1;
            for (byte, new) in self.bytes[at..at + data.len()].iter_mut().zip(data) {
                *byte &= new;
            }
        }
    }

    /// The fake flash never waits, so one poll finishes any write.
    fn write(ftl: &mut Ftl<&mut Ram>, lba: usize, data: &[u8; BLOCK]) {
        let mut cx = core::task::Context::from_waker(core::task::Waker::noop());
        assert!(core::pin::pin!(ftl.write(lba, data)).poll(&mut cx).is_ready());
    }

    fn blank() -> Ram {
        Ram {
            bytes: vec![0xff; SECTORS * SECTOR],
            erases: vec![0; SECTORS],
            tear: false,
            power: usize::MAX,
        }
    }

    fn block(seed: u32) -> [u8; BLOCK] {
        core::array::from_fn(|i| (seed as usize * 31 + i) as u8)
    }

    #[test]
    fn full_volume_survives_heavy_rewriting_and_remounts() {
        let mut ram = blank();
        let mut ftl = Ftl::mount(&mut ram);
        assert!(ftl.is_blank() && ftl.block(5) == &ZEROS[..]);
        let mut shadow = vec![0u32; BLOCKS];
        for lba in 0..BLOCKS {
            write(&mut ftl, lba, &block(lba as u32));
            shadow[lba] = lba as u32;
        }
        // Rewrite a full volume many times over: forces constant cleanup.
        let mut rng = 12345u32;
        for round in 0..40_000u32 {
            rng = rng.wrapping_mul(1_103_515_245).wrapping_add(12345);
            let lba = if round % 3 == 0 {
                0
            } else {
                (rng >> 8) as usize % BLOCKS
            }; // the FAT gets hammered
            write(&mut ftl, lba, &block(round + 7));
            shadow[lba] = round + 7;
        }
        drop(ftl);

        let ftl = Ftl::mount(&mut ram);
        for lba in 0..BLOCKS {
            assert_eq!(ftl.block(lba), &block(shadow[lba])[..], "block {lba}");
        }
        drop(ftl);
        let total: u32 = ram.erases.iter().sum();
        let max = *ram.erases.iter().max().unwrap();
        assert!(
            max <= 3 * total / SECTORS as u32,
            "erases spread: max {max}, mean {}",
            total / SECTORS as u32
        );
        assert!(total < 22_000, "fewer erases than writes even when full: {total}");
    }

    #[test]
    fn power_loss_anywhere_keeps_data_and_the_drive_writable() {
        let mut ram = blank();
        let mut ftl = Ftl::mount(&mut ram);
        let mut shadow = vec![0u32; BLOCKS];
        for lba in 0..BLOCKS {
            write(&mut ftl, lba, &block(lba as u32));
            shadow[lba] = lba as u32;
        }
        drop(ftl);
        let mut rng = 7u32;
        let mut next = || {
            rng = rng.wrapping_mul(1_103_515_245).wrapping_add(12345);
            rng >> 8
        };
        for cut in 0..200u32 {
            // Power fails somewhere in the next ~40 flash operations: often mid-cleanup on a full volume.
            ram.power = next() as usize % 40;
            let mut ftl = Ftl::mount(&mut ram);
            let mut in_flight = None;
            for round in 0.. {
                let lba = next() as usize % BLOCKS;
                let data = cut * 1000 + round + 1_000_000;
                write(&mut ftl, lba, &block(data));
                if ftl.flash.power == 0 {
                    in_flight = Some((lba, data)); // may or may not have landed
                    break;
                }
                shadow[lba] = data;
            }
            drop(ftl);
            ram.power = usize::MAX;
            let ftl = Ftl::mount(&mut ram);
            for lba in 0..BLOCKS {
                match in_flight {
                    Some((l, data)) if l == lba && ftl.block(lba) == &block(data)[..] => shadow[lba] = data,
                    _ => assert_eq!(ftl.block(lba), &block(shadow[lba])[..], "cut {cut}, block {lba}"),
                }
            }
        }
    }

    #[test]
    fn torn_write_keeps_the_old_copy() {
        let mut ram = blank();
        write(&mut Ftl::mount(&mut ram), 3, &block(1));
        ram.tear = true;
        write(&mut Ftl::mount(&mut ram), 3, &block(2));
        let mut ftl = Ftl::mount(&mut ram);
        assert_eq!(ftl.block(3), &block(1)[..]);
        write(&mut ftl, 3, &block(4)); // and the torn slot doesn't get in the way
        assert_eq!(Ftl::mount(&mut ram).block(3), &block(4)[..]);
    }
}
