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

pub trait Flash {
    /// `len` bytes at `at` in the region, as they read now.
    fn read(&self, at: usize, len: usize) -> &[u8];
    fn erase(&mut self, sector: usize);
    /// Clears bits only; `at` and `data.len()` are multiples of 256. `data` must not be in flash.
    fn program(&mut self, at: usize, data: &[u8]);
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
    pub fn write(&mut self, lba: usize, data: &[u8; BLOCK]) {
        self.put(lba, data, false);
    }

    fn put(&mut self, lba: usize, data: &[u8; BLOCK], cleaning: bool) {
        let slot = self.take_slot(cleaning);
        self.flash.program(data_at(slot), data);
        self.sequence += 1;
        let mut page = [0xff; PAGE];
        let at = slot % SLOTS * ENTRY;
        page[at..at + 2].copy_from_slice(&(lba as u16).to_le_bytes());
        page[at + 2..at + 4].copy_from_slice(&(!(lba as u16)).to_le_bytes());
        page[at + 4..at + 8].copy_from_slice(&self.sequence.to_le_bytes());
        self.flash.program(slot / SLOTS * SECTOR + ENTRIES, &page);

        if self.map[lba] != NONE {
            self.live[usize::from(self.map[lba]) / SLOTS] -= 1;
        }
        self.map[lba] = slot as u16;
        self.live[slot / SLOTS] += 1;
    }

    fn take_slot(&mut self, cleaning: bool) -> usize {
        loop {
            if let Some(sector) = self.active.filter(|&s| self.free[s] > 0) {
                self.free[sector] -= 1;
                return sector * SLOTS + (SLOTS - 1 - usize::from(self.free[sector]));
            }
            // Keep one erased sector back so cleanup always has somewhere to copy to.
            if !cleaning && self.free.iter().filter(|&&f| usize::from(f) == SLOTS).count() <= 1 {
                self.clean();
                continue;
            }
            let sector = (0..SECTORS).map(|i| (self.next + i) % SECTORS).find(|&s| usize::from(self.free[s]) == SLOTS);
            let sector = sector.expect("an erased sector is always kept back");
            self.active = Some(sector);
            self.next = sector + 1;
        }
    }

    /// Copies the live blocks out of the sector with the fewest, then erases it.
    fn clean(&mut self) {
        let victim = (0..SECTORS)
            .filter(|&s| Some(s) != self.active && usize::from(self.free[s]) < SLOTS)
            .min_by_key(|&s| self.live[s])
            .expect("something to clean");
        for slot in victim * SLOTS..(victim + 1) * SLOTS {
            if let Some((lba, _)) = self.entry(slot).filter(|&(lba, _)| usize::from(self.map[lba]) == slot) {
                let mut data = [0; BLOCK]; // flash can't be read while it's being programmed
                data.copy_from_slice(self.flash.read(data_at(slot), BLOCK));
                self.put(lba, &data, true);
            }
        }
        self.flash.erase(victim);
        self.free[victim] = SLOTS as u8;
        self.live[victim] = 0;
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

    struct Ram {
        bytes: Vec<u8>,
        erases: Vec<u32>,
        /// Simulate power loss: drop the next entry-table program.
        tear: bool,
    }

    impl Flash for &mut Ram {
        fn read(&self, at: usize, len: usize) -> &[u8] {
            &self.bytes[at..at + len]
        }
        fn erase(&mut self, sector: usize) {
            self.erases[sector] += 1;
            self.bytes[sector * SECTOR..(sector + 1) * SECTOR].fill(0xff);
        }
        fn program(&mut self, at: usize, data: &[u8]) {
            assert!(at % PAGE == 0 && data.len() % PAGE == 0);
            if self.tear && at % SECTOR == ENTRIES {
                self.tear = false;
                return;
            }
            for (byte, new) in self.bytes[at..at + data.len()].iter_mut().zip(data) {
                *byte &= new;
            }
        }
    }

    fn blank() -> Ram {
        Ram {
            bytes: vec![0xff; SECTORS * SECTOR],
            erases: vec![0; SECTORS],
            tear: false,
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
            ftl.write(lba, &block(lba as u32));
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
            ftl.write(lba, &block(round + 7));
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
    fn torn_write_keeps_the_old_copy() {
        let mut ram = blank();
        Ftl::mount(&mut ram).write(3, &block(1));
        ram.tear = true;
        Ftl::mount(&mut ram).write(3, &block(2));
        let mut ftl = Ftl::mount(&mut ram);
        assert_eq!(ftl.block(3), &block(1)[..]);
        ftl.write(3, &block(4)); // and the torn slot doesn't get in the way
        assert_eq!(Ftl::mount(&mut ram).block(3), &block(4)[..]);
    }
}
