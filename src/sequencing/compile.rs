//! Event times are absolute. Each bank starts low and holds its last value.
#[derive(Clone, Copy)]
pub enum Output {
    /// Bits 0–27 map to GPIO0–27. Changes on GPIO12–19 go to HSTX at subcycle zero.
    /// When using explicit HSTX events, leave those bits clear. Bits 28–30 are reserved; bit 31 is ignored.
    Pio0(u32),
    /// Bit 0 drives GPIO12 after its start-marker preamble. Subcycle counts DDR half-clocks.
    Hstx { subcycle: u8, pins: u8 },
}

pub type Event = (u32, Output);

#[derive(Debug, PartialEq)]
pub enum Error {
    ClockRatio,
    PinMask,
    EventOrder { cycle: u32 },
    ConflictingOutput { cycle: u32 },
    HoldTooShort { from: u32, to: u32 },
    BufferFull,
}

pub struct Bank<'a> {
    pub words: &'a [u32],
    pub lead_cycles: u8,
}

pub struct Burst<'a> {
    pub pio: Bank<'a>,
    pub hstx: &'a [u32],
}

pub const MARKER_GPIO: u8 = 12;
const MARKER_BIT: u8 = 1;
const HSTX_GPIO_MASK: u32 = 0xff << MARKER_GPIO;
const MARKER_LOW_CYCLES: u64 = 4;
// Nominal marker-to-data delay; verify at the pins for each clock profile.
const MARKER_HIGH_CYCLES: u64 = 4;

const fn marker_words(slots: u64) -> u64 {
    (MARKER_LOW_CYCLES + MARKER_HIGH_CYCLES) * slots / 4
}

// PIO snapshots only need an HSTX sample when their HSTX lanes change. Lanes outside `routed` stay low.
const fn hstx_sample(output: Output, previous_lanes: &mut u8, routed: u32) -> Option<(u8, u8)> {
    let routed_lanes = ((routed & HSTX_GPIO_MASK) >> MARKER_GPIO) as u8;
    match output {
        Output::Hstx { subcycle, pins } => Some((subcycle, pins & routed_lanes)),
        Output::Pio0(word) => {
            let lanes = ((word & routed & HSTX_GPIO_MASK) >> MARKER_GPIO) as u8;
            if lanes == *previous_lanes {
                return None;
            }
            *previous_lanes = lanes;
            Some((0, lanes))
        }
    }
}

pub const fn hstx_capacity(events: &[Event], slots: u32, limit: usize) -> usize {
    if events.is_empty() {
        return 0;
    }
    let prefix = marker_words(slots as u64);
    let mut words = prefix + 1;
    let mut previous_lanes = 0;
    let mut i = 0;
    while i < events.len() {
        let (cycle, output) = events[i];
        if let Some((subcycle, _)) = hstx_sample(output, &mut previous_lanes, !0) {
            let edge = cycle as u64 * slots as u64 + subcycle as u64;
            let needed = prefix + edge / 4 + 2;
            if needed > words {
                words = needed;
            }
        }
        i += 1;
    }
    if words > limit as u64 { limit } else { words as usize }
}

/// Every GPIO bit that playback can drive.
pub const ALL_ROUTED: u32 = 0x0fff_ffff;

/// Every GPIO this sequence ever drives high.
pub fn touched(events: &[Event]) -> u32 {
    events.iter().fold(0, |mask, &(_, output)| match output {
        Output::Pio0(word) => mask | word & ALL_ROUTED,
        Output::Hstx { pins, .. } => mask | u32::from(pins) << MARKER_GPIO,
    })
}

impl<'a> Burst<'a> {
    /// [`Self::compile_routed`] with every GPIO routed.
    pub fn compile(
        events: &[Event],
        sys_hz: u32,
        hstx_hz: u32,
        pio: &'a mut [u32],
        hstx: &'a mut [u32],
    ) -> Result<Self, Error> {
        Self::compile_routed(events, ALL_ROUTED, sys_hz, hstx_hz, pio, hstx)
    }

    /// Bits of GPIOs outside `routed` are dropped: those pins hold still.
    pub fn compile_routed(
        events: &[Event],
        routed: u32,
        sys_hz: u32,
        hstx_hz: u32,
        pio: &'a mut [u32],
        hstx: &'a mut [u32],
    ) -> Result<Self, Error> {
        if sys_hz == 0 || hstx_hz < sys_hz || !hstx_hz.is_multiple_of(sys_hz) {
            return Err(Error::ClockRatio);
        }
        let slots = u64::from(hstx_hz / sys_hz) * 2;
        let hstx_data = events.iter().any(|(_, output)| matches!(output, Output::Hstx { .. }));
        let mut previous = None;
        for &(cycle, output) in events {
            if let Output::Pio0(word) = output {
                let pins = word & 0x7fff_ffff;
                if pins >> 28 != 0 || (hstx_data && pins & HSTX_GPIO_MASK != 0) {
                    return Err(Error::PinMask);
                }
                if let Some((last, state)) = previous {
                    if cycle < last {
                        return Err(Error::EventOrder { cycle });
                    }
                    if cycle == last && pins != state {
                        return Err(Error::ConflictingOutput { cycle });
                    }
                }
                previous = Some((cycle, pins));
            }
        }
        let hstx = compile_hstx(events, routed, slots, hstx)?;
        let pio = compile_pio(events, routed, pio)?;
        Ok(Self { pio, hstx })
    }
}

fn compile_pio<'a>(events: &[Event], routed: u32, buffer: &'a mut [u32]) -> Result<Bank<'a>, Error> {
    let mut used = 0;
    let mut last_cycle = 0;
    let mut end_cycle = 0;
    let mut state = 0;
    let mut lead_cycles = 0;

    for &(cycle, output) in events {
        let Output::Pio0(word) = output else { continue };
        end_cycle = cycle;
        let pins = word & routed & ALL_ROUTED & !HSTX_GPIO_MASK;
        if pins == state {
            continue;
        }
        if used == 0 && last_cycle == 0 && state == 0 && cycle < 3 {
            lead_cycles = cycle as u8;
        } else {
            let count = (cycle - last_cycle).checked_sub(3).ok_or(Error::HoldTooShort {
                from: last_cycle,
                to: cycle,
            })?;
            buffer.get_mut(used..used + 2).ok_or(Error::BufferFull)?.copy_from_slice(&[state, count]);
            used += 2;
        }
        last_cycle = cycle;
        state = pins;
    }
    if !events.is_empty() {
        let final_hold = (end_cycle - last_cycle).saturating_sub(3);
        buffer.get_mut(used..used + 2).ok_or(Error::BufferFull)?.copy_from_slice(&[state, final_hold]);
        used += 2;
    }
    Ok(Bank {
        words: &buffer[..used],
        lead_cycles,
    })
}

fn compile_hstx<'a>(events: &[Event], routed: u32, slots: u64, buffer: &'a mut [u32]) -> Result<&'a [u32], Error> {
    if events.is_empty() {
        return Ok(&[]);
    }
    let prefix = usize::try_from(marker_words(slots)).map_err(|_| Error::BufferFull)?;
    let (marker, data) = buffer.split_at_mut_checked(prefix).ok_or(Error::BufferFull)?;
    let low_words = (MARKER_LOW_CYCLES * slots / 4) as usize;
    marker[..low_words].fill(0);
    marker[low_words..].fill(u32::from_le_bytes([MARKER_BIT; 4]));

    let mut next = 0;
    let mut state = 0;
    let mut previous_lanes = 0;
    for &(cycle, output) in events {
        let Some((subcycle, pins)) = hstx_sample(output, &mut previous_lanes, routed) else {
            continue;
        };
        if u64::from(subcycle) >= slots {
            return Err(Error::ClockRatio);
        }
        let edge = usize::try_from(
            u64::from(cycle)
                .checked_mul(slots)
                .and_then(|n| n.checked_add(subcycle.into()))
                .ok_or(Error::BufferFull)?,
        )
        .map_err(|_| Error::BufferFull)?;
        if edge < next {
            return Err(Error::EventOrder { cycle });
        }
        if edge / 4 + 2 > data.len() {
            return Err(Error::BufferFull);
        }
        for slot in next..edge {
            set_sample(data, slot, state);
        }
        set_sample(data, edge, pins);
        state = pins;
        next = edge + 1;
    }
    let words = next.div_ceil(4) + 1;
    if words > data.len() {
        return Err(Error::BufferFull);
    }
    for slot in next..words * 4 {
        set_sample(data, slot, state);
    }
    Ok(&buffer[..prefix + words])
}

fn set_sample(buffer: &mut [u32], slot: usize, pins: u8) {
    let shift = (slot % 4) * 8;
    let word = &mut buffer[slot / 4];
    *word = (*word & !(0xff << shift)) | (u32::from(pins) << shift);
}

#[cfg(test)]
mod tests {
    use super::{Burst, Error, Output::*};

    #[test]
    fn unrouted_lines_hold_still() {
        // GPIO0 routed, GPIO1 not; HSTX lane for GPIO13 routed, GPIO14 not.
        let routed = 1 << 0 | 1 << 13;
        let events = [(0, Pio0(0b11 | 1 << 13 | 1 << 14)), (10, Pio0(0))];
        let (mut pio, mut hstx) = ([0; 8], [0; 64]);
        let burst = Burst::compile_routed(&events, routed, 150, 150, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words[0], 0b01, "GPIO1 must not be driven");
        let lanes = burst.hstx.iter().fold(0, |all, word| all | word.to_le_bytes().iter().fold(0, |a, b| a | b));
        assert_eq!(lanes & !0b11, 0, "only the marker lane and GPIO13's lane carry data");
        assert_eq!(super::touched(&events), 0b11 | 1 << 13 | 1 << 14);
    }

    #[test]
    fn pio_holds_for_exact_cycle_counts() {
        let events = [(1, Pio0(1)), (2, Pio0(1)), (8, Pio0(0))];
        let mut pio = [0; 4];
        let mut hstx = [0; 9];
        let burst = Burst::compile(&events, 501, 1002, &mut pio, &mut hstx).unwrap();
        assert_eq!(
            burst.hstx,
            &[0, 0, 0, 0, 0x01010101, 0x01010101, 0x01010101, 0x01010101, 0]
        );
        assert_eq!(burst.pio.lead_cycles, 1);
        assert_eq!(burst.pio.words, &[1, 4, 0, 0]);
    }

    #[test]
    fn repeated_final_snapshot_holds_until_its_timestamp() {
        let events = [(0, Pio0(1)), (1_000, Pio0(1))];
        let mut pio = [0; 2];
        let mut hstx = [0; 5];
        let burst = Burst::compile(&events, 150, 150, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words, &[1, 997]);
    }

    #[test]
    fn routes_gpio_snapshots_to_their_fixed_peripherals() {
        const EVENTS: [super::Event; 3] = [
            (0, Pio0((1 << 11) | (1 << 13) | (1 << 20))),
            (1, Pio0((1 << 11) | (1 << 19) | (1 << 20))),
            (2, Pio0((1 << 11) | (1 << 20))),
        ];
        let mut pio = [0; 2];
        let mut hstx = [0; super::hstx_capacity(&EVENTS, 4, 100)];
        let burst = Burst::compile(&EVENTS, 501, 1002, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words, &[(1 << 11) | (1 << 20), 0]);
        assert_eq!(&burst.hstx[8..], &[0x02020202, 0x80808080, 0, 0]);
    }

    #[test]
    fn compiles_hundreds_of_blocks_without_expanding_holds() {
        const N: usize = 600;
        let events: [_; N] = core::array::from_fn(|i| ((i as u32) * 3, Pio0(1 + (i as u32 % 2))));
        let mut pio = [0; 2 * N];
        let mut hstx = [0; 5];
        let burst = Burst::compile(&events, 150, 150, &mut pio, &mut hstx).unwrap();
        for (i, block) in burst.pio.words.chunks_exact(2).enumerate() {
            assert_eq!(block, &[1 + (i as u32 % 2), 0]);
        }

        let burst = Burst::compile(&[(u32::MAX, Pio0(7))], 150, 150, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words, &[0, u32::MAX - 3, 7, 0]);
    }

    #[test]
    fn packs_ddr_edges_across_fifo_refills_and_holds_the_last_level() {
        let events = [(0, Hstx { subcycle: 1, pins: 2 }), (100, Hstx { subcycle: 2, pins: 4 })];
        let mut words = [u32::MAX; 110];
        let mut pio = [0; 2];
        let burst = Burst::compile(&events, 501, 1002, &mut pio, &mut words).unwrap();
        assert_eq!(burst.hstx[8], 0x02020200);
        assert_eq!(burst.hstx[107], 0x02020202);
        assert_eq!(burst.hstx[108..], [0x04040202, 0x04040404]);
        assert_eq!(burst.pio.words, &[0, 0]);
    }

    #[test]
    fn mixed_sequence_places_cycle_zero_after_the_marker() {
        let events = [(1, Pio0(1 << 24)), (0, Hstx { subcycle: 1, pins: 2 })];
        for ratio in [1, 2] {
            let mut storage = [u32::MAX; 10];
            let mut pio = [0; 2];
            let burst = Burst::compile(&events, 150, 150 * ratio, &mut pio, &mut storage).unwrap();
            let phase_words = (2 * ratio) as usize;
            assert_eq!(burst.pio.lead_cycles, 1);
            assert_eq!(burst.hstx.len(), super::hstx_capacity(&events, 2 * ratio, 10));
            assert!(burst.hstx[..phase_words].iter().all(|&word| word == 0));
            assert!(burst.hstx[phase_words..2 * phase_words].iter().all(|&word| word == 0x01010101));
            assert_eq!(&burst.hstx[2 * phase_words..], &[0x02020200, 0x02020202]);
        }
    }

    #[test]
    fn gpio12_carries_waveform_data_after_the_preamble() {
        let snapshots = [(0, Pio0(1 << 12)), (1, Pio0(0))];
        let subcycles = [
            (0, Pio0(0)),
            (0, Hstx { subcycle: 1, pins: 1 }),
            (0, Hstx { subcycle: 3, pins: 0 }),
        ];
        for (events, expected) in [
            (&snapshots[..], &[0x01010101, 0, 0][..]),
            (&subcycles[..], &[0x00010100, 0][..]),
        ] {
            let mut pio = [0; 4];
            let mut hstx = [0; 11];
            let burst = Burst::compile(events, 501, 1002, &mut pio, &mut hstx).unwrap();
            assert_eq!(
                &burst.hstx[..8],
                &[0, 0, 0, 0, 0x01010101, 0x01010101, 0x01010101, 0x01010101]
            );
            assert_eq!(&burst.hstx[8..], expected);
        }
    }

    #[test]
    fn invalid_sequences_return_errors() {
        let edge = Hstx { subcycle: 1, pins: 2 };
        for (events, expected) in [
            (
                &[(10, Pio0(1)), (12, Pio0(0))][..],
                Error::HoldTooShort { from: 10, to: 12 },
            ),
            (&[(3, Pio0(0)), (1, Pio0(1))], Error::EventOrder { cycle: 1 }),
            (&[(0, Pio0(0)), (0, Pio0(1))], Error::ConflictingOutput { cycle: 0 }),
            (&[(0, Pio0(1 << 28))], Error::PinMask),
            (&[(0, Pio0(1 << 13)), (0, edge)], Error::PinMask),
            (&[(0, Hstx { subcycle: 2, pins: 1 })], Error::ClockRatio),
            (&[(1000, edge)], Error::BufferFull),
        ] {
            let result = Burst::compile(events, 150, 150, &mut [0; 8], &mut [0; 8]).err();
            assert_eq!(result, Some(expected));
        }
        assert_eq!(
            Burst::compile(&[(0, Pio0(1))], 1, 1, &mut [], &mut []).err(),
            Some(Error::BufferFull)
        );
    }
}
