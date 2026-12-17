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

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "sequence rejected: {self:?}") // ponytail: Debug names say enough
    }
}

impl core::error::Error for Error {}

#[derive(Clone, Copy)]
pub struct Bank<'a> {
    pub words: &'a [u32],
    pub lead_cycles: u8,
}

#[derive(Clone, Copy)]
pub struct Burst<'a> {
    pub pio: Bank<'a>,
    pub hstx: &'a [u32],
    /// Every GPIO the sequence drives high.
    pub touched: u32,
    /// What the burst's `count` step counts, if it has one.
    pub count: Option<Count>,
}

/// What to count: rising edges on GPIO `input`, in bins of `bin_cycles` system-clock cycles. Made with `.every()`
/// on an input: `spad_in.every(16)`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Count {
    pub input: u8,
    pub bin_cycles: u32,
}

impl Count {
    pub const fn new(input: u8, bin_cycles: u32) -> Self {
        assert!(input < 32, "count: inputs are GPIO0 to 31");
        assert!(
            bin_cycles >= 6 && bin_cycles % 2 == 0,
            "count: bins are an even number of cycles, at least 6"
        );
        Self { input, bin_cycles }
    }
}

/// Playback raises this pin at a burst's `count` step and the counter starts on it. GPIO2 is RFU1_MW: it reaches
/// the MW module's connector (J1 pin 40) and stops there (rev A.1 schematic), so nothing sees it.
pub const COUNT_GPIO: u8 = 2;

pub const MARKER_GPIO: u8 = 12;
const MARKER_BIT: u8 = 1;
const HSTX_GPIO_MASK: u32 = 0xff << MARKER_GPIO;
const MARKER_LOW_CYCLES: u64 = 4;
// Nominal marker-to-data delay; verify at the pins for each clock profile.
const MARKER_HIGH_CYCLES: u64 = 4;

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

/// HSTX words `events` compile to (at most `limit`), for sizing the buffer in a const.
pub const fn hstx_capacity(events: &[Event], slots: u32, limit: usize) -> usize {
    match encode_hstx(events, !0, slots as u64, &mut []) {
        Ok(words) if words < limit => words,
        _ => limit,
    }
}

/// Every GPIO bit that playback can drive.
pub const ALL_ROUTED: u32 = 0x0fff_ffff;

/// Every GPIO this sequence ever drives high (not the count trigger, which is playback's own).
pub const fn touched(events: &[Event]) -> u32 {
    let (mut mask, mut i) = (0, 0);
    while i < events.len() {
        mask |= match events[i].1 {
            Output::Pio0(word) => word & ALL_ROUTED,
            Output::Hstx { pins, .. } => (pins as u32) << MARKER_GPIO,
        };
        i += 1;
    }
    mask & !(1 << COUNT_GPIO)
}

/// Words (PIO and HSTX together) `events` compile to at `sys_hz`/`hstx_hz`; 0 if they don't compile.
pub const fn words_needed(events: &[Event], sys_hz: u32, hstx_hz: u32) -> usize {
    let Ok(slots) = check(events, sys_hz, hstx_hz) else {
        return 0;
    };
    match (
        encode_pio(events, ALL_ROUTED, &mut []),
        encode_hstx(events, ALL_ROUTED, slots, &mut []),
    ) {
        (Ok((pio, _)), Ok(hstx)) => pio + hstx,
        _ => 0,
    }
}

/// A compiled burst that owns its words: PIO first, then HSTX, in `N` words. Made by [`burst!`](crate::burst).
pub struct Words<const N: usize> {
    words: [u32; N],
    pio: usize,
    hstx: usize,
    lead_cycles: u8,
    touched: u32,
    count: Option<Count>,
}

impl<const N: usize> Words<N> {
    pub const fn compile(events: &[Event], count: Option<Count>, sys_hz: u32, hstx_hz: u32) -> Result<Self, Error> {
        let slots = match check(events, sys_hz, hstx_hz) {
            Ok(slots) => slots,
            Err(error) => return Err(error),
        };
        let mut words = [0; N];
        let (pio, lead_cycles) = match encode_pio(events, ALL_ROUTED, &mut words) {
            Ok((pio, _)) if pio > N => return Err(Error::BufferFull),
            Ok(compiled) => compiled,
            Err(error) => return Err(error),
        };
        let hstx = match encode_hstx(events, ALL_ROUTED, slots, words.split_at_mut(pio).1) {
            Ok(hstx) if pio + hstx > N => return Err(Error::BufferFull),
            Ok(hstx) => hstx,
            Err(error) => return Err(error),
        };
        Ok(Self {
            words,
            pio,
            hstx,
            lead_cycles,
            touched: touched(events),
            count,
        })
    }

    pub const fn burst(&self) -> Burst<'_> {
        let (pio, rest) = self.words.split_at(self.pio);
        Burst {
            pio: Bank {
                words: pio,
                lead_cycles: self.lead_cycles,
            },
            hstx: rest.split_at(self.hstx).0,
            touched: self.touched,
            count: self.count,
        }
    }
}

impl<'a, const N: usize> From<&'a Words<N>> for Burst<'a> {
    fn from(words: &'a Words<N>) -> Self {
        words.burst()
    }
}

impl<'a> From<&Burst<'a>> for Burst<'a> {
    fn from(burst: &Burst<'a>) -> Self {
        *burst
    }
}

impl Error {
    /// Fails const evaluation, so a const [`burst!`](crate::burst) that can't play is a build error.
    pub const fn reject(self) -> ! {
        match self {
            Error::ClockRatio => panic!("sequence rejected: HSTX clock isn't a whole multiple of the system clock"),
            Error::PinMask => panic!("sequence rejected: PIO word sets reserved or HSTX bits"),
            Error::EventOrder { .. } => panic!("sequence rejected: events out of order"),
            Error::ConflictingOutput { .. } => panic!("sequence rejected: two different outputs on one cycle"),
            Error::HoldTooShort { .. } => panic!("sequence rejected: PIO changes less than 3 cycles apart"),
            Error::BufferFull => panic!("sequence rejected: buffer full"),
        }
    }
}

impl<'a> Burst<'a> {
    /// [`Self::compile_routed`] with every GPIO routed.
    pub fn compile_at(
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
        let slots = check(events, sys_hz, hstx_hz)?;
        let hstx_words = encode_hstx(events, routed, slots, hstx)?;
        let (pio_words, lead_cycles) = encode_pio(events, routed, pio)?;
        Ok(Self {
            pio: Bank {
                words: pio.get(..pio_words).ok_or(Error::BufferFull)?,
                lead_cycles,
            },
            hstx: hstx.get(..hstx_words).ok_or(Error::BufferFull)?,
            touched: touched(events) & routed,
            count: None,
        })
    }
}

/// Checks the clocks and the PIO words; returns HSTX steps per cycle.
const fn check(events: &[Event], sys_hz: u32, hstx_hz: u32) -> Result<u64, Error> {
    if sys_hz == 0 || hstx_hz < sys_hz || !hstx_hz.is_multiple_of(sys_hz) {
        return Err(Error::ClockRatio);
    }
    let (mut hstx_data, mut i) = (false, 0);
    while i < events.len() {
        hstx_data |= matches!(events[i].1, Output::Hstx { .. });
        i += 1;
    }
    let (mut previous, mut i) = (None, 0);
    while i < events.len() {
        if let (cycle, Output::Pio0(word)) = events[i] {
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
        i += 1;
    }
    Ok((hstx_hz / sys_hz) as u64 * 2)
}

/// The PIO's (level, hold) pairs. Writes what fits in `out`; returns the words needed and the lead cycles.
const fn encode_pio(events: &[Event], routed: u32, out: &mut [u32]) -> Result<(usize, u8), Error> {
    let (mut used, mut last_cycle, mut end_cycle, mut state, mut lead_cycles) = (0, 0, 0, 0, 0);
    let mut i = 0;
    while i < events.len() {
        let (cycle, output) = events[i];
        i += 1;
        let Output::Pio0(word) = output else { continue };
        end_cycle = cycle;
        let pins = word & routed & ALL_ROUTED & !HSTX_GPIO_MASK;
        if pins == state {
            continue;
        }
        if used == 0 && last_cycle == 0 && state == 0 && cycle < 3 {
            lead_cycles = cycle as u8;
        } else {
            let Some(count) = (cycle - last_cycle).checked_sub(3) else {
                return Err(Error::HoldTooShort {
                    from: last_cycle,
                    to: cycle,
                });
            };
            put(out, used, [state, count]);
            used += 2;
        }
        last_cycle = cycle;
        state = pins;
    }
    if !events.is_empty() {
        put(out, used, [state, (end_cycle - last_cycle).saturating_sub(3)]);
        used += 2;
    }
    Ok((used, lead_cycles))
}

const fn put(out: &mut [u32], at: usize, pair: [u32; 2]) {
    if at + 2 <= out.len() {
        (out[at], out[at + 1]) = (pair[0], pair[1]);
    }
}

// HSTX command expander (RP2350 datasheet 12.11.5): opcode in bits 15:12, count of output words in 11:0.
const RAW: u32 = 0x0 << 12;
const RAW_REPEAT: u32 = 0x1 << 12;
const MAX_COUNT: u64 = 4095;
/// Runs of identical words at least this long become one RAW_REPEAT. At 3 the FIFO is never busier than with plain
/// words (worst case: 1 literal + 3 repeated = 4 pops for 4 words), so the DMA keeps up wherever it did before.
const MIN_REPEAT: u64 = 3;
const NO_RAW: usize = usize::MAX;

/// The command stream for the HSTX lanes. Writes what fits in `out`, returns the words needed. Gaps between edges
/// cost 2 words per 4095 output words instead of one word per 4 samples, with identical timing.
const fn encode_hstx(events: &[Event], routed: u32, slots: u64, out: &mut [u32]) -> Result<usize, Error> {
    if events.is_empty() {
        return Ok(0);
    }
    let mut stream = Stream {
        out,
        len: 0,
        raw: NO_RAW,
        raw_count: 0,
        word: 0,
        count: 0,
        partial: 0,
        fill: 0,
    };
    stream.samples(0, MARKER_LOW_CYCLES * slots);
    stream.samples(MARKER_BIT, MARKER_HIGH_CYCLES * slots);
    let (mut next, mut state, mut previous_lanes, mut i) = (0, 0, 0, 0);
    while i < events.len() {
        let (cycle, output) = events[i];
        i += 1;
        let Some((subcycle, pins)) = hstx_sample(output, &mut previous_lanes, routed) else {
            continue;
        };
        if subcycle as u64 >= slots {
            return Err(Error::ClockRatio);
        }
        let edge = cycle as u64 * slots + subcycle as u64;
        if edge < next {
            return Err(Error::EventOrder { cycle });
        }
        stream.samples(state, edge - next);
        stream.samples(pins, 1);
        (state, next) = (pins, edge + 1);
    }
    // Finish the last word, then one more of the final level while the output pipeline drains.
    stream.samples(state, (4 - stream.fill as u64) % 4 + 4);
    stream.flush();
    Ok(stream.len)
}

struct Stream<'a> {
    out: &'a mut [u32],
    len: usize,
    /// Index of the RAW command still taking words, or `NO_RAW`.
    raw: usize,
    raw_count: u32,
    /// Run of identical whole words not yet written.
    word: u32,
    count: u64,
    /// Samples of the word being assembled, one byte each.
    partial: u32,
    fill: u32,
}

impl Stream<'_> {
    const fn samples(&mut self, pins: u8, mut n: u64) {
        while n > 0 {
            if self.fill == 0 && n >= 4 {
                self.words(pins as u32 * 0x0101_0101, n / 4);
                n %= 4;
                continue;
            }
            self.partial |= (pins as u32) << (8 * self.fill);
            self.fill += 1;
            n -= 1;
            if self.fill == 4 {
                self.words(self.partial, 1);
                (self.partial, self.fill) = (0, 0);
            }
        }
    }

    const fn words(&mut self, word: u32, count: u64) {
        if self.count > 0 && word == self.word {
            self.count += count;
        } else {
            self.flush();
            (self.word, self.count) = (word, count);
        }
    }

    const fn flush(&mut self) {
        let (word, mut count) = (self.word, self.count);
        self.count = 0;
        if count >= MIN_REPEAT {
            self.raw = NO_RAW;
            while count > 0 {
                let n = if count > MAX_COUNT { MAX_COUNT } else { count };
                self.push(RAW_REPEAT | n as u32);
                self.push(word);
                count -= n;
            }
            return;
        }
        while count > 0 {
            if self.raw == NO_RAW || self.raw_count as u64 == MAX_COUNT {
                (self.raw, self.raw_count) = (self.len, 0);
                self.push(RAW);
            }
            self.push(word);
            self.raw_count += 1;
            self.set(self.raw, RAW | self.raw_count);
            count -= 1;
        }
    }

    const fn push(&mut self, word: u32) {
        self.set(self.len, word);
        self.len += 1;
    }

    const fn set(&mut self, at: usize, word: u32) {
        if at < self.out.len() {
            self.out[at] = word;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::{Burst, Error, Output::*};

    /// What the expander hands the output shift register.
    fn decode(stream: &[u32]) -> Vec<u32> {
        let (mut words, mut i) = (vec![], 0);
        while i < stream.len() {
            let (op, n) = (stream[i] >> 12, (stream[i] & 0xfff) as usize);
            i += 1;
            match op {
                0 => words.extend_from_slice(&stream[i..i + n]),
                1 => words.extend(std::iter::repeat_n(stream[i], n)),
                _ => panic!("unexpected opcode {op}"),
            }
            i += if op == 0 { n } else { 1 };
        }
        words
    }

    #[test]
    fn long_hstx_gaps_cost_almost_nothing() {
        let events = [
            (0, Hstx { subcycle: 1, pins: 1 }),
            (100_000, Hstx { subcycle: 1, pins: 0 }),
        ];
        let (mut pio, mut hstx) = ([0; 2], [0; 64]);
        let burst = Burst::compile_at(&events, 150, 150, &mut pio, &mut hstx).unwrap();
        assert!(burst.hstx.len() < 48, "{} words", burst.hstx.len());
        let words = decode(burst.hstx);
        assert_eq!(words.len(), 4 + (100_000 * 2 + 1) / 4 + 2);
        assert_eq!(words[4], 0x01010100);
        assert_eq!(words[5..5 + 49_999], vec![0x01010101; 49_999][..]);
        assert_eq!(words[50_004..], [0x00000001, 0]);
    }

    #[test]
    fn unrouted_lines_hold_still() {
        // GPIO0 routed, GPIO1 not; HSTX lane for GPIO13 routed, GPIO14 not.
        let routed = 1 << 0 | 1 << 13;
        let events = [(0, Pio0(0b11 | 1 << 13 | 1 << 14)), (10, Pio0(0))];
        let (mut pio, mut hstx) = ([0; 8], [0; 64]);
        let burst = Burst::compile_routed(&events, routed, 150, 150, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words[0], 0b01, "GPIO1 must not be driven");
        let lanes =
            decode(burst.hstx).iter().fold(0, |all, word| all | word.to_le_bytes().iter().fold(0, |a, b| a | b));
        assert_eq!(lanes & !0b11, 0, "only the marker lane and GPIO13's lane carry data");
        assert_eq!(super::touched(&events), 0b11 | 1 << 13 | 1 << 14);
    }

    #[test]
    fn pio_holds_for_exact_cycle_counts() {
        let events = [(1, Pio0(1)), (2, Pio0(1)), (8, Pio0(0))];
        let mut pio = [0; 4];
        let mut hstx = [0; 16];
        let burst = Burst::compile_at(&events, 501, 1002, &mut pio, &mut hstx).unwrap();
        assert_eq!(
            decode(burst.hstx),
            &[0, 0, 0, 0, 0x01010101, 0x01010101, 0x01010101, 0x01010101, 0]
        );
        assert_eq!(burst.pio.lead_cycles, 1);
        assert_eq!(burst.pio.words, &[1, 4, 0, 0]);
    }

    #[test]
    fn repeated_final_snapshot_holds_until_its_timestamp() {
        let events = [(0, Pio0(1)), (1_000, Pio0(1))];
        let mut pio = [0; 2];
        let mut hstx = [0; 6];
        let burst = Burst::compile_at(&events, 150, 150, &mut pio, &mut hstx).unwrap();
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
        let burst = Burst::compile_at(&EVENTS, 501, 1002, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words, &[(1 << 11) | (1 << 20), 0]);
        assert_eq!(&decode(burst.hstx)[8..], &[0x02020202, 0x80808080, 0, 0]);
    }

    #[test]
    fn compiles_hundreds_of_blocks_without_expanding_holds() {
        const N: usize = 600;
        let events: [_; N] = core::array::from_fn(|i| ((i as u32) * 3, Pio0(1 + (i as u32 % 2))));
        let mut pio = [0; 2 * N];
        let mut hstx = [0; 6];
        let burst = Burst::compile_at(&events, 150, 150, &mut pio, &mut hstx).unwrap();
        for (i, block) in burst.pio.words.chunks_exact(2).enumerate() {
            assert_eq!(block, &[1 + (i as u32 % 2), 0]);
        }

        let burst = Burst::compile_at(&[(u32::MAX, Pio0(7))], 150, 150, &mut pio, &mut hstx).unwrap();
        assert_eq!(burst.pio.words, &[0, u32::MAX - 3, 7, 0]);
    }

    #[test]
    fn packs_ddr_edges_across_fifo_refills_and_holds_the_last_level() {
        let events = [(0, Hstx { subcycle: 1, pins: 2 }), (100, Hstx { subcycle: 2, pins: 4 })];
        let mut words = [u32::MAX; 32];
        let mut pio = [0; 2];
        let burst = Burst::compile_at(&events, 501, 1002, &mut pio, &mut words).unwrap();
        let hstx = decode(burst.hstx);
        assert_eq!(hstx[8], 0x02020200);
        assert_eq!(hstx[9..108], [0x02020202; 99]);
        assert_eq!(hstx[108..], [0x04040202, 0x04040404]);
        assert_eq!(burst.pio.words, &[0, 0]);
    }

    #[test]
    fn mixed_sequence_places_cycle_zero_after_the_marker() {
        let events = [(1, Pio0(1 << 24)), (0, Hstx { subcycle: 1, pins: 2 })];
        for ratio in [1, 2] {
            let mut storage = [u32::MAX; 16];
            let mut pio = [0; 2];
            let burst = Burst::compile_at(&events, 150, 150 * ratio, &mut pio, &mut storage).unwrap();
            let phase_words = (2 * ratio) as usize;
            assert_eq!(burst.pio.lead_cycles, 1);
            assert_eq!(burst.hstx.len(), super::hstx_capacity(&events, 2 * ratio, 16));
            let hstx = decode(burst.hstx);
            assert!(hstx[..phase_words].iter().all(|&word| word == 0));
            assert!(hstx[phase_words..2 * phase_words].iter().all(|&word| word == 0x01010101));
            assert_eq!(&hstx[2 * phase_words..], &[0x02020200, 0x02020202]);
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
            let mut hstx = [0; 16];
            let burst = Burst::compile_at(events, 501, 1002, &mut pio, &mut hstx).unwrap();
            let hstx = decode(burst.hstx);
            assert_eq!(
                &hstx[..8],
                &[0, 0, 0, 0, 0x01010101, 0x01010101, 0x01010101, 0x01010101]
            );
            assert_eq!(&hstx[8..], expected);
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
            let result = Burst::compile_at(events, 150, 150, &mut [0; 8], &mut [0; 8]).err();
            assert_eq!(result, Some(expected));
        }
        assert_eq!(
            Burst::compile_at(&[(0, Pio0(1))], 1, 1, &mut [], &mut []).err(),
            Some(Error::BufferFull)
        );
    }
}
