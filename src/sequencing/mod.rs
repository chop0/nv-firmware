//! Timed bursts: write one with [`burst!`](crate::burst), then play it.
//!
//! ```ignore
//! let burst = burst![PROFILE, words: 64;
//!     0    => +aom, count spad_in.every(16);  // AOM on; count spad_in from here, in 16-cycle bins
//!     25   => +mw::I_EN.0;
//!     1.25 => -mw::I_EN.0;                    // HSTX signals only, in steps of 1 / ddr_slots cycle
//!     tau  => -aom;
//! ]?;
//! baseboard.play(&routing![aom], &burst).await?;                         // just play it
//! let bins: [u32; 256] = baseboard.count(&routing![aom], &burst).await?; // play it and get the counts
//! ```
//! Each delay is in system-clock cycles after the step before; 0 means "at the same time". `+` drives a signal
//! (or line) high from then on, `-` low; everything else keeps its level. `count input.every(n)` starts counting
//! rising edges on `input` at that step, in bins of `n` cycles; as many bins as the array you ask
//! [`count`](crate::drivers::baseboard::Baseboard::count) for. One `count` per burst, on a whole cycle.
//!
//! A change off a whole cycle may only touch HSTX signals (GPIO12 to 19), and every delay must be a whole number
//! of HSTX steps for the profile (½ cycle at the base clock, ¼ overclocked).
//!
//! A [`Calibration`] (optional, after the profile) moves each signal's changes later by its offset, to line up
//! delays outside the board. For an input it moves the `count` step, to allow for the detector's delay. Negative
//! offsets move everything else later instead.
//!
//! In a const (`const BURST: Burst = burst![PROFILE; ...];`, no `words:`) the burst is sized exactly and
//! everything is checked when the firmware builds. At run time a bad delay panics and a burst that can't play is
//! an `Err`.
pub mod compile;
pub mod counter;
pub mod playback;

use crate::drivers::baseboard::signals::{Kind, Signal};
use compile::COUNT_GPIO;
pub use compile::{Burst, Count, Event, Output, hstx_capacity};
pub use counter::{Armed, Counter};
pub use playback::{Loaded, Playback};

/// Compiles steps into a burst that owns its words; see the [module docs](crate::sequencing).
/// - `burst![PROFILE, CALIBRATION; steps]` in a const: sized exactly, errors are build errors.
/// - `burst![PROFILE, CALIBRATION, words: 64; steps]?` at run time, with run-time lines and delays: 64 words of
///   capacity (PIO and HSTX together), `BufferFull` if it's short.
///
/// The calibration is optional in both.
#[macro_export]
macro_rules! burst {
    ($profile:expr, words: $words:expr; $($steps:tt)*) => {
        $crate::burst!($profile, $crate::sequencing::Calibration::new(), words: $words; $($steps)*)
    };
    ($profile:expr, $calibration:expr, words: $words:expr; $($steps:tt)*) => {{
        let sequence = $crate::burst!(@sequence $profile, $calibration; $($steps)*);
        $crate::sequencing::compile::Words::<{ $words }>::compile(
            sequence.events(),
            sequence.count(),
            $profile.system_clock.to_Hz(),
            $profile.hstx_hz(),
        )
    }};
    ($profile:expr; $($steps:tt)*) => {
        $crate::burst!($profile, $crate::sequencing::Calibration::new(); $($steps)*)
    };
    ($profile:expr, $calibration:expr; $($steps:tt)*) => {{
        use $crate::sequencing::compile;
        const EVENTS: &[compile::Event] = $crate::burst!(@sequence $profile, $calibration; $($steps)*).events();
        const COUNT: Option<compile::Count> = $crate::burst!(@sequence $profile, $calibration; $($steps)*).count();
        const SYS_HZ: u32 = $profile.system_clock.to_Hz();
        const HSTX_HZ: u32 = $profile.hstx_hz();
        const WORDS: compile::Words<{ compile::words_needed(EVENTS, SYS_HZ, HSTX_HZ) }> =
            match compile::Words::compile(EVENTS, COUNT, SYS_HZ, HSTX_HZ) {
                Ok(words) => words,
                Err(error) => error.reject(),
            };
        WORDS.burst()
    }};
    (@sequence $profile:expr, $calibration:expr;
     $($delay:expr => $op0:tt $what0:expr $(, $op:tt $what:expr)*);* $(;)?) => {
        $crate::sequencing::build(
            $profile.ddr_slots(),
            &$calibration,
            [$(
                (($delay) as f64, $crate::burst!(@op $op0 $what0))
                $(, (f64::NAN, $crate::burst!(@op $op $what)))*
            ),*],
        )
    };
    (@op + $signal:expr) => { $crate::sequencing::Op::High($signal.gpio()) };
    (@op - $signal:expr) => { $crate::sequencing::Op::Low($signal.gpio()) };
    (@op count $count:expr) => { $crate::sequencing::Op::Count($count) };
}

/// One thing a step does.
#[derive(Clone, Copy)]
pub enum Op {
    High(u8),
    Low(u8),
    Count(Count),
}

/// What [`burst!`](crate::burst) builds from its steps, before compiling.
pub struct Sequence<const M: usize> {
    events: [[Event; 2]; M],
    count: Option<Count>,
}

impl<const M: usize> Sequence<M> {
    pub const fn events(&self) -> &[Event] {
        self.events.as_flattened()
    }

    pub const fn count(&self) -> Option<Count> {
        self.count
    }
}

/// Per-signal timing offsets for [`burst!`](crate::burst), in system-clock cycles.
pub struct Calibration {
    cycles: [f64; 32],
}

impl Calibration {
    pub const fn new() -> Self {
        Self { cycles: [0.0; 32] }
    }

    /// Moves `signal`'s changes `by` cycles later: an `i32` for PIO signals, an `f64` for HSTX ones. For an input,
    /// moves the step that counts it.
    pub const fn offset<K: Kind>(mut self, signal: Signal<K>, by: K::Offset) -> Self {
        // Safety: `Kind` is sealed, and `K::HSTX` says which of its two `Offset` types `by` is.
        self.cycles[signal.gpio() as usize] = if K::HSTX {
            unsafe { *(&raw const by).cast::<f64>() }
        } else {
            (unsafe { *(&raw const by).cast::<i32>() }) as f64
        };
        self
    }
}

const HSTX_PINS: u32 = 0xff << 12;

/// Turns steps into playback events. Used by [`burst!`](crate::burst); its asserts are build errors in a const.
/// `ops` holds one (delay, op) per `+`/`-`/`count`; a NaN delay means "same step as the one before". `slots` is
/// [`ClockProfile::ddr_slots`](crate::board::ClockProfile). Each op yields two events (the GPIO state at its whole
/// cycle for PIO, and the HSTX lanes at its subcycle); ops landing at the same time yield repeats. A count is a
/// rise on the count trigger pin, timed by its input's calibration.
pub const fn build<const M: usize>(slots: u32, calibration: &Calibration, ops: [(f64, Op); M]) -> Sequence<M> {
    let step = slots as u64;
    // Offsets in HSTX steps, all moved up so none is negative.
    let (mut offset, mut least, mut g) = ([0i64; 32], 0, 0);
    while g < 32 {
        let steps = calibration.cycles[g] * slots as f64;
        assert!(
            steps == (steps as i64) as f64,
            "calibration: offset isn't a whole number of HSTX steps"
        );
        offset[g] = steps as i64;
        if offset[g] < least {
            least = offset[g];
        }
        g += 1;
    }
    // When each op lands, in HSTX steps, and the pin it moves.
    let (mut times, mut pins, mut order, mut count) = ([0u64; M], [0u8; M], [0usize; M], None);
    let (mut now, mut i) = (0u64, 0);
    while i < M {
        let (delay, op) = ops[i];
        if !delay.is_nan() {
            let delay = delay * slots as f64;
            assert!(
                delay >= 0.0 && delay == (delay as u64) as f64,
                "burst!: delay isn't a whole number of HSTX steps"
            );
            now += delay as u64;
        }
        let calibrated = match op {
            Op::High(gpio) | Op::Low(gpio) => {
                assert!(gpio < 28, "burst!: only GPIO0 to 27 can be driven");
                pins[i] = gpio;
                gpio
            }
            Op::Count(what) => {
                assert!(count.is_none(), "burst!: only one count per burst");
                count = Some(what);
                pins[i] = COUNT_GPIO;
                what.input
            }
        };
        times[i] = (now as i64 + offset[calibrated as usize] - least) as u64;
        assert!(
            times[i] % step == 0 || HSTX_PINS & 1 << pins[i] != 0,
            "burst!: only HSTX signals (GPIO12 to 19) can change off a whole cycle, and counts start on one"
        );
        // Insertion sort by time; ops at the same time keep their written order.
        let mut j = i;
        while j > 0 && times[order[j - 1]] > times[i] {
            order[j] = order[j - 1];
            j -= 1;
        }
        order[j] = i;
        i += 1;
    }
    let mut events = [[(0, Output::Pio0(0)); 2]; M];
    let (mut state, mut last, mut i) = (0u32, (0, Output::Pio0(0)), 0);
    while i < M {
        let bit = 1 << pins[order[i]];
        state = if matches!(ops[order[i]].1, Op::Low(_)) {
            state & !bit
        } else {
            state | bit
        };
        let time = times[order[i]];
        events[i] = if i + 1 < M && times[order[i + 1]] == time {
            [last, last] // the last op at this time writes the state
        } else {
            assert!(time / step <= u32::MAX as u64, "burst!: longer than 2^32 cycles");
            let (cycle, subcycle) = ((time / step) as u32, (time % step) as u8);
            last = (cycle, Output::Pio0(state & !HSTX_PINS));
            let pins = (state >> 12) as u8;
            [last, (cycle, Output::Hstx { subcycle, pins })]
        };
        i += 1;
    }
    Sequence { events, count }
}

// Delays add up, + and - accumulate, HSTX signals land on their subcycle, offsets reorder changes, and a count
// raises the trigger pin when its input's calibration says.
const _: () = {
    use crate::drivers::baseboard::signals::TTL_BNC_IN;
    use Op::{High, Low};
    let none = Calibration::new();
    let e = build(4, &none, [(0.0, High(0)), (1.25, High(12)), (0.75, Low(0))]).events;
    assert!(matches!(e[1][1], (1, Output::Hstx { subcycle: 1, pins: 1 })));
    assert!(matches!(
        e[2],
        [(2, Output::Pio0(0)), (2, Output::Hstx { subcycle: 0, pins: 1 })]
    ));
    // GPIO12 a cycle late: its rise now comes after GPIO0's fall at cycle 2.
    let late = Calibration::new().offset(Signal::hstx(12, ""), 1.0);
    let e = build(4, &late, [(0.0, High(0)), (1.25, High(12)), (0.75, Low(0))]).events;
    assert!(matches!(
        e[1],
        [(2, Output::Pio0(0)), (2, Output::Hstx { subcycle: 0, pins: 0 })]
    ));
    assert!(matches!(e[2][1], (2, Output::Hstx { subcycle: 1, pins: 1 })));
    // Counting TTL_IN0 from GPIO0's rise, but its detector is 5 cycles slow: the trigger (GPIO2) rises at cycle 5.
    let slow = Calibration::new().offset(TTL_BNC_IN[0], 5);
    let ops = [
        (0.0, High(0)),
        (f64::NAN, Op::Count(TTL_BNC_IN[0].every(16))),
        (9.0, Low(0)),
    ];
    let s = build(4, &slow, ops);
    assert!(matches!(
        s.count,
        Some(Count {
            input: 28,
            bin_cycles: 16
        })
    ));
    assert!(matches!(s.events[1][0], (5, Output::Pio0(0b101))));
    assert!(matches!(s.events[2][0], (9, Output::Pio0(0b100))));
};
