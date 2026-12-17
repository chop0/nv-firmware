//! Timed output sequences: write one with [`sequence!`](crate::sequence), compile it for a
//! [`Routing`](crate::drivers::baseboard::signals::Routing), then load and play it.
//!
//! ```ignore
//! const EVENTS: &[Event] = &sequence![
//!     0   => +ttl::OUT[0];
//!     25  => +ttl::OUT[1];
//!     50  => -ttl::OUT[0];
//!     75  => -ttl::OUT[1], +pulsar::EN[0];
//!     100 => -pulsar::EN[0];
//! ];
//! ```
//! Times are system-clock cycles from the start. `+` drives a signal high from then on, `-` low; everything else
//! keeps its level.
pub mod compile;
pub mod playback;

pub use compile::{Event, Output, hstx_capacity};
pub use playback::{Loaded, Playback};

#[macro_export]
macro_rules! sequence {
    ($($cycle:expr => $($op:tt $signal:expr),+);* $(;)?) => {
        $crate::sequencing::build([$((
            $cycle,
            0 $(| $crate::sequence!(@high $op $signal))+,
            0 $(| $crate::sequence!(@low $op $signal))+,
        )),*])
    };
    (@high + $signal:expr) => { $signal.bit() };
    (@high - $signal:expr) => { 0 };
    (@low + $signal:expr) => { 0 };
    (@low - $signal:expr) => { $signal.bit() };
}

/// Turns (cycle, set high, set low) steps into the full-state events playback takes. Used by [`sequence!`].
pub const fn build<const N: usize>(steps: [(u32, u32, u32); N]) -> [Event; N] {
    let mut events = [(0, Output::Pio0(0)); N];
    let mut state = 0;
    let mut i = 0;
    while i < N {
        let (cycle, high, low) = steps[i];
        state = (state | high) & !low;
        events[i] = (cycle, Output::Pio0(state));
        i += 1;
    }
    events
}

// `+` and `-` accumulate: after (+1, +2), (-1) only bit 1 is left.
const _: () = {
    let events = build([(0, 0b01, 0), (5, 0b10, 0), (9, 0, 0b01)]);
    assert!(matches!(events[1], (5, Output::Pio0(0b11))) && matches!(events[2], (9, Output::Pio0(0b10))));
};
