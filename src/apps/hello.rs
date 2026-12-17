//! Overclock, then play a two-line pulse train until a key is pressed.
//!
//! Routing demo: TTL out 0 and 1 (BNC J1, J2) go to playback, TTL out 3 (J4) stays a plain GPIO that we hold
//! high as a "running" gate. Put `+ttl::OUT[2]` into the sequence and compiling warns over RTT and leaves J3 alone.
use crate::{
    board::{Board, CLOCK_PROFILE_OVERCLOCKED, ClockProfile},
    drivers::{
        baseboard::signals::{Routing, ttl},
    },
    sequence,
    sequencing::{Event, hstx_capacity},
    error::Result,
};
use crate::drivers::baseboard::signals::Edge;

const PROFILE: &ClockProfile = &CLOCK_PROFILE_OVERCLOCKED;

const EVENTS: &[Event] = &sequence![
    0  => +ttl::OUT[0];
    25 => +ttl::OUT[1];
    50 => -ttl::OUT[0];
    75 => -ttl::OUT[1];
];

const PIO_WORDS: usize = 2 * (EVENTS.len() + 1);
const HSTX_WORDS: usize = hstx_capacity(EVENTS, PROFILE.ddr_slots(), 16 * 1024);

pub async fn run(board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    board.console.write_str("Playing; press any key to stop\r\n").await;

    let Board { console, baseboard, mcu, .. } = board;
    let [out0, out1, _, gate] = &mut baseboard.signals.ttl.out;

    // Lend J1 and J2 to playback. Until `routing` drops they can't be touched any other way.
    let routing = Routing::new().with(out0).with(out1);

    let trigger = &mut baseboard.signals.ttl.input[0];

    let (mut pio_words, mut hstx_words) = ([0; PIO_WORDS], [0; HSTX_WORDS]);
    let burst = routing
        .compile(EVENTS, &mcu.system_clock, &mcu.hstx_clock, &mut pio_words, &mut hstx_words)
        .map_err(|error| crate::anyhow!("sequence rejected: {error:?}"))?;

    loop {
        let loaded = baseboard.playback.load(&routing, &burst, &mut mcu.resets);

        trigger.wait(Edge::Rising).await;
        loaded.play().await;

        if console.try_read(&mut [0]).await > 0 {
            gate.set_low();
            return Ok(()); // `routing` drops here: J1 and J2 go back to plain GPIOs
        }
    }
}
