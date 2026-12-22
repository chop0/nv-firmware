//! Baseboard: USB-PD and USB, then the timed outputs on a scope.
use crate::{
    board::{Board, CLOCK_PROFILE_OVERCLOCKED, ClockProfile, Signals, alarm::delay_ms},
    drivers::{
        FixedPdo,
        baseboard::{Baseboard, signals::Routing},
    },
    error::{Context, Result},
    routing,
    sequencing::{
        Burst, Event, Output,
        compile::{Words, words_needed},
    },
    tester::{Tester, repeat_until},
};

const PROFILE: &ClockProfile = &CLOCK_PROFILE_OVERCLOCKED; // 2 ns per cycle
const SYS_HZ: u32 = PROFILE.system_clock.to_Hz();
const HSTX_HZ: u32 = PROFILE.hstx_hz();

/// The XY8-`$n` burst, compiled into the firmware image (25 KB for XY8-128).
macro_rules! xy8 {
    ($n:expr) => {{
        const EVENTS: [Event; 2 * (8 * $n + 2)] = xy8_events();
        static WORDS: Words<{ words_needed(&EVENTS, SYS_HZ, HSTX_HZ) }> =
            match Words::compile(&EVENTS, None, SYS_HZ, HSTX_HZ) {
                Ok(words) => words,
                Err(error) => error.reject(),
            };
        WORDS.burst()
    }};
}

/// How long the source gets to move USB_VBUS after a request.
const PD_SETTLE_MS: u32 = 500;

/// USB_VBUS is 5 V until the RP2350 negotiates, then 20 V.
pub async fn pd(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct("Power the baseboard from a USB-PD source that offers 20 V, with a multimeter on USB_VBUS").await;
    let baseboard = &mut board.baseboard;
    // Back to what a source gives before any negotiation.
    baseboard.husb238a.request(FixedPdo::V5).await.context("PD")?;
    delay_ms(PD_SETTLE_MS).await;
    t.check("5 V contract", baseboard.husb238a.contract_volts().await.context("PD")? == Some(5)).await;
    t.confirm("USB_VBUS probes at 5 V").await;

    t.check_ok("20 V contract", baseboard.request_20v().await).await;
    if let Some(current_ma) = baseboard.husb238a.max_current_ma(FixedPdo::V20).await.context("PD")? {
        t.info("source's limit at 20 V, mA", current_ma).await;
    }
    t.confirm("USB_VBUS probes at 20 V").await;
    Ok(())
}

/// The RP2350 appears on the host as a USB device.
pub async fn usb(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct("Connect the baseboard's USB to the host computer (you are, if you can read this)").await;
    t.check("enumerated by the host", board.console.configured().await).await;
    t.confirm("the host shows the nv-firmware drive").await;
    Ok(())
}

/// TTL BNC edges fall on the 2 ns grid.
pub async fn ttl(t: &mut Tester, board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    let Board { baseboard, signals, .. } = board;
    t.instruct("Scope with a 50 ohm input on a TTL BNC output (J1 to J4), triggered on its rising edge; expect about 2 V").await;
    let routing = Routing::new().with_all(&mut signals.baseboard.ttl_bnc_out);
    // Pulses of 3, 4 and 5 cycles, 10 apart.
    let question = t.confirm("each TTL BNC output shows 6, 8 and 10 ns pulses, 20 ns apart, edges on the 2 ns grid");
    scope(baseboard, &routing, [0, 3, 13, 17, 27, 32], question).await?;
    Ok(())
}

/// An LVDS pair terminated in 100 ohm at the receiver rises in about 1.7 ns (about 35 ns unterminated).
pub async fn lvds(t: &mut Tester, board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    let Board { baseboard, signals, .. } = board;
    t.instruct("Differential probe across an MW or PULSAR LVDS pair, at its 100 ohm termination").await;
    let routing = module_lines(signals);
    let question = t.confirm("a 100 ohm terminated LVDS pair shows the 25 MHz square wave rising in about 1.7 ns");
    scope(baseboard, &routing, SQUARE, question).await?;
    Ok(())
}

/// Timings between and within each Tx chip: every module line rises on the same cycle.
pub async fn skew(t: &mut Tester, board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    let Board { baseboard, signals, .. } = board;
    t.instruct("Two matched differential probes on LVDS pairs at their terminations; every pair rises together").await;
    let routing = module_lines(signals);
    for pairs in ["two pairs of one Tx chip", "pairs of different Tx chips"] {
        scope(baseboard, &routing, SQUARE, t.ask(format_args!("worst skew between {pairs}, ps"))).await?;
    }
    Ok(())
}

/// Memory size: XY8-64 and XY8-128 fit in a burst. That they compile is checked when the firmware builds; this
/// plays them on MW pair 0.
pub async fn memory(t: &mut Tester, board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    let Board { baseboard, signals, .. } = board;
    t.instruct("Nothing to connect; a scope on MW I0 and Q0 shows the pulses if you want to look").await;
    let routing = routing![signals.mw.i_en[0], signals.mw.q_en[0]];
    for (n, burst) in [(64, xy8!(64)), (128, xy8!(128))] {
        t.info(format_args!("XY8-{n} words"), burst.pio.words.len() + burst.hstx.len()).await;
        t.check_ok(format_args!("XY8-{n} plays"), baseboard.play(&routing, &burst).await).await;
    }
    Ok(())
}

/// Ten cycles high, ten low, four times.
const SQUARE: [u32; 8] = [0, 10, 20, 30, 40, 50, 60, 70];

/// Every line that leaves through an LVDS Tx chip, to either module.
fn module_lines(signals: &mut Signals) -> Routing<'_> {
    let Signals { mw, pulsar, .. } = signals;
    Routing::new().with_all(mw.all().chain(pulsar.all()))
}

/// Plays the routed lines toggling together at each of `edges` (cycles; low before the first), over and over,
/// until the operator has answered.
async fn scope<const N: usize, T>(
    baseboard: &mut Baseboard,
    routing: &Routing<'_>,
    edges: [u32; N],
    answer: impl Future<Output = T>,
) -> Result<T> {
    let mut high = false;
    let events: [Event; N] = edges.map(|cycle| {
        high = !high;
        (cycle, Output::Pio0(if high { routing.mask() } else { 0 }))
    });
    let (mut pio, mut hstx) = ([0; 64], [0; 64]);
    let burst = Burst::compile(&events, PROFILE, &mut pio, &mut hstx)?;
    repeat_until(answer, async || baseboard.play(routing, &burst).await).await
}

// XY8 timing, in cycles. The pulses end a quarter cycle off the grid, as real ones do: that costs the most memory.
const PI_PULSE: u32 = 25;
const SPACING: u32 = 500;

/// XY8 on MW pair 0 for `E / 2` pulses: half a pi on I, then pi pulses on I Q I Q Q I Q I and round again, then
/// half a pi on I.
const fn xy8_events<const E: usize>() -> [Event; E] {
    const I: u8 = 1 << 3; // HSTX lanes: MW_I0_EN is GPIO15, MW_Q0_EN GPIO14
    const Q: u8 = 1 << 2;
    const BLOCK: [u8; 8] = [I, Q, I, Q, Q, I, Q, I];
    let pulses = E / 2;
    let mut events = [(0, Output::Hstx { subcycle: 0, pins: 0 }); E];
    let mut pulse = 0;
    while pulse < pulses {
        let (pins, width) = if pulse == 0 || pulse == pulses - 1 {
            (I, PI_PULSE / 2)
        } else {
            (BLOCK[(pulse - 1) % 8], PI_PULSE)
        };
        let start = pulse as u32 * SPACING;
        events[2 * pulse] = (start, Output::Hstx { subcycle: 0, pins });
        events[2 * pulse + 1] = (start + width, Output::Hstx { subcycle: 1, pins: 0 });
        pulse += 1;
    }
    events
}
