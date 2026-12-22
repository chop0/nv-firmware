//! MW I/Q module: level accuracy on a multimeter, switching on a scope. Terminate the output under test in 50 ohm.
use crate::{
    board::{Board, CLOCK_PROFILE_OVERCLOCKED, ClockProfile},
    burst,
    drivers::{
        baseboard::signals::Line,
        mw::{Iq, Preset, signals::MwSignals},
    },
    error::Result,
    routing,
    tester::{Tester, repeat_until},
};

const PROFILE: &ClockProfile = &CLOCK_PROFILE_OVERCLOCKED;

/// The levels the tests set (the capabilities sheet's example).
const LEVELS_MV: [(Preset, i32); 2] = [(Preset::A, -300), (Preset::B, 200)];
/// How far a measured level may be from the one set, uncalibrated: 1% on the 5 V rail or the bias divider is 5 mV
/// each, before the op-amps' offsets. Tighten once levels are calibrated.
const LEVEL_TOLERANCE_MV: i32 = 30;

const OUTPUTS: [(usize, Iq); 6] = [(0, Iq::I), (0, Iq::Q), (1, Iq::I), (1, Iq::Q), (2, Iq::I), (2, Iq::Q)];

/// I/Q voltage setting accuracy: each output at 0 V, level A and level B.
pub async fn levels(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct("Fit the MW module. Move a 50 ohm load and a multimeter to each output's SMA as it is asked for").await;
    let Board { mw, signals, .. } = board;
    for (pair, iq) in OUTPUTS {
        for (preset, mv) in LEVELS_MV {
            mw.set_level(&signals.mw, pair, iq, preset, mv).await?;
        }
        let (en, dir) = lines(&mut signals.mw, pair, iq);
        t.measure(format_args!("{iq:?}{pair} off, mV into 50 ohm"), 0, LEVEL_TOLERANCE_MV).await;
        for (preset, mv) in LEVELS_MV {
            dir.set(preset == Preset::B);
            en.set_high();
            let caption = format_args!("{iq:?}{pair} level {preset:?}, mV into 50 ohm");
            t.measure(caption, mv, LEVEL_TOLERANCE_MV).await;
            en.set_low();
        }
    }
    Ok(())
}

/// I/Q swapping and enable/disable speed: each output stepping 0 V, A, B, A, 0 V.
pub async fn switching(t: &mut Tester, board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    let Board {
        baseboard, mw, signals, ..
    } = board;
    t.instruct("Fit the MW module. Move a scope with a 50 ohm input to each output's SMA as it is asked for").await;
    for (pair, iq) in OUTPUTS {
        for (preset, mv) in LEVELS_MV {
            mw.set_level(&signals.mw, pair, iq, preset, mv).await?;
        }
        let (en, dir) = lines(&mut signals.mw, pair, iq);
        let burst = burst![PROFILE, words: 64;
            0  => +en;
            25 => +dir;
            25 => -dir;
            25 => -en;
        ]?;
        let routing = routing![en, dir];
        let question = format_args!("{iq:?}{pair} steps 0 V, A, B, A, 0 V every 50 ns, each settled within 5 ns");
        repeat_until(t.confirm(question), async || baseboard.play(&routing, &burst).await).await?;
    }
    Ok(())
}

/// One output's (EN, DIR).
fn lines(signals: &mut MwSignals, pair: usize, iq: Iq) -> (&mut Line, &mut Line) {
    match iq {
        Iq::I => (&mut signals.i_en[pair], &mut signals.i_dir[pair]),
        Iq::Q => (&mut signals.q_en[pair], &mut signals.q_dir[pair]),
    }
}
