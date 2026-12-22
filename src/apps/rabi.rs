//! rabi scan on mw i1, prints t_pi. aom on bnc out 0, detector on bnc in 0
use super::calibrate::aom_delay;
use crate::{
    board::{Board, CLOCK_PROFILE_OVERCLOCKED, ClockProfile},
    burst,
    drivers::baseboard::{
        Baseboard,
        signals::{Input, Line},
    },
    error::Result,
    routing,
};

const PROFILE: &ClockProfile = &CLOCK_PROFILE_OVERCLOCKED;

const MAX_TAU: u32 = PROFILE.micros_to_cycles(1); // 2 to 8x the expected t_pi
const POINTS: usize = 32;
const READOUT: u32 = 150; // cycles, 300 ns
const POLARISE: u32 = PROFILE.micros_to_cycles(3);
const MAX_ROUNDS: u32 = 1 << 22;

pub async fn run(board: &mut Board) -> Result<()> {
    board.set_clock_profile(PROFILE).await;
    let Board {
        console,
        baseboard,
        signals,
        ..
    } = board;
    let aom = &mut signals.baseboard.ttl_bnc_out[0];
    let spad = &signals.baseboard.ttl_bnc_in[0];
    let mw = &mut signals.mw.i_en[0];

    console.write_str("timing the aom...\r\n").await;
    let delay = aom_delay(baseboard, aom, spad).await?;
    console.write_str("rabi scan...\r\n").await;
    // mw level and frequency: whatever is already set
    let t_pi = pi_time(baseboard, aom, mw, spad, delay, MAX_TAU).await?;
    let ns = t_pi * 1e9 / PROFILE.system_clock.to_Hz() as f32;
    console.print(format_args!("t_pi = {t_pi:.1} cycles ({ns:.1} ns)\r\n")).await;
    Ok(())
}

/// coarse scan to `max_tau then a fine one to 2 t_pi
async fn pi_time(
    baseboard: &mut Baseboard,
    aom: &mut Line,
    mw: &mut Line,
    spad: &Input,
    aom_delay: u32,
    max_tau: u32,
) -> Result<f32> {
    let rough = scan(baseboard, aom, mw, spad, aom_delay, max_tau as f32, 0.2).await?;
    scan(baseboard, aom, mw, spad, aom_delay, 2.0 * rough, 0.04).await
}

/// t_pi in steps and (shot noise / amplitude)^2, from the two half-contrast crossings.
/// no fit: decay within the first period reads a few % long
fn find_pi_time(sums: &[u32; POINTS]) -> Option<(f32, f32)> {
    let y = |i: usize| sums[i] as f32;
    let (bright, dark) = (y(0), *sums.iter().min()? as f32);
    let half = (bright + dark) / 2.0;
    let amp = (bright - dark) / 2.0;
    if amp <= 0.0 {
        return None;
    }

    let down = (1..POINTS).find(|&i| y(i) < half)?; // t_pi / 2
    let up = (down + 1..POINTS).find(|&i| y(i) >= half)?; // 3 t_pi / 2
    let cross = |i: usize| (i - 1) as f32 + (half - y(i - 1)) / (y(i) - y(i - 1));

    Some((cross(up) - cross(down), half / (amp * amp)))
}

async fn scan(
    baseboard: &mut Baseboard,
    aom: &mut Line,
    mw: &mut Line,
    spad: &Input,
    aom_delay: u32,
    max_tau: f32,
    noise: f32,
) -> Result<f32> {
    let slots = PROFILE.ddr_slots() as f32; // tau esolution is 1 / slots cycle
    let step = max_tau / POINTS as f32;

    let mut sums = [0u32; POINTS];
    let mut rounds = 0u32;
    while rounds < MAX_ROUNDS {
        for (i, sum) in sums.iter_mut().enumerate() {
            let tau_slots = (i as f32 * step * slots + 0.5) as u32;
            let tau = tau_slots as f32 / slots;
            // the aom is a PIO line: it can only change on a whole cycle, so round the gap after the pulse up to one
            let to_whole_cycle = (tau_slots.wrapping_neg() % slots as u32) as f32 / slots;
            let burst = burst![PROFILE, words: 64;
                0 => +mw;
                tau => -mw;
                4.0 + to_whole_cycle => +aom;
                aom_delay => count spad.every(READOUT);
                POLARISE => -aom;
            ]?;
            let [counts]: [u32; 1] = baseboard.count(&routing![aom, mw], &burst).await?;
            *sum += counts;
        }
        rounds += 1;

        if rounds >= 64 && rounds.is_power_of_two() {
            if let Some((t_pi, noise_sq)) = find_pi_time(&sums) {
                if noise_sq < noise * noise {
                    crate::log!("rabi: t_pi {} cycles, {} shots per point", (t_pi * step) as u32, rounds);
                    return Ok(t_pi * step);
                }
            }
        }
    }
    crate::bail!("rabi: no clear oscillation within {} cycles", max_tau as u32)
}
