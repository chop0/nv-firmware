//! aom turn-on delay: cycles from the ttl edge (bnc out 0) to 90% light on the detector (bnc in 0)
use crate::{
    board::{Board, CLOCK_PROFILE_OVERCLOCKED, ClockProfile, alarm::delay_us},
    burst,
    drivers::baseboard::{
        Baseboard,
        signals::{Input, Line},
    },
    error::Result,
    routing,
};
use rtt_target::rprintln;

const PROFILE: &ClockProfile = &CLOCK_PROFILE_OVERCLOCKED;

const ON_FRACTION: f32 = 0.9;
const SIGMAS: f32 = 3.0;
const BINS: usize = 256;
const MAX_PULSES: u32 = 1 << 20;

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

    console.write_str("timing the aom...\r\n").await;
    let cycles = aom_delay(baseboard, aom, spad).await?;
    let ns = cycles as u64 * 1_000_000_000 / PROFILE.system_clock.to_Hz() as u64;
    console.print(format_args!("aom on after {cycles} cycles ({ns} ns)\r\n")).await;
    Ok(())
}

/// counts per cycle, and the number of 10 ms bins used. stops at 40k counts or `max_bins`
pub async fn count_rate(baseboard: &mut Baseboard, spad: &Input, max_bins: u32) -> Result<(f32, u32)> {
    let bin = PROFILE.micros_to_cycles(10_000) & !1;
    let (mut counts, mut used) = (0u64, 0u32);
    while counts < 40_000 && used < max_bins {
        let bins: [u32; 10] = baseboard.count_now(spad.every(bin)).await?;
        counts += bins.iter().map(|&c| c as u64).sum::<u64>();
        used += 10;
    }
    Ok((counts as f32 / (used as f32 * bin as f32), used))
}

/// (dark, lit) in counts per cycle
pub async fn dark_and_lit(baseboard: &mut Baseboard, aom: &mut Line, spad: &Input) -> Result<(f32, f32)> {
    aom.set_high();
    delay_us(100).await;
    let (lit, used) = count_rate(baseboard, spad, 200).await?;
    aom.set_low();
    delay_us(100).await;
    let (dark, _) = count_rate(baseboard, spad, used).await?;
    Ok((dark, lit))
}

struct Crossing {
    bins: f32,       // from the start, to bin centres
    confident: bool, // SIGMAS sure, to within 1.5 bins
}

/// where the summed bins first reach `level`
fn find_crossing(sums: &[u32; BINS], level: f32) -> Option<Crossing> {
    // 3-bin average
    let avg = |i: usize| (sums[i - 1] + sums[i] + sums[i + 1]) as f32 / 3.0;
    let first = (1..BINS - 2).find(|&i| avg(i) >= level)?;
    if first == 1 {
        return Some(Crossing {
            bins: 0.0,
            confident: true,
        }); // already on
    }

    // poisson: variance of a 3-bin average near `level`
    let var = level / 3.0;
    let clear = |gap: f32| gap > 0.0 && gap * gap > SIGMAS * SIGMAS * var;
    let confident = (first < 3 || clear(level - avg(first - 2))) && clear(avg(first + 1) - level);

    let (below, above) = (avg(first - 1), avg(first));
    let frac = (level - below) / (above - below);
    Some(Crossing {
        bins: (first - 1) as f32 + frac + 0.5,
        confident,
    })
}

/// cycles from the aom's ttl edge to ON_FRACTION of steady-state light
pub async fn aom_delay(baseboard: &mut Baseboard, aom: &mut Line, spad: &Input) -> Result<u32> {
    let hz = PROFILE.system_clock.to_Hz() as f32;

    let (dark, lit) = dark_and_lit(baseboard, aom, spad).await?;
    rprintln!("aom: dark {} cps, steady {} cps", (dark * hz) as u32, (lit * hz) as u32);
    if lit < 2.0 * dark || lit * hz < 1000.0 {
        crate::bail!("aom: no light to time");
    }
    let on_rate = dark + ON_FRACTION * (lit - dark);

    let mut bin = 16u32; // shortest the counter's dma keeps up with
    while bin <= 256 {
        let burst = burst![PROFILE, words: 64;
            0 => +aom, count spad.every(bin);
            bin * BINS as u32 => -aom;
        ]?;
        let routing = routing![aom];

        let mut sums = [0u32; BINS];
        let (mut pulses, mut round) = (0u32, 256u32);
        let crossing = loop {
            for _ in 0..round {
                let bins: [u32; BINS] = baseboard.count(&routing, &burst).await?;
                sums.iter_mut().zip(bins).for_each(|(s, c)| *s += c);
            }
            pulses += round;
            round = pulses; // doubles the total

            let level = on_rate * bin as f32 * pulses as f32;
            match find_crossing(&sums, level) {
                None => break None, // not on within the pulse, widen
                Some(c) if c.confident || pulses >= MAX_PULSES => break Some(c),
                Some(_) => {}
            }
        };

        if let Some(c) = crossing {
            if !c.confident {
                rprintln!("aom: not {}σ sure after {} pulses", SIGMAS, pulses);
            }
            let cycles = c.bins * bin as f32;
            let ns = 1e9 / hz;
            rprintln!(
                "aom: on after {} ns (±{} ns), {} pulses",
                (cycles * ns) as u32,
                (1.5 * bin as f32 * ns) as u32,
                pulses
            );
            return Ok((cycles + 0.5) as u32);
        }
        bin *= 2;
    }
    crate::bail!("aom: never reached the on level within {} cycles", 256 * BINS)
}
