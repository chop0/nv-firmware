//! counts for 100 ms with the aom off, then on. aom on bnc out 0, detector on bnc in 0
use crate::{
    board::{Board, CLOCK_PROFILE_OVERCLOCKED, ClockProfile, alarm::delay_us},
    error::Result,
};

const PROFILE: &ClockProfile = &CLOCK_PROFILE_OVERCLOCKED;
const BIN: u32 = PROFILE.micros_to_cycles(10_000) & !1; // 10 ms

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

    let dark: [u32; 10] = baseboard.count_now(spad.every(BIN)).await?;
    aom.set_high();
    delay_us(100).await;
    let lit: [u32; 10] = baseboard.count_now(spad.every(BIN)).await?;
    aom.set_low();

    let (dark, lit): (u32, u32) = (dark.iter().sum(), lit.iter().sum());
    console.print(format_args!("baseline: {dark} counts ({} cps)\r\n", dark * 10)).await;
    console.print(format_args!("on:       {lit} counts ({} cps)\r\n", lit * 10)).await;
    Ok(())
}
