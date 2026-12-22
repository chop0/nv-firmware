//! PULSAR: supply and current setting against its own monitors, and the calibration path against an SMU.
use crate::{
    bail,
    board::{Board, alarm::delay_ms},
    drivers::pulsar::{CHANNELS, Direction},
    error::{Context, Result},
    tester::Tester,
};

// Tolerances are from the parts' own limits, uncalibrated: tighten them once the first boards are measured.
/// Rail error allowed. Roughly constant in volts: the DAC's 2% reference error is worth 170 mV at any rail.
const SUPPLY_TOLERANCE_MV: i32 = 300;
/// Allowed error in mA out per A set. The LMH13000 alone is 5.5% at 1 A.
const CURRENT_GAIN_TOLERANCE: i32 = 100;
const CURRENT_OFFSET_TOLERANCE_MA: i32 = 30;
/// Allowed error in the 1 ohm calibration resistor, and in the ADC's reading of it at 1 A.
const ERES_TOLERANCE_MOHM: i32 = 50;

/// The sense taps take 15 ms to follow the current.
const SENSE_SETTLE_MS: u32 = 15;
const SETUP: &str = "Fit PULSAR and power the baseboard from a 20 V USB-PD source. Leave PULSAR's outputs open";
/// Calibrate with the supply at 4.5 to 5 V.
const CALIBRATE_SUPPLY_MV: u32 = 4_500;

/// LMH13000 voltage setting: each channel's rail across its range, read back by the power monitor.
pub async fn supply(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct(SETUP).await;
    // Lowest first: an unloaded rail takes seconds to come down, and milliseconds to go up.
    let targets = [4_000, 6_000, 8_000, 10_000];
    power_up(board, targets[0]).await?;
    for target in targets {
        let mut set = 0;
        for channel in 0..CHANNELS {
            set = board.pulsar.set_supply_mv(channel, target).await? as i32;
        }
        let rails = settled_rails(board, set).await?;
        for (channel, rail) in rails.iter().enumerate() {
            t.check_near(format_args!("D{channel} rail at {target} mV"), *rail, set, SUPPLY_TOLERANCE_MV).await;
        }
    }
    Ok(())
}

/// LMH13000 current setting, and the sheet's "Calibrate I_OUT/V_SET": each channel's current swept through the
/// 1 ohm calibration resistor and fitted as out = set x gain + offset (gain in mA per A). The on-board ADC stands in for SMU0.
pub async fn current(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct(SETUP).await;
    power_up(board, CALIBRATE_SUPPLY_MV).await?;
    // A rail left high by an earlier test would put its extra volts across the current sink.
    let rails = settled_rails(board, CALIBRATE_SUPPLY_MV as i32).await?;
    if let Some(high) = rails.iter().find(|&&rail| rail > CALIBRATE_SUPPLY_MV as i32 + SUPPLY_TOLERANCE_MV) {
        bail!("a rail is still at {high} mV; calibrate at {CALIBRATE_SUPPLY_MV} mV");
    }
    let Board { pulsar, signals, .. } = board;
    let lines = &mut signals.pulsar;
    pulsar.set_calibrate(lines, true).await?;
    for channel in 0..CHANNELS {
        let (mut points, mut zero) = ([(0.0, 0.0); 5], 0);
        for (step, point) in points.iter_mut().enumerate() {
            let set = pulsar.set_current_ma(lines, channel, step as u32 * 250).await?;
            lines.set(channel, Some(Direction::Forward));
            delay_ms(SENSE_SETTLE_MS).await;
            let sense = pulsar.read_sense_mv(channel).await;
            lines.set(channel, None);
            let sense = sense?;
            if step == 0 {
                zero = sense; // the taps' offset at this supply voltage
            }
            *point = (set as f32, (sense - zero) as f32); // across 1 ohm, mV is mA
            t.info(format_args!("D{channel} out at {set} mA set, mA"), sense - zero).await;
        }
        pulsar.set_current_ma(lines, channel, 0).await?;
        let (gain, offset) = fit(&points);
        t.check_near(format_args!("D{channel} mA out per A set"), gain, 1000, CURRENT_GAIN_TOLERANCE).await;
        t.check_near(format_args!("D{channel} offset, mA"), offset, 0, CURRENT_OFFSET_TOLERANCE_MA).await;
    }
    Ok(())
}

/// ERES calibrate path, and the sheet's "Calibrate R_ERES per-driver": SMU0 drives each channel's calibration
/// resistor directly, with the channel off and no current set.
pub async fn eres(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct("Fit PULSAR with its outputs open. Have SMU0 ready, set to source current, output off").await;
    t.instruct("Tie SMU0- to PULSAR ground: floating, it takes the ADC inputs below ground").await;
    let Board { pulsar, signals, .. } = board;
    pulsar.init(&mut signals.pulsar).await?; // every EN low, every ILIM DAC at zero
    pulsar.set_calibrate(&signals.pulsar, true).await?;
    for channel in 0..CHANNELS {
        t.instruct(format_args!(
            "SMU0+ on ERES_P_D{channel}, SMU0- on TAIL_D{channel}: sweep 0 to 1 A, then hold 1 A"
        ))
        .await;
        let caption = format_args!("R_ERES D{channel} = V_SMU0 / I_SMU0, mohm");
        let r_mohm = t.measure(caption, 1000, ERES_TOLERANCE_MOHM).await;
        let sense = pulsar.read_sense_mv(channel).await?;
        t.check_near(format_args!("D{channel} ADC at 1 A, mV"), sense, r_mohm, ERES_TOLERANCE_MOHM).await;
    }
    t.instruct("SMU0 output off").await;
    Ok(())
}

/// Every supply at `supply_mv`, no current. The supplies need the 20 V contract.
async fn power_up(board: &mut Board, supply_mv: u32) -> Result<()> {
    let volts = board.baseboard.husb238a.contract_volts().await.context("PD")?;
    if volts != Some(20) {
        bail!("PULSAR needs 20 V on USB_VBUS; the contract is {volts:?} V");
    }
    board.pulsar.power_up(&mut board.signals.pulsar, [supply_mv; CHANNELS]).await
}

/// Every rail in mV, once they have all stopped moving or come within tolerance of `target` (5 s at most).
async fn settled_rails(board: &mut Board, target: i32) -> Result<[i32; CHANNELS]> {
    let mut last = [0; CHANNELS];
    for _ in 0..50 {
        delay_ms(100).await;
        let rails = board.pulsar.read_supplies().await?.map(|supply| supply.rail_mv as i32);
        let near = |a: i32, b: i32| (a - b).abs() <= SUPPLY_TOLERANCE_MV / 10;
        if (0..CHANNELS).all(|c| near(rails[c], last[c]) || (rails[c] - target).abs() <= SUPPLY_TOLERANCE_MV) {
            return Ok(rails);
        }
        last = rails;
    }
    Ok(last)
}

/// Least-squares line through `points`: (gain in thousandths, offset), rounded.
fn fit(points: &[(f32, f32)]) -> (i32, i32) {
    let n = points.len() as f32;
    let (mean_x, mean_y) = points.iter().fold((0.0, 0.0), |(x, y), p| (x + p.0 / n, y + p.1 / n));
    let (sxy, sxx) = points.iter().fold((0.0, 0.0), |(sxy, sxx), p| {
        (sxy + (p.0 - mean_x) * (p.1 - mean_y), sxx + (p.0 - mean_x) * (p.0 - mean_x))
    });
    let round = |x: f32| (x + if x < 0.0 { -0.5 } else { 0.5 }) as i32;
    (round(1000.0 * sxy / sxx), round(mean_y - sxy / sxx * mean_x))
}

#[cfg(test)]
#[test]
fn fit_recovers_a_line() {
    let line = [(0.0, 3.0), (250.0, 258.0), (500.0, 513.0), (750.0, 768.0), (1000.0, 1023.0)];
    assert_eq!(fit(&line), (1020, 3));
}
