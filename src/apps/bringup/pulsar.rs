//! PULSAR: supply and current setting against its own monitors, and the calibration path against an SMU.
use crate::{
    bail,
    board::{Board, alarm::delay_ms},
    drivers::pulsar::{CHANNELS, Direction},
    error::{Context, Result},
    tester::Tester,
};

// Tolerances are first guesses: tighten them once the first boards are measured.
/// Rail error allowed, in percent of the rail set.
const SUPPLY_TOLERANCE_PERCENT: i32 = 3;
/// Allowed error in mA out per A set.
const CURRENT_GAIN_TOLERANCE: i32 = 50;
const CURRENT_OFFSET_TOLERANCE_MA: i32 = 20;
/// Allowed error in the 1 ohm calibration resistor, and in the ADC's reading of it at 1 A.
const ERES_TOLERANCE_MOHM: i32 = 50;

const SUPPLY_SETTLE_MS: u32 = 50;
/// The sense taps take 15 ms to follow the current.
const SENSE_SETTLE_MS: u32 = 15;
const SETUP: &str = "Fit PULSAR and power the baseboard from a 20 V USB-PD source. Leave PULSAR's outputs open";
/// Calibrate with the supply at 4.5 to 5 V.
const CALIBRATE_SUPPLY_MV: u32 = 4_500;

/// LMH13000 voltage setting: each channel's rail across its range, read back by the power monitor.
pub async fn supply(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct(SETUP).await;
    power_up(board, CALIBRATE_SUPPLY_MV).await?;
    let pulsar = &mut board.pulsar;
    for target in [4_000, 6_000, 8_000, 10_000] {
        let mut set = 0;
        for channel in 0..CHANNELS {
            set = pulsar.set_supply_mv(channel, target).await? as i32;
        }
        delay_ms(SUPPLY_SETTLE_MS).await;
        for (channel, supply) in pulsar.read_supplies().await?.iter().enumerate() {
            let caption = format_args!("D{channel} rail at {target} mV");
            t.check_near(caption, supply.rail_mv as i32, set, set * SUPPLY_TOLERANCE_PERCENT / 100).await;
        }
    }
    Ok(())
}

/// LMH13000 current setting, and the sheet's "Calibrate I_OUT/V_SET": each channel's current swept through the
/// 1 ohm calibration resistor and fitted as out = set x gain + offset (gain in mA per A). The on-board ADC stands in for SMU0.
pub async fn current(t: &mut Tester, board: &mut Board) -> Result<()> {
    t.instruct(SETUP).await;
    power_up(board, CALIBRATE_SUPPLY_MV).await?;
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
