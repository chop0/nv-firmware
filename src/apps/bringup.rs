//! The checks on the "Bring-up and testing" sheet, run from the console one at a time or in any sequence.
//! Each test is `pub async fn name(t: &mut Tester, board: &mut Board) -> Result<()>` in one of the modules here;
//! list it in `tests!` to add it. An `Err` fails the test with its message. Whatever a test leaves on is turned
//! off after it, so a test only sets up what it needs.
mod baseboard;
mod mw;
mod pulsar;

use crate::{
    board::{Board, CLOCK_PROFILE_BASE},
    drivers::baseboard::signals::Line,
    error::Result,
    tester::Tester,
};

macro_rules! tests {
    ($($module:ident::$test:ident),+ $(,)?) => {
        pub const NAMES: &[&str] = &[$(concat!(stringify!($module), ".", stringify!($test))),+];

        async fn launch(index: usize, t: &mut Tester, board: &mut Board) -> Result<()> {
            let mut i = 0;
            $(
                if index == i {
                    return $module::$test(t, board).await;
                }
                i += 1;
            )+
            let _ = i;
            Ok(())
        }
    };
}

tests!(
    baseboard::pd,
    baseboard::usb,
    baseboard::ttl,
    baseboard::lvds,
    baseboard::skew,
    baseboard::memory,
    mw::levels,
    mw::switching,
    pulsar::supply,
    pulsar::current,
    pulsar::eres,
);

/// Whether a word the operator typed picks this test: its number, its name, its module, or `all`.
fn selects(word: &str, index: usize, name: &str) -> bool {
    word == "all" || word.parse() == Ok(index) || word == name || name.split('.').any(|part| part == word)
}

pub async fn run(board: &mut Board) -> Result<()> {
    let mut console = board.console;
    loop {
        console.write_str("\r\nTests:\r\n").await;
        for (index, name) in NAMES.iter().enumerate() {
            console.print(format_args!("  {index}: {name}\r\n")).await;
        }
        console.write_str("Run which, in order? e.g. `0 3`, `usb pulsar`, `all`; nothing to leave\r\n>> ").await;
        let mut line = [0; 64];
        let line = console.read_line(&mut line).await;
        if line.trim().is_empty() {
            return Ok(());
        }

        let mut t = Tester::new(console);
        let (mut ran, mut passed, mut failed) = (0, 0, 0u32); // `failed` has a bit per test
        for word in line.split_whitespace() {
            let picked = (0..NAMES.len()).filter(|&index| selects(word, index, NAMES[index]));
            let before = ran;
            for index in picked {
                console.print(format_args!("\r\n--- {} ---\r\n", NAMES[index])).await;
                let failures = t.failed;
                let result = launch(index, &mut t, board).await;
                t.check_ok("ran to the end", result).await;
                make_safe(board).await;
                ran += 1;
                if t.failed == failures {
                    passed += 1;
                } else {
                    failed |= 1 << index;
                }
            }
            if ran == before {
                console.print(format_args!("No test '{word}'\r\n")).await;
            }
        }

        let checks = t.passed + t.failed;
        console.print(format_args!("\r\n=== {passed} of {ran} tests passed, {} of {checks} checks ===\r\n", t.passed)).await;
        for index in (0..NAMES.len()).filter(|index| failed & 1 << index != 0) {
            console.print(format_args!("  FAILED {}\r\n", NAMES[index])).await;
        }
    }
}

/// Every line low, PULSAR off, base clock: where each test starts from.
async fn make_safe(board: &mut Board) {
    board.signals.all().for_each(Line::set_low);
    // With no PULSAR fitted these fail, and there is nothing to turn off.
    let _ = board.pulsar.power_down(&mut board.signals.pulsar).await;
    let _ = board.pulsar.init(&mut board.signals.pulsar).await; // CALIBRATE off, every current zero
    board.set_clock_profile(&CLOCK_PROFILE_BASE).await;
}

#[cfg(test)]
#[test]
fn a_word_picks_tests_by_number_name_module_or_all() {
    let picked = |word| (0..NAMES.len()).filter(|&i| selects(word, i, NAMES[i])).map(|i| NAMES[i]).collect::<Vec<_>>();
    assert_eq!(picked("1"), ["baseboard.usb"]);
    assert_eq!(picked("eres"), ["pulsar.eres"]);
    assert_eq!(picked("mw.levels"), ["mw.levels"]);
    assert_eq!(picked("mw"), ["mw.levels", "mw.switching"]);
    assert_eq!(picked("all").len(), NAMES.len());
    assert!(picked("nope").is_empty());
}
