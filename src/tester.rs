//! Checks with an operator at the console. Every result is one line, so a terminal log is the test record:
//!
//! ```text
//!   pass  20 V contract
//!   FAIL  D2 rail at 8000 mV = 7410 (expected 8000 +/- 240)
//!   info  XY8-128 words = 6160
//!   ask   I0 level A, mV into 50 ohm: -297
//! ```
//!
//! ```ignore
//! pub async fn supply(t: &mut Tester, board: &mut Board) -> Result<()> {
//!     t.instruct("Put a multimeter on USB_VBUS").await;
//!     t.check("20 V contract", board.baseboard.husb238a.contract_volts().await? == Some(20)).await;
//!     t.confirm("USB_VBUS probes at 20 V").await;
//!     t.measure("5V rail, mV", 5000, 250).await;
//!     Ok(())
//! }
//! ```
//! A caption is anything `Display`: a `&str`, or `format_args!("D{channel} rail")`.
use crate::{board::console::Console, error::Result, support::race};
use core::fmt::{Arguments, Display};

pub struct Tester {
    console: Console,
    pub passed: u32,
    pub failed: u32,
}

impl Tester {
    pub fn new(console: Console) -> Self {
        Self {
            console,
            passed: 0,
            failed: 0,
        }
    }

    /// Records whether `ok` holds, and hands it back.
    pub async fn check(&mut self, caption: impl Display, ok: bool) -> bool {
        *if ok { &mut self.passed } else { &mut self.failed } += 1;
        self.print(format_args!("  {}  {caption}\r\n", if ok { "pass" } else { "FAIL" })).await;
        ok
    }

    /// Passes if `value` is within `tolerance` of `expected`. Whole numbers: pick a unit small enough (mV, ps).
    pub async fn check_near(&mut self, caption: impl Display, value: i32, expected: i32, tolerance: i32) -> bool {
        let ok = (value - expected).abs() <= tolerance;
        self.check(
            format_args!("{caption} = {value} (expected {expected} +/- {tolerance})"),
            ok,
        )
        .await
    }

    /// Passes with the value if `result` is `Ok`; fails with the error's message otherwise.
    pub async fn check_ok<T>(&mut self, caption: impl Display, result: Result<T>) -> Option<T> {
        match result {
            Ok(value) => {
                self.check(caption, true).await;
                Some(value)
            }
            Err(error) => {
                self.check(format_args!("{caption}: {error}"), false).await;
                None
            }
        }
    }

    /// Records a value that is neither right nor wrong.
    pub async fn info(&mut self, caption: impl Display, value: impl Display) {
        self.print(format_args!("  info  {caption} = {value}\r\n")).await
    }

    /// Tells the operator to do something and waits for Enter.
    pub async fn instruct(&mut self, instruction: impl Display) {
        self.print(format_args!("  do    {instruction} [Enter when done] ")).await;
        self.console.read_line(&mut []).await;
    }

    /// Asks the operator whether `condition` holds (y or n) and records the answer as a check.
    pub async fn confirm(&mut self, condition: impl Display) -> bool {
        self.print(format_args!("  ?     {condition} [y/n] ")).await;
        let ok = loop {
            let mut key = [0];
            self.console.read(&mut key).await;
            match key[0] | 0x20 {
                b'y' => break true,
                b'n' => break false,
                _ => {}
            }
        };
        self.console.write_str("\r\x1b[K").await; // the result takes the question's line
        self.check(format_args!("{condition} (operator)"), ok).await
    }

    /// Asks the operator for a reading (a whole number), until one parses.
    pub async fn ask(&mut self, caption: impl Display) -> i32 {
        loop {
            self.print(format_args!("  ask   {caption}: ")).await;
            if let Ok(value) = self.console.read_line(&mut [0; 16]).await.trim().parse() {
                return value;
            }
        }
    }

    /// [`Self::ask`]s for a reading and checks it against `expected`.
    pub async fn measure(&mut self, caption: impl Display, expected: i32, tolerance: i32) -> i32 {
        let value = self.ask(&caption).await;
        self.check_near(caption, value, expected, tolerance).await;
        value
    }

    async fn print(&mut self, args: Arguments<'_>) {
        self.console.print(args).await
    }
}

/// Repeats `action` until the operator has answered, for anything they watch on a scope:
/// `repeat_until(t.confirm("edges are clean"), async || baseboard.play(&routing, &burst).await).await?`.
/// Stops early with the error if `action` fails.
pub async fn repeat_until<T>(
    answer: impl Future<Output = T>,
    mut action: impl AsyncFnMut() -> Result<()>,
) -> Result<T> {
    let mut failure = Ok(());
    let answer = race(answer, async {
        while failure.is_ok() {
            failure = action().await;
        }
    })
    .await;
    match answer {
        Some(answer) => Ok(answer),
        None => failure.map(|()| unreachable!()),
    }
}
