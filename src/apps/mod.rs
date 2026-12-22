//! Each app is a module with `pub async fn run(board: &mut Board) -> Result<()>`. List it in `apps!` to add it to the menu.
use crate::{
    board::{Board, CLOCK_PROFILE_BASE},
    error::Result,
};

macro_rules! apps {
    ($($name:ident),+ $(,)?) => {
        $(mod $name;)+

        pub const NAMES: &[&str] = &[$(stringify!($name)),+];

        async fn launch(index: usize, board: &mut Board) -> Result<()> {
            let mut i = 0;
            $(
                if index == i {
                    return $name::run(board).await;
                }
                i += 1;
            )+
            let _ = i;
            Ok(())
        }
    };
}

apps!(hello, calibrate, rabi, bringup);

/// The USB serial menu: pick an app by number or name, run it, and come back when it returns.
pub async fn menu(mut board: Board) {
    loop {
        board.console.connected().await;
        let stack_kb = crate::support::stack_untouched() / 1024;
        board.console.print(format_args!("\r\n{stack_kb} KB of stack never used\r\nApps:\r\n")).await;
        for (index, name) in NAMES.iter().enumerate() {
            board.console.print(format_args!("  {index}: {name}\r\n")).await;
        }
        board.console.write_str("> ").await;

        let mut line = [0; 32];
        let choice = board.console.read_line(&mut line).await.trim();
        let Some(index) =
            choice.parse().ok().filter(|&i| i < NAMES.len()).or_else(|| NAMES.iter().position(|&n| n == choice))
        else {
            board.console.print(format_args!("No app '{choice}'\r\n")).await;
            continue;
        };

        board.console.print(format_args!("Running {}\r\n", NAMES[index])).await;
        match launch(index, &mut board).await {
            Ok(()) => board.console.print(format_args!("{} finished\r\n", NAMES[index])).await,
            Err(error) => board.console.print(format_args!("{} failed: {error}\r\n", NAMES[index])).await,
        }
        // Apps are self-contained: whatever clock profile one picked ends with it.
        board.set_clock_profile(&CLOCK_PROFILE_BASE).await;
    }
}
