//! anyhow without a heap: the error is its message, formatted into a fixed buffer when it's created.
//! `?` works on `core::error::Error` types; anything that's only `Debug` (most HAL errors) goes through `.context()`.
//! ponytail: messages longer than CAPACITY are truncated, and there's no downcasting back to the original error.
use core::fmt::{self, Debug, Display, Write};

const CAPACITY: usize = 128;

pub struct Error {
    buf: [u8; CAPACITY],
    len: usize,
}

pub type Result<T, E = Error> = core::result::Result<T, E>;

impl Error {
    pub fn msg(args: fmt::Arguments) -> Self {
        let mut error = Self {
            buf: [0; CAPACITY],
            len: 0,
        };
        let _ = error.write_fmt(args); // never fails; overflow is truncated
        error
    }

    pub fn as_str(&self) -> &str {
        // Safety: write_str only copies whole UTF-8 characters.
        unsafe { core::str::from_utf8_unchecked(&self.buf[..self.len]) }
    }
}

impl Write for Error {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        let mut n = s.len().min(CAPACITY - self.len);
        while !s.is_char_boundary(n) {
            n -= 1;
        }
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
}

impl Debug for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

impl Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter) -> fmt::Result {
        f.write_str(self.as_str())
    }
}

// Error deliberately doesn't implement core::error::Error, or this would overlap with `From<T> for T` (same trick as anyhow).
impl<E: core::error::Error> From<E> for Error {
    fn from(error: E) -> Self {
        Self::msg(format_args!("{error}"))
    }
}

pub trait Context<T> {
    fn context(self, context: &str) -> Result<T>;
}

impl<T, E: Debug> Context<T> for core::result::Result<T, E> {
    fn context(self, context: &str) -> Result<T> {
        self.map_err(|error| Error::msg(format_args!("{context}: {error:?}")))
    }
}

impl<T> Context<T> for Option<T> {
    fn context(self, context: &str) -> Result<T> {
        self.ok_or_else(|| Error::msg(format_args!("{context}")))
    }
}

#[macro_export]
macro_rules! anyhow {
    ($($arg:tt)*) => { $crate::error::Error::msg(format_args!($($arg)*)) };
}

#[macro_export]
macro_rules! bail {
    ($($arg:tt)*) => { return Err($crate::anyhow!($($arg)*).into()) };
}

#[cfg(test)]
mod tests {
    use super::{Context, Error, Result};

    #[derive(Debug)]
    struct Nack;

    fn read() -> core::result::Result<u8, Nack> {
        Err(Nack)
    }

    #[test]
    fn context_chains_and_bail_formats() {
        let inner = || -> Result<u8> { read().context("read CONTROL1") };
        let outer = || -> Result<u8> { inner().context("enable PD") };
        assert_eq!(outer().unwrap_err().as_str(), "enable PD: read CONTROL1: Nack");
        assert_eq!(None::<u8>.context("no PDO").unwrap_err().as_str(), "no PDO");

        let bails = |v: u8| -> Result<()> { crate::bail!("bad value {v}") };
        assert_eq!(bails(7).unwrap_err().as_str(), "bad value 7");
    }

    #[test]
    fn question_mark_converts_real_errors_and_long_messages_truncate_on_char_boundaries() {
        let parse = || -> Result<u8> { Ok("x".parse::<u8>()?) };
        assert_eq!(parse().unwrap_err().as_str(), "invalid digit found in string");

        let long = Error::msg(format_args!("{}", "é".repeat(100)));
        assert_eq!(long.as_str().len(), 128);
        assert!(long.as_str().chars().all(|c| c == 'é'));
    }
}
