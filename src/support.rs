//! Async support for HAL peripherals that only offer blocking or `nb` APIs.
use crate::board;
use core::{
    cell::UnsafeCell,
    future::{Future, poll_fn},
    ops::{Deref, DerefMut},
    pin::pin,
    sync::atomic::{AtomicBool, Ordering},
    task::Poll,
};
use rp235x_hal::pac::{PLL_SYS, PLL_USB};
use rp235x_hal::pll::PLLConfig;
use rp235x_hal::pll::{Locked, Locking, PhaseLockedLoop, PhaseLockedLoopDevice};

/// `pll.locked().await` on an initialized PLL. Initialize several first to let them lock in parallel.
pub trait LockingPllExt<D: PhaseLockedLoopDevice> {
    async fn locked(self) -> PhaseLockedLoop<Locked, D>;
}

pub trait LockedPllExt<D: PhaseLockedLoopDevice> {
    async fn set_frequency(&mut self, pll_cfg: &PLLConfig, resets: &mut crate::pac::RESETS);
}

impl<D: PhaseLockedLoopDevice> LockingPllExt<D> for PhaseLockedLoop<Locking, D> {
    async fn locked(self) -> PhaseLockedLoop<Locked, D> {
        let token = poll_fn(|cx| match self.await_lock() {
            Ok(token) => Poll::Ready(token),
            Err(_) => {
                cx.waker().wake_by_ref(); // no lock interrupt, so ask to be polled again straight away
                Poll::Pending
            }
        })
        .await;
        self.get_locked(token)
    }
}

#[macro_export]
macro_rules! block_async {
    ($e:expr) => {
        ::core::future::poll_fn(|cx| {
            #[allow(unreachable_patterns)]
            match $e {
                Err($crate::nb::Error::Other(e)) =>
                {
                    #[allow(unreachable_code)]
                    ::core::task::Poll::Ready(Err(e))
                }
                Err($crate::nb::Error::WouldBlock) => {
                    // Wake immediately so the executor polls this task again
                    // on the next pass without starving other tasks.
                    cx.waker().wake_by_ref();
                    ::core::task::Poll::Pending
                }
                Ok(x) => ::core::task::Poll::Ready(Ok(x)),
            }
        })
    };
}

impl LockedPllExt<PLL_USB> for PhaseLockedLoop<Locked, PLL_USB> {
    async fn set_frequency(&mut self, cfg: &PLLConfig, resets: &mut crate::pac::RESETS) {
        let reg = unsafe { PLL_USB::steal() };
        let cfg = PLLConfig {
            vco_freq: cfg.vco_freq,
            refdiv: cfg.refdiv,
            post_div1: cfg.post_div1,
            post_div2: cfg.post_div2,
        };

        let sys_pll = PhaseLockedLoop::new(reg, board::XOSC_FREQ, cfg).unwrap().initialize(resets);
        let locked = sys_pll.locked().await;

        *self = locked;
    }
}

impl LockedPllExt<PLL_SYS> for PhaseLockedLoop<Locked, PLL_SYS> {
    async fn set_frequency(&mut self, cfg: &PLLConfig, resets: &mut crate::pac::RESETS) {
        let reg = unsafe { PLL_SYS::steal() };
        let cfg = PLLConfig {
            vco_freq: cfg.vco_freq,
            refdiv: cfg.refdiv,
            post_div1: cfg.post_div1,
            post_div2: cfg.post_div2,
        };

        let sys_pll = PhaseLockedLoop::new(reg, board::XOSC_FREQ, cfg).unwrap().initialize(resets);
        let locked = sys_pll.locked().await;

        *self = locked;
    }
}

unsafe extern "C" {
    static _stack_end: u32; // from cortex-m-rt's linker script: the lowest address the stack may reach
    static _stack_start: u32;
}

/// The lowest address the stack may reach, for MSPLIM.
pub fn stack_limit() -> u32 {
    &raw const _stack_end as u32
}

/// Bytes of stack never used since reset: cortex-m-rt's `paint-stack` fills it then, and this finds how much of
/// the fill is left.
pub fn stack_untouched() -> usize {
    const PAINT: u32 = 0xcccc_cccc;
    let (mut word, top) = (&raw const _stack_end, &raw const _stack_start);
    while word < top && unsafe { word.read_volatile() } == PAINT {
        word = unsafe { word.add(1) };
    }
    word as usize - stack_limit() as usize
}

/// `join(a, b).await`: run both concurrently, return both outputs once both finish.
/// Returns at the next wake-up of the executor: an interrupt, or another future making progress.
pub async fn next_event() {
    let mut first = true;
    poll_fn(|_| {
        if core::mem::take(&mut first) {
            Poll::Pending
        } else {
            Poll::Ready(())
        }
    })
    .await
}

/// Runs both until either finishes, then drops the other: `Some` if `a` finished first, `None` if `b` did.
pub async fn race<A: Future, B: Future>(a: A, b: B) -> Option<A::Output> {
    let (mut a, mut b) = (pin!(a), pin!(b));
    poll_fn(|cx| match a.as_mut().poll(cx) {
        Poll::Ready(output) => Poll::Ready(Some(output)),
        Poll::Pending => b.as_mut().poll(cx).map(|_| None),
    })
    .await
}

pub async fn join<A: Future, B: Future>(a: A, b: B) -> (A::Output, B::Output) {
    let (mut a, mut b) = (pin!(a), pin!(b));
    let (mut a_out, mut b_out) = (None, None);
    poll_fn(|cx| {
        if a_out.is_none() {
            if let Poll::Ready(output) = a.as_mut().poll(cx) {
                a_out = Some(output);
            }
        }
        if b_out.is_none() {
            if let Poll::Ready(output) = b.as_mut().poll(cx) {
                b_out = Some(output);
            }
        }
        match (a_out.take(), b_out.take()) {
            (Some(a), Some(b)) => Poll::Ready((a, b)),
            (a, b) => {
                (a_out, b_out) = (a, b);
                Poll::Pending
            }
        }
    })
    .await
}

/// Heap-free async mutex. `lock().await` waits while another future holds it.
// ponytail: waiters re-poll on every executor pass (our wakers are all `sev`); add a waker slot if contention gets hot.
pub struct Mutex<T> {
    locked: AtomicBool,
    value: UnsafeCell<T>,
}

// Only one guard can exist at a time, so sharing the mutex between contexts is as safe as sending T.
unsafe impl<T: Send> Sync for Mutex<T> {}

impl<T> Mutex<T> {
    pub const fn new(value: T) -> Self {
        Self {
            locked: AtomicBool::new(false),
            value: UnsafeCell::new(value),
        }
    }

    pub async fn lock(&self) -> MutexGuard<'_, T> {
        poll_fn(|cx| {
            if self.locked.swap(true, Ordering::Acquire) {
                cx.waker().wake_by_ref();
                Poll::Pending
            } else {
                Poll::Ready(MutexGuard { mutex: self })
            }
        })
        .await
    }
}

pub struct MutexGuard<'a, T> {
    mutex: &'a Mutex<T>,
}

impl<T> Deref for MutexGuard<'_, T> {
    type Target = T;
    fn deref(&self) -> &T {
        unsafe { &*self.mutex.value.get() }
    }
}

impl<T> DerefMut for MutexGuard<'_, T> {
    fn deref_mut(&mut self) -> &mut T {
        unsafe { &mut *self.mutex.value.get() }
    }
}

impl<T> Drop for MutexGuard<'_, T> {
    fn drop(&mut self) {
        self.mutex.locked.store(false, Ordering::Release);
    }
}

/// Static shared ownership: copy the reference to every owner. Make one with [`shared!`].
pub type Shared<T> = &'static Mutex<T>;

/// `shared!(Type = value)`: moves `value` into its own `static` and returns a [`Shared`] to it.
/// Each call site runs at most once (it panics the second time), so use it during setup.
#[macro_export]
macro_rules! shared {
    ($ty:ty = $value:expr) => {{
        let mutex: &'static mut $crate::support::Mutex<$ty> =
            ::cortex_m::singleton!(: $crate::support::Mutex<$ty> = $crate::support::Mutex::new($value)).unwrap();
        &*mutex as $crate::support::Shared<$ty>
    }};
}
