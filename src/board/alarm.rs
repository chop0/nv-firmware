//! TIMER0 alarm 0, shared by any number of concurrent delays through a static deadline queue.
//! The hardware alarm is always armed for the earliest waiting deadline; `TIMER0_IRQ_0` clears it and wakes the
//! executor, which re-polls every waiting delay. Each one checks the clock itself, so no per-delay wakers.
use crate::pac::TIMER0;
use core::{
    cell::RefCell,
    future::{Future, poll_fn},
    pin::pin,
    task::Poll,
};
use cortex_m::interrupt::{self, Mutex};

// ponytail: fixed 8 slots, a delay panics if all are taken; raise SLOTS if that ever trips.
const SLOTS: usize = 8;
static QUEUE: Mutex<RefCell<[Option<u64>; SLOTS]>> = Mutex::new(RefCell::new([None; SLOTS]));

#[derive(Debug)]
pub struct TimedOut;

/// Once per boot, after TIMER0 is out of reset. `TIMER0_IRQ_0` must be unmasked before anything waits.
pub(super) fn init() {
    timer().inte().modify(|_, w| w.alarm_0().set_bit());
}

fn timer() -> &'static crate::pac::timer0::RegisterBlock {
    unsafe { &*TIMER0::ptr() }
}

/// Microseconds since boot.
pub fn now() -> u64 {
    loop {
        // The high word can tick over between the two reads; retry if it did.
        let high = timer().timerawh().read().bits();
        let low = timer().timerawl().read().bits();
        if timer().timerawh().read().bits() == high {
            return (high as u64) << 32 | low as u64;
        }
    }
}

pub async fn delay_us(us: u32) {
    until(now() + us as u64).await
}

pub async fn delay_ms(ms: u32) {
    until(now() + ms as u64 * 1000).await
}

pub async fn until(deadline: u64) {
    let _slot = Slot::take(deadline);
    poll_fn(|cx| {
        if now() >= deadline {
            return Poll::Ready(());
        }
        // Re-arm for the earliest waiter (it may be another delay). The compare is on the low 32 bits and
        // only fires on an exact match, so a deadline that passed while arming must wake us by hand.
        let earliest = interrupt::free(|cs| QUEUE.borrow(cs).borrow().iter().flatten().copied().min());
        let earliest = earliest.unwrap_or(deadline);
        timer().alarm0().write(|w| unsafe { w.bits(earliest as u32) });
        if now() >= earliest {
            cx.waker().wake_by_ref();
        }
        Poll::Pending
    })
    .await
}

/// `Err(TimedOut)` if `ms` passes before `future` finishes; `future` is dropped then.
pub async fn timeout_ms<F: Future>(ms: u32, future: F) -> Result<F::Output, TimedOut> {
    let (mut future, mut delay) = (pin!(future), pin!(delay_ms(ms)));
    poll_fn(|cx| match future.as_mut().poll(cx) {
        Poll::Ready(output) => Poll::Ready(Ok(output)),
        Poll::Pending => delay.as_mut().poll(cx).map(|()| Err(TimedOut)),
    })
    .await
}

/// A queue entry, freed when its delay finishes or is dropped (e.g. by a timeout).
struct Slot(usize);

impl Slot {
    fn take(deadline: u64) -> Self {
        interrupt::free(|cs| {
            let mut queue = QUEUE.borrow(cs).borrow_mut();
            let i = queue.iter().position(Option::is_none).expect("alarm queue full");
            queue[i] = Some(deadline);
            Slot(i)
        })
    }
}

impl Drop for Slot {
    fn drop(&mut self) {
        interrupt::free(|cs| QUEUE.borrow(cs).borrow_mut()[self.0] = None);
    }
}
