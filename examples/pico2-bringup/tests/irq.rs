//! Interrupt-driven servicing (#14, first part): the same frame transfers as `tests/frames.rs`,
//! but the high-priority driver halves are only ever run from the GPIO interrupt, the way an
//! application would use them. Wiring: see `src/lib.rs`. Run with `cargo test --test irq`.
//!
//! - Each chip's IRQ_N raises `IO_IRQ_BANK0` on a falling edge; the handler calls
//!   `on_interrupt()` for that chip. The transport is still the blocking
//!   `EmbeddedHalImplementation`, so DMA is not involved yet.
//! - The service signal (`FlagSignal`: a frame was queued, or receive-ring space the driver was
//!   stalled on was freed) is turned into a "kick": thread mode sees the flag and pends
//!   `IO_IRQ_BANK0`, and the handler calls `on_interrupt()`.
//! - When `on_interrupt()` returns `Service::CallAgain` (it stopped at `MAX_CHUNKS_PER_CALL`
//!   with work left), the handler re-pends itself for that chip.
//! - Thread mode only touches the smoltcp halves (`TC6LowPrio`): queue frames, take received ones.
//!
//! IRQ_N is level-style but only (re-)asserts on a transition (TC6 spec 7.7): RCA going from 0 to
//! non-zero while CSn is high, TXC reaching TXCTHRESH, or a new EXST. A host that stops with
//! RCA > 0, or leaves a footer unprocessed, gets no further interrupt. The handler counts how
//! often IRQ_N is still low when it returns ("left asserted") so such stalls are visible.

#![no_std]
#![no_main]

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use cortex_m::peripheral::NVIC;
use critical_section::Mutex;
use defmt_rtt as _;
use embedded_hal::digital::InputPin;
use pico2_bringup::hermes_tc6::tc6_driver::Service;
use pico2_bringup::hermes_tc6::tc6_interface::Tc6Interface;
use pico2_bringup::{self as board, Driver, Hi, HiB, IrqPin, IrqPinB};
use rp235x_hal::gpio::Interrupt::EdgeLow;
use rp235x_hal::pac::{self, interrupt};

static CHIP_A: Mutex<RefCell<Option<(Hi, IrqPin)>>> = Mutex::new(RefCell::new(None));
static CHIP_B: Mutex<RefCell<Option<(HiB, IrqPinB)>>> = Mutex::new(RefCell::new(None));

/// Thread mode has seen the chip's service signal; the handler should run `on_interrupt()`.
static KICK_A: AtomicBool = AtomicBool::new(false);
static KICK_B: AtomicBool = AtomicBool::new(false);

/// The last `on_interrupt()` returned `CallAgain`: run it again even without an edge or kick.
static AGAIN_A: AtomicBool = AtomicBool::new(false);
static AGAIN_B: AtomicBool = AtomicBool::new(false);

/// What the interrupt handler did for one chip.
struct Stats {
    /// Falling edges on IRQ_N that reached the handler.
    edges: AtomicU32,
    /// Service-signal kicks handled.
    kicks: AtomicU32,
    /// `on_interrupt()` calls that returned `CallAgain`.
    call_again: AtomicU32,
    /// Handler exits with IRQ_N still low (no new edge is coming for that assertion).
    left_asserted: AtomicU32,
    /// Driver calls that returned `Err`.
    errors: AtomicU32,
}

impl Stats {
    const fn new() -> Self {
        Self {
            edges: AtomicU32::new(0),
            kicks: AtomicU32::new(0),
            call_again: AtomicU32::new(0),
            left_asserted: AtomicU32::new(0),
            errors: AtomicU32::new(0),
        }
    }
}

static STATS_A: Stats = Stats::new();
static STATS_B: Stats = Stats::new();

/// Run one chip's driver for this interrupt if anything asked for it: an IRQ_N edge, a transmit
/// kick, or a previous `CallAgain`. On `CallAgain`, re-pend the handler.
fn service<T: Tc6Interface>(
    hi: &mut Driver<T>,
    edge: bool,
    kick: &AtomicBool,
    again: &AtomicBool,
    stats: &Stats,
) {
    let kicked = kick.swap(false, Ordering::AcqRel);
    let was_again = again.swap(false, Ordering::AcqRel);
    if kicked {
        stats.kicks.fetch_add(1, Ordering::Relaxed);
    }
    if edge {
        stats.edges.fetch_add(1, Ordering::Relaxed);
    }
    if !(edge || kicked || was_again) {
        return;
    }
    match hi.on_interrupt() {
        Ok(Service::WaitForInterrupt) => {}
        Ok(Service::CallAgain) => {
            stats.call_again.fetch_add(1, Ordering::Relaxed);
            again.store(true, Ordering::Release);
            NVIC::pend(pac::Interrupt::IO_IRQ_BANK0);
        }
        Err(_) => {
            stats.errors.fetch_add(1, Ordering::Relaxed);
        }
    }
}

#[interrupt]
fn IO_IRQ_BANK0() {
    critical_section::with(|cs| {
        if let Some((hi, pin)) = CHIP_A.borrow_ref_mut(cs).as_mut() {
            // Clear before servicing, so an edge raised while we run re-enters the handler.
            let edge = pin.interrupt_status(EdgeLow);
            if edge {
                pin.clear_interrupt(EdgeLow);
            }
            service(hi, edge, &KICK_A, &AGAIN_A, &STATS_A);
            if pin.is_low().unwrap() {
                STATS_A.left_asserted.fetch_add(1, Ordering::Relaxed);
            }
        }
        if let Some((hi, pin)) = CHIP_B.borrow_ref_mut(cs).as_mut() {
            let edge = pin.interrupt_status(EdgeLow);
            if edge {
                pin.clear_interrupt(EdgeLow);
            }
            service(hi, edge, &KICK_B, &AGAIN_B, &STATS_B);
            if pin.is_low().unwrap() {
                STATS_B.left_asserted.fetch_add(1, Ordering::Relaxed);
            }
        }
    });
}

#[embedded_test::setup]
fn setup() {
    // SAFETY: first code after reset, single core.
    unsafe { pico2_bringup::early_init() };
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use super::*;
    use defmt::{Debug2Format, assert, assert_eq, info};
    use pico2_bringup::hermes_tc6::registers::{addr, mms};
    use pico2_bringup::hermes_tc6::tc6_driver::Config;
    use pico2_bringup::test_frame::{MAC_A, MAC_B, MAX_LEN, MIN_LEN, build, matches};
    use pico2_bringup::{Lo, Timer, lan865x};
    use smoltcp::phy::{Device, RxToken, TxToken};
    use smoltcp::time::Instant;

    struct Link {
        lo_a: Lo,
        lo_b: Lo,
        timer: Timer,
    }

    #[init]
    fn init() -> Link {
        let mut b = board::init_both();
        b.ctl_a.hw_reset();
        b.ctl_b.hw_reset();
        let (mut hi_a, lo_a) = board::take_driver(b.a);
        let (mut hi_b, lo_b) = board::take_driver_b(b.b);
        bring_up(&mut hi_a, "A");
        bring_up(&mut hi_b, "B");

        let mut irq_a = b.ctl_a.irq_n;
        let mut irq_b = b.ctl_b.irq_n;
        for (name, low) in [("A", irq_a.is_low()), ("B", irq_b.is_low())] {
            info!("{=str}: IRQ_N low after bring-up: {}", name, low.unwrap());
        }
        irq_a.clear_interrupt(EdgeLow);
        irq_b.clear_interrupt(EdgeLow);
        irq_a.set_interrupt_enabled(EdgeLow, true);
        irq_b.set_interrupt_enabled(EdgeLow, true);
        critical_section::with(|cs| {
            CHIP_A.borrow_ref_mut(cs).replace((hi_a, irq_a));
            CHIP_B.borrow_ref_mut(cs).replace((hi_b, irq_b));
        });
        // SAFETY: the handler only touches the statics above, through the critical section.
        unsafe { NVIC::unmask(pac::Interrupt::IO_IRQ_BANK0) };

        Link {
            lo_a,
            lo_b,
            timer: b.ctl_a.timer,
        }
    }

    /// `configure()`, enable the MAC (promiscuous), and release the post-reset IRQ_N, all polled
    /// before the interrupt is enabled.
    fn bring_up<T: Tc6Interface<Error: core::fmt::Debug>>(hi: &mut Driver<T>, name: &str) {
        if let Err(e) = hi.configure(&Config::default()) {
            defmt::panic!("{=str}: configure() failed: {}", name, Debug2Format(&e));
        }
        board::enable_mac(hi, true).unwrap();
        let ncr = hi.read_register(mms::MAC, lan865x::MAC_NCR).unwrap();
        let both = lan865x::NCR_TXEN | lan865x::NCR_RXEN;
        assert_eq!(ncr & both, both, "MAC TX/RX enable did not stick");
        let _ = hi.on_interrupt().unwrap();
    }

    /// Queue one frame on `lo`. Returns `false` when the transmit ring has no room.
    fn send(lo: &mut Lo, len: usize, src: [u8; 6], seq: u8) -> bool {
        match lo.transmit(Instant::ZERO) {
            Some(token) => {
                token.consume(len, |buf| build(buf, src, seq));
                true
            }
            None => false,
        }
    }

    /// Turn the service signals into kicks for the interrupt handler.
    fn forward_kicks() {
        let mut pend = false;
        if board::take_tx_pending() {
            KICK_A.store(true, Ordering::Release);
            pend = true;
        }
        if board::take_tx_pending_b() {
            KICK_B.store(true, Ordering::Release);
            pend = true;
        }
        if pend {
            NVIC::pend(pac::Interrupt::IO_IRQ_BANK0);
        }
    }

    /// Run thread mode for `ms`: forward kicks and call `step(link, elapsed_ms)` in a loop. The
    /// drivers themselves only run in the interrupt handler.
    fn run_for(l: &mut Link, ms: u64, mut step: impl FnMut(&mut Link, u64)) {
        let start = l.timer.get_counter();
        loop {
            let elapsed = (l.timer.get_counter() - start).to_millis();
            if elapsed >= ms {
                break;
            }
            step(l, elapsed);
            forward_kicks();
        }
    }

    /// Mask the interrupt, then log handler statistics and chip status for both chips.
    fn report() {
        NVIC::mask(pac::Interrupt::IO_IRQ_BANK0);
        critical_section::with(|cs| {
            if let Some((hi, pin)) = CHIP_A.borrow_ref_mut(cs).as_mut() {
                log_chip(hi, pin.is_low().unwrap(), &STATS_A, "A");
            }
            if let Some((hi, pin)) = CHIP_B.borrow_ref_mut(cs).as_mut() {
                log_chip(hi, pin.is_low().unwrap(), &STATS_B, "B");
            }
        });
    }

    fn log_chip<T: Tc6Interface>(hi: &mut Driver<T>, irq_low: bool, s: &Stats, name: &str) {
        let s0 = hi.read_register(mms::STANDARD, addr::STATUS0).ok();
        let bufsts = hi.read_register(mms::STANDARD, addr::BUFSTS).ok();
        info!(
            "{=str}: edges={=u32} kicks={=u32} call_again={=u32} left_asserted={=u32} errors={=u32} IRQ_N low now={} \
             STATUS0={=?} BUFSTS={=?} (TXC=[15:8], RCA=[7:0]) exst_pending={}",
            name,
            s.edges.load(Ordering::Relaxed),
            s.kicks.load(Ordering::Relaxed),
            s.call_again.load(Ordering::Relaxed),
            s.left_asserted.load(Ordering::Relaxed),
            s.errors.load(Ordering::Relaxed),
            irq_low,
            s0,
            bufsts,
            hi.extended_status_pending()
        );
    }

    /// Receive side of a transfer: checks frames arrive once, in order, intact.
    struct Expect<'a> {
        lens: &'a [usize],
        src: [u8; 6],
        got: usize,
        good: usize,
    }

    impl<'a> Expect<'a> {
        fn new(lens: &'a [usize], src: [u8; 6]) -> Self {
            Self {
                lens,
                src,
                got: 0,
                good: 0,
            }
        }

        fn take(&mut self, lo: &mut Lo, name: &str) {
            while let Some((rx, _tx)) = lo.receive(Instant::ZERO) {
                rx.consume(|f| {
                    let seq = self.got as u8 + 1;
                    let ok = self
                        .lens
                        .get(self.got)
                        .is_some_and(|&len| matches(f, len, self.src, seq));
                    info!(
                        "{=str} received frame {=usize}: {=usize} bytes, ok={}",
                        name,
                        self.got + 1,
                        f.len(),
                        ok
                    );
                    self.good += ok as usize;
                    self.got += 1;
                });
            }
        }

        fn check(&self, name: &str) {
            info!(
                "{=str}: {=usize}/{=usize} frames received, {=usize} intact and in order",
                name,
                self.got,
                self.lens.len(),
                self.good
            );
            assert_eq!(self.got, self.lens.len(), "wrong number of frames received");
            assert_eq!(self.good, self.lens.len(), "frames corrupt or out of order");
        }
    }

    /// Queue every frame in `lens` on A up front, run `ms`, check B got them all.
    fn a_to_b(mut l: Link, lens: &[usize], ms: u64) {
        for (i, &len) in lens.iter().enumerate() {
            assert!(send(&mut l.lo_a, len, MAC_A, i as u8 + 1), "A transmit ring full");
        }
        let mut expect = Expect::new(lens, MAC_A);
        run_for(&mut l, ms, |l, _| expect.take(&mut l.lo_b, "B"));
        report();
        expect.check("B");
        assert_eq!(STATS_A.errors.load(Ordering::Relaxed), 0, "A driver errors");
        assert_eq!(STATS_B.errors.load(Ordering::Relaxed), 0, "B driver errors");
    }

    /// No traffic: the interrupt is wired up but nothing should go wrong. Logs any IRQ_N edges
    /// the chips raise on their own (PLCA / link status, EXST).
    #[test]
    #[timeout(10)]
    fn idle_link_receives_nothing(l: Link) {
        a_to_b(l, &[], 200);
    }

    /// One chunk each way of the transmit kick, the receive side purely on IRQ_N.
    #[test]
    #[timeout(10)]
    fn min_frame_a_to_b(l: Link) {
        a_to_b(l, &[MIN_LEN], 200);
    }

    /// 24 chunks: the multi-block paths on both sides under interrupts.
    #[test]
    #[timeout(10)]
    fn max_frame_a_to_b(l: Link) {
        a_to_b(l, &[MAX_LEN], 200);
    }

    #[test]
    #[timeout(10)]
    fn max_frame_b_to_a(mut l: Link) {
        assert!(send(&mut l.lo_b, MAX_LEN, MAC_B, 1));
        let mut expect = Expect::new(&[MAX_LEN], MAC_B);
        run_for(&mut l, 200, |l, _| expect.take(&mut l.lo_a, "A"));
        report();
        expect.check("A");
    }

    /// Frames queued one at a time, 20 ms apart, so each one is its own transmit kick that
    /// arrives with the driver idle.
    #[test]
    #[timeout(10)]
    fn spaced_frames_a_to_b(mut l: Link) {
        const LENS: [usize; 4] = [MIN_LEN, 300, MAX_LEN, 129];
        let mut sent = 0;
        let mut expect = Expect::new(&LENS, MAC_A);
        run_for(&mut l, 300, |l, t| {
            if sent < LENS.len() && t >= 20 * sent as u64 {
                assert!(send(&mut l.lo_a, LENS[sent], MAC_A, sent as u8 + 1));
                sent += 1;
            }
            expect.take(&mut l.lo_b, "B");
        });
        report();
        expect.check("B");
    }

    /// Three full-size frames queued at once: 72 chunks, more than `MAX_CHUNKS_PER_CALL` (64)
    /// on the transmit side, and B's chip buffers chunks faster than 1 MHz SPI drains them. Stalled
    /// at the old step cap (2026-11-22) because nothing called `on_interrupt` again.
    #[test]
    #[timeout(10)]
    fn three_max_frames_a_to_b(l: Link) {
        a_to_b(l, &[MAX_LEN; 3], 400);
    }

    /// B's application stops taking frames for a while, so B's receive ring fills (8 KiB, about
    /// four full-size frames) while A keeps sending. Then B drains. Frames the chip had to drop
    /// while the ring was full are lost (not a driver bug), so this checks that B *recovers*:
    /// after the drain, a last frame from A must still arrive. Stalled for good (2026-11-22)
    /// until releasing a frame woke a starved driver through the `ServiceSignal`.
    #[test]
    #[timeout(10)]
    fn receive_ring_full_then_recovers(mut l: Link) {
        const BURST: usize = 10;
        const PAUSE_MS: u64 = 300;
        let mut sent = 0usize;
        let mut got = 0usize;
        let mut last_seen = false;
        let mut last_sent = false;
        run_for(&mut l, 1500, |l, t| {
            if sent < BURST && send(&mut l.lo_a, MAX_LEN, MAC_A, sent as u8 + 1) {
                sent += 1;
            }
            // After the drain has had time to finish, send one more, recognisable frame.
            if !last_sent && t >= PAUSE_MS + 500 && send(&mut l.lo_a, MIN_LEN, MAC_A, 0xEE) {
                info!("A: sent the recovery frame");
                last_sent = true;
            }
            if t >= PAUSE_MS {
                while let Some((rx, _tx)) = l.lo_b.receive(Instant::ZERO) {
                    rx.consume(|f| {
                        got += 1;
                        if f.len() == MIN_LEN && matches(f, MIN_LEN, MAC_A, 0xEE) {
                            last_seen = true;
                        }
                    });
                }
            }
        });
        report();
        info!(
            "A sent {=usize} burst frames, B received {=usize} frames, recovery frame seen: {}",
            sent, got, last_seen
        );
        assert!(last_sent, "A never got room to send the recovery frame");
        assert!(last_seen, "B did not recover after its receive ring was drained");
    }
}
