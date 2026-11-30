//! Interrupt-driven servicing (#14, first part): the same frame transfers as `tests/frames.rs`,
//! but the high-priority driver halves are only ever run from the GPIO interrupt, the way an
//! application would use them (see `pico2_bringup::irq_driven`). Wiring: see `src/lib.rs`. Run
//! with `cargo test --test irq`.
//!
//! The transport is still the blocking `EmbeddedHalImplementation`, so DMA is not involved yet.
//! IRQ_N only (re-)asserts on a transition (TC6 spec 7.7): RCA going from 0 to non-zero while
//! CSn is high, TXC reaching TXCTHRESH, or a new EXST. A host that stops with RCA > 0, or leaves
//! a footer unprocessed, gets no further interrupt; these tests pinned three such stalls.

#![no_std]
#![no_main]

use defmt_rtt as _;
use rp235x_hal::pac::interrupt;

#[interrupt]
fn IO_IRQ_BANK0() {
    pico2_bringup::irq_driven::on_io_irq();
}

#[embedded_test::setup]
fn setup() {
    // SAFETY: first code after reset, single core.
    unsafe { pico2_bringup::early_init() };
}

#[cfg(test)]
#[embedded_test::tests]
mod tests {
    use core::sync::atomic::Ordering;
    use defmt::{assert, assert_eq, info};
    use pico2_bringup::irq_driven::{self, Link, STATS_A, STATS_B, forward_kicks, report};
    use pico2_bringup::test_frame::{MAC_A, MAC_B, MAX_LEN, MIN_LEN, build, matches};
    use pico2_bringup::{Lo, SPI_HZ};
    use smoltcp::phy::{Device, RxToken, TxToken};
    use smoltcp::time::Instant;

    #[init]
    fn init() -> Link {
        irq_driven::start(SPI_HZ)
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

    /// Length of frame `i` in the sustained test: uneven sizes, so frames land at every offset
    /// in the rings and the chunk/EBO boundaries move around.
    fn sustained_len(i: usize) -> usize {
        const LENS: [usize; 9] = [60, 61, 127, 128, 129, 300, 777, 1000, MAX_LEN];
        LENS[(i * 7) % LENS.len()]
    }

    /// 500 frames A -> B as fast as A's transmit ring takes them, B taking frames as they come:
    /// about 25x each 8 KiB ring. Unlike TCP, nothing retransmits, so every frame must arrive
    /// exactly once, in order and intact. The sequence byte wraps every 256 frames; the length
    /// pattern (period 9) tells the two halves apart.
    #[test]
    #[timeout(30)]
    fn sustained_mixed_frames_wrap_rings(mut l: Link) {
        const COUNT: usize = 500;
        let (mut sent, mut got, mut bytes) = (0usize, 0usize, 0usize);
        let mut bad: Option<usize> = None;
        let start = l.timer.get_counter();
        while got < COUNT && (l.timer.get_counter() - start).to_millis() < 20_000 {
            while sent < COUNT && send(&mut l.lo_a, sustained_len(sent), MAC_A, sent as u8) {
                sent += 1;
            }
            while let Some((rx, _tx)) = l.lo_b.receive(Instant::ZERO) {
                rx.consume(|f| {
                    if bad.is_none() && !matches(f, sustained_len(got), MAC_A, got as u8) {
                        bad = Some(got);
                    }
                    bytes += f.len();
                    got += 1;
                });
            }
            forward_kicks();
        }
        let ms = (l.timer.get_counter() - start).to_millis();
        report();
        info!(
            "sent {=usize}, B received {=usize} ({=usize} bytes) in {=u64} ms, first bad: {=?}",
            sent, got, bytes, ms, bad
        );
        assert_eq!(bad, None, "frame corrupt, lost or out of order");
        assert_eq!(got, COUNT, "frames lost");
        assert_eq!(STATS_A.errors.load(Ordering::Relaxed), 0, "A driver errors");
        assert_eq!(STATS_B.errors.load(Ordering::Relaxed), 0, "B driver errors");
    }
}
