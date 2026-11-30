//! Board support shared by the bring-up binary (`src/main.rs`) and the on-target test suites
//! (`tests/`): one Raspberry Pi Pico 2 (RP2350) driving two LAN8651s, joined by a twisted pair.
//!
//! | LAN8651 | Chip A (SPI1) | Chip B (SPI0) | Notes |
//! |---------|---------------|---------------|-------|
//! | SCLK    | GPIO10        | GPIO2         | SPI SCK |
//! | SDI     | GPIO11        | GPIO3         | SPI TX (MOSI) |
//! | SDO     | GPIO12        | GPIO4         | SPI RX (MISO) |
//! | CS_N    | GPIO13        | GPIO5         | plain GPIO, driven by `ExclusiveDevice` |
//! | IRQ_N   | GPIO14        | GPIO6         | input, pull-up |
//! | RESET_N | GPIO15        | GPIO7         | output |

#![no_std]

use core::sync::atomic::{AtomicBool, Ordering};

use embedded_hal::delay::DelayNs;
use embedded_hal::digital::{InputPin, OutputPin};
use embedded_hal::spi::SpiDevice;
use embedded_hal_bus::spi::ExclusiveDevice;
use rp235x_hal::{
    self as hal, Clock,
    fugit::{HertzU32, RateExtU32},
    gpio::{self, PinState, bank0},
    pac,
};

pub use hermes_tc6;
use hermes_tc6::embedded_io_implementation::EmbeddedHalImplementation;
use hermes_tc6::tc6_driver::{
    self, HermesStorage, RegisterError, ServiceSignal, TC6HighPrio, TC6LowPrio,
};
use hermes_tc6::tc6_footer::ReceiveFooter;
use hermes_tc6::tc6_header::{ControlHeader, TransmitHeader};
use hermes_tc6::tc6_interface::Tc6Interface;

/// Tell the RP2350 boot ROM about our application. Lives here so every binary linking this
/// crate (the demo and each test binary) gets it.
#[unsafe(link_section = ".start_block")]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();

/// Pico 2 crystal.
pub const XTAL_FREQ_HZ: u32 = 12_000_000;
/// Default SPI clock. Low for logic-analyzer-friendly bring-up; the LAN8651 is rated for 25 MHz.
pub const SPI_HZ: u32 = 1_000_000;

/// Receive ring bytes per chip. Holds about 4 full-size frames, or many more small ones (each
/// frame takes its own length + 6 bytes), on top of the worst-case grant the driver keeps open.
pub const RX_N: usize = 8192;
/// Transmit ring bytes per chip (frames are padded to whole 64-byte chunks + 6 bytes).
pub const TX_N: usize = 8192;

pub type SpiBus = hal::Spi<
    hal::spi::Enabled,
    pac::SPI1,
    (
        gpio::Pin<bank0::Gpio11, gpio::FunctionSpi, gpio::PullDown>,
        gpio::Pin<bank0::Gpio12, gpio::FunctionSpi, gpio::PullDown>,
        gpio::Pin<bank0::Gpio10, gpio::FunctionSpi, gpio::PullDown>,
    ),
>;
pub type CsPin = gpio::Pin<bank0::Gpio13, gpio::FunctionSioOutput, gpio::PullDown>;
pub type Timer = hal::Timer<hal::timer::CopyableTimer0>;
pub type Spi = ExclusiveDevice<SpiBus, CsPin, Timer>;
pub type Iface = EmbeddedHalImplementation<Spi>;
pub type SpiBusB = hal::Spi<
    hal::spi::Enabled,
    pac::SPI0,
    (
        gpio::Pin<bank0::Gpio3, gpio::FunctionSpi, gpio::PullDown>,
        gpio::Pin<bank0::Gpio4, gpio::FunctionSpi, gpio::PullDown>,
        gpio::Pin<bank0::Gpio2, gpio::FunctionSpi, gpio::PullDown>,
    ),
>;
pub type CsPinB = gpio::Pin<bank0::Gpio5, gpio::FunctionSioOutput, gpio::PullDown>;
pub type SpiB = ExclusiveDevice<SpiBusB, CsPinB, Timer>;
pub type IfaceB = EmbeddedHalImplementation<SpiB>;

/// The high-priority driver half over transport `T`.
pub type Driver<T> = TC6HighPrio<'static, T, RX_N, TX_N>;
pub type Hi = Driver<Iface>;
pub type HiB = Driver<IfaceB>;
pub type Lo = TC6LowPrio<'static, FlagSignal, RX_N, TX_N>;

/// Run the same early fixups `#[rp235x_hal::entry]` does: release all SIO spinlocks (a probe
/// reset can leave the critical-section lock held) and enable the coprocessors. Binaries using
/// `#[hal::entry]` get this for free; the embedded-test harness owns `main`, so its setup hook
/// must call this before anything takes a critical section (defmt-rtt does).
///
/// # Safety
/// Call once, first thing after reset, single core.
pub unsafe fn early_init() {
    const SIO_BASE: u32 = 0xd000_0000;
    const SPINLOCK0_PTR: *mut u32 = (SIO_BASE + 0x100) as *mut u32;
    for i in 0..32 {
        unsafe { SPINLOCK0_PTR.wrapping_add(i).write_volatile(1) };
    }
    const SCB_CPACR_PTR: *mut u32 = 0xE000_ED88 as *mut u32;
    let mut cpacr = unsafe { SCB_CPACR_PTR.read_volatile() };
    cpacr |= 0b11 << (4 * 2);
    cpacr |= 0b11;
    unsafe { SCB_CPACR_PTR.write_volatile(cpacr) };
    core::sync::atomic::compiler_fence(Ordering::SeqCst);
}

pub type ResetPin = gpio::Pin<bank0::Gpio15, gpio::FunctionSioOutput, gpio::PullDown>;
pub type IrqPin = gpio::Pin<bank0::Gpio14, gpio::FunctionSioInput, gpio::PullUp>;
pub type ResetPinB = gpio::Pin<bank0::Gpio7, gpio::FunctionSioOutput, gpio::PullDown>;
pub type IrqPinB = gpio::Pin<bank0::Gpio6, gpio::FunctionSioInput, gpio::PullUp>;

/// The non-SPI MAC-PHY lines plus a timer. Defaults to chip A's pins.
pub struct Ctl<R = ResetPin, I = IrqPin> {
    pub reset_n: R,
    pub irq_n: I,
    pub timer: Timer,
    pub peri_hz: HertzU32,
}
pub type CtlB = Ctl<ResetPinB, IrqPinB>;

impl<R: OutputPin, I: InputPin> Ctl<R, I> {
    /// Pulse RESET_N low for 10 ms, then wait 10 ms for the chip to come out of reset.
    pub fn hw_reset(&mut self) {
        self.reset_n.set_low().unwrap();
        self.timer.delay_ms(10);
        self.reset_n.set_high().unwrap();
        self.timer.delay_ms(10);
    }

    /// `true` while IRQ_N is low.
    pub fn irq_asserted(&mut self) -> bool {
        self.irq_n.is_low().unwrap()
    }

    /// Busy-wait until IRQ_N reaches `asserted`, up to `timeout_ms`. Returns whether it did.
    pub fn wait_irq(&mut self, asserted: bool, timeout_ms: u32) -> bool {
        for _ in 0..timeout_ms * 10 {
            if self.irq_asserted() == asserted {
                return true;
            }
            self.timer.delay_us(100);
        }
        self.irq_asserted() == asserted
    }

    pub fn delay_ms(&mut self, ms: u32) {
        self.timer.delay_ms(ms);
    }
}

/// Everything for both chips, as returned by [`init_both`].
pub struct Boards {
    pub a: Iface,
    pub ctl_a: Ctl,
    pub b: IfaceB,
    pub ctl_b: CtlB,
}

/// Bring up clocks, pins and both SPI buses (mode 0, [`SPI_HZ`]). Both RESET_N lines are left
/// **deasserted** (high); call [`Ctl::hw_reset`] to get a chip into a known state.
///
/// Panics if called twice in one boot (takes the PAC peripherals).
pub fn init_both() -> Boards {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = hal::clocks::init_clocks_and_plls(
        XTAL_FREQ_HZ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .unwrap();
    let timer = hal::Timer::new_timer0(pac.TIMER0, &mut pac.RESETS, &clocks);

    let sio = hal::Sio::new(pac.SIO);
    let pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );
    let peri_hz = clocks.peripheral_clock.freq();

    let reset_n = pins.gpio15.into_push_pull_output_in_state(PinState::High);
    let irq_n = pins.gpio14.into_pull_up_input();
    let cs_n = pins.gpio13.into_push_pull_output_in_state(PinState::High);
    let sclk = pins.gpio10.into_function::<gpio::FunctionSpi>();
    let mosi = pins.gpio11.into_function::<gpio::FunctionSpi>();
    let miso = pins.gpio12.into_function::<gpio::FunctionSpi>();
    let spi = hal::spi::Spi::<_, _, _, 8>::new(pac.SPI1, (mosi, miso, sclk)).init(
        &mut pac.RESETS,
        peri_hz,
        SPI_HZ.Hz(),
        embedded_hal::spi::MODE_0,
    );

    let reset_n_b = pins.gpio7.into_push_pull_output_in_state(PinState::High);
    let irq_n_b = pins.gpio6.into_pull_up_input();
    let cs_n_b = pins.gpio5.into_push_pull_output_in_state(PinState::High);
    let sclk_b = pins.gpio2.into_function::<gpio::FunctionSpi>();
    let mosi_b = pins.gpio3.into_function::<gpio::FunctionSpi>();
    let miso_b = pins.gpio4.into_function::<gpio::FunctionSpi>();
    let spi_b = hal::spi::Spi::<_, _, _, 8>::new(pac.SPI0, (mosi_b, miso_b, sclk_b)).init(
        &mut pac.RESETS,
        peri_hz,
        SPI_HZ.Hz(),
        embedded_hal::spi::MODE_0,
    );

    Boards {
        a: EmbeddedHalImplementation::new(ExclusiveDevice::new(spi, cs_n, timer).unwrap()),
        ctl_a: Ctl {
            reset_n,
            irq_n,
            timer,
            peri_hz,
        },
        b: EmbeddedHalImplementation::new(ExclusiveDevice::new(spi_b, cs_n_b, timer).unwrap()),
        ctl_b: Ctl {
            reset_n: reset_n_b,
            irq_n: irq_n_b,
            timer,
            peri_hz,
        },
    }
}

/// Chip A only. Chip B is held in reset so it stays silent on the cable: it keeps its
/// configuration across an MCU reset, and a leftover PLCA coordinator would send BEACONs at A.
pub fn init() -> (Iface, Ctl) {
    let mut boards = init_both();
    boards.ctl_b.reset_n.set_low().unwrap();
    (boards.a, boards.ctl_a)
}

/// Change the SPI clock. Returns the rate actually achieved (an integer division of `peri_hz`).
pub fn set_spi_hz(iface: &mut Iface, peri_hz: HertzU32, hz: u32) -> u32 {
    iface
        .inner_mut()
        .bus_mut()
        .set_baudrate(peri_hz, hz.Hz())
        .to_Hz()
}

/// [`set_spi_hz`] for chip B.
pub fn set_spi_hz_b(iface: &mut IfaceB, peri_hz: HertzU32, hz: u32) -> u32 {
    iface
        .inner_mut()
        .bus_mut()
        .set_baudrate(peri_hz, hz.Hz())
        .to_Hz()
}

/// Polling service signal: [`TC6LowPrio`] sets the flag (a frame was queued, or receive-ring space
/// the driver was stalled on was freed); whoever services the chip sees it (see
/// [`take_tx_pending`]) and calls `on_interrupt`.
pub struct FlagSignal(&'static AtomicBool);
static TX_PENDING: AtomicBool = AtomicBool::new(false);
static TX_PENDING_B: AtomicBool = AtomicBool::new(false);
impl ServiceSignal for FlagSignal {
    fn signal(&self) {
        self.0.store(true, Ordering::Release);
    }
}
/// Consume the flag set by chip A's [`FlagSignal`].
pub fn take_tx_pending() -> bool {
    TX_PENDING.swap(false, Ordering::Acquire)
}
/// Consume the flag set by chip B's [`FlagSignal`].
pub fn take_tx_pending_b() -> bool {
    TX_PENDING_B.swap(false, Ordering::Acquire)
}

/// `'static` frame storage for one driver instance. Each expansion owns its own static and can
/// run once per boot.
macro_rules! driver_storage {
    () => {{
        static mut STORAGE: HermesStorage<RX_N, TX_N> = HermesStorage::new();
        static TAKEN: AtomicBool = AtomicBool::new(false);

        assert!(
            !TAKEN.swap(true, Ordering::AcqRel),
            "driver for this chip taken twice in one boot"
        );
        // SAFETY: guarded by TAKEN, so the static is borrowed exactly once per boot.
        unsafe { &mut *(&raw mut STORAGE) }
    }};
}

/// Hand chip A's frame storage to its driver and return the **unconfigured** pair (run
/// `hi.configure(..)` next).
///
/// The storage is a `'static` singleton, so this works once per boot; a second call panics.
/// The test harness resets the MCU before every test, so each test may call it.
pub fn take_driver(iface: Iface) -> (Hi, Lo) {
    tc6_driver::split(iface, driver_storage!(), FlagSignal(&TX_PENDING))
}

/// [`take_driver`] for chip B.
pub fn take_driver_b(iface: IfaceB) -> (HiB, Lo) {
    tc6_driver::split(iface, driver_storage!(), FlagSignal(&TX_PENDING_B))
}

/// LAN865x MAC registers (MMS 1). These are Microchip-specific, not part of TC6, and the driver
/// doesn't touch them yet. Addresses and bits come from the Linux `lan865x` driver; check them
/// against the LAN8650/1 datasheet before relying on them.
pub mod lan865x {
    /// MAC network control register.
    pub const MAC_NCR: u16 = 0x0000;
    pub const NCR_RXEN: u32 = 1 << 2;
    pub const NCR_TXEN: u32 = 1 << 3;
    /// MAC network configuration register.
    pub const MAC_NCFG: u16 = 0x0001;
    /// Copy all frames (promiscuous).
    pub const NCFG_CAF: u32 = 1 << 4;
    /// Discard the receive FCS: frames reach the host without their 4-byte FCS. Bit 17, as in the
    /// Cadence GEM the LAN865x MAC resembles; confirmed on LAN8651 silicon (2026-11-30). With it
    /// clear (the reset value) every received frame carries its FCS.
    pub const NCFG_RFCS: u32 = 1 << 17;
}

/// Turn on the LAN865x MAC's transmitter and receiver (read-modify-write of `MAC_NCR`), have it
/// strip the receive FCS (`MAC_NCFG.RFCS`, smoltcp expects frames without it), and optionally
/// enable promiscuous receive. Returns `(NCR, NCFG)` as read before the change.
pub fn enable_mac<T: Tc6Interface>(
    hi: &mut Driver<T>,
    promiscuous: bool,
) -> Result<(u32, u32), RegisterError<T::Error>> {
    use hermes_tc6::registers::mms;
    let ncr = hi.read_register(mms::MAC, lan865x::MAC_NCR)?;
    let ncfg = hi.read_register(mms::MAC, lan865x::MAC_NCFG)?;
    let mut new_ncfg = ncfg | lan865x::NCFG_RFCS;
    if promiscuous {
        new_ncfg |= lan865x::NCFG_CAF;
    }
    hi.write_register(mms::MAC, lan865x::MAC_NCFG, new_ncfg)?;
    hi.write_register(
        mms::MAC,
        lan865x::MAC_NCR,
        ncr | lan865x::NCR_TXEN | lan865x::NCR_RXEN,
    )?;
    Ok((ncr, ncfg))
}

/// Raw SPI access that bypasses the driver - for checking the wire format against silicon and
/// for deliberately malformed transactions. Only use while the driver is idle.
pub mod raw {
    use super::*;

    /// Result of a raw control transaction.
    pub struct Control {
        /// MISO bytes `[4..8)`: the header as echoed by the MAC-PHY.
        pub echoed: ControlHeader,
        /// MISO words after the echoed header: read data, or echoed write data.
        pub values: heapless::Vec<u32, 8>,
    }

    /// One full-duplex transfer with CS_N held for its whole length.
    pub fn transfer<S: SpiDevice>(spi: &mut S, tx: &[u8], rx: &mut [u8]) {
        spi.transfer(rx, tx).unwrap();
    }

    /// Run a control transaction with an arbitrary (possibly corrupt) `header`. `count` words
    /// are clocked after the header (`write_data` for a write, zeros for a read).
    pub fn control_with_header<S: SpiDevice>(
        spi: &mut S,
        header: ControlHeader,
        count: usize,
        write_data: &[u32],
    ) -> Control {
        assert!((1..=8).contains(&count));
        let len = 4 * (count + 2);
        let mut tx = [0u8; 40];
        let mut rx = [0u8; 40];
        tx[..4].copy_from_slice(&header.raw().to_be_bytes());
        for (i, w) in write_data.iter().take(count).enumerate() {
            tx[4 + 4 * i..8 + 4 * i].copy_from_slice(&w.to_be_bytes());
        }
        transfer(spi, &tx[..len], &mut rx[..len]);
        let word = |i: usize| u32::from_be_bytes(rx[i..i + 4].try_into().unwrap());
        let mut values = heapless::Vec::new();
        for i in 0..count {
            values.push(word(8 + 4 * i)).unwrap();
        }
        Control {
            echoed: ControlHeader::from_raw(word(4)),
            values,
        }
    }

    /// A well-formed control header (DNC = 0, AID = 0, correct parity).
    pub fn header(write: bool, mms: u8, addr: u16, count: usize) -> ControlHeader {
        ControlHeader::new()
            .with_wnr(write)
            .with_mms(mms)
            .with_addr(addr)
            .with_len((count - 1) as u8)
            .with_correct_parity()
    }

    pub fn read<S: SpiDevice>(spi: &mut S, mms: u8, addr: u16) -> Control {
        control_with_header(spi, header(false, mms, addr, 1), 1, &[])
    }

    pub fn write<S: SpiDevice>(spi: &mut S, mms: u8, addr: u16, value: u32) -> Control {
        control_with_header(spi, header(true, mms, addr, 1), 1, &[value])
    }

    /// Send one data chunk (`header` as given, 64-byte `payload`) and return the receive footer
    /// plus the 64 receive payload bytes clocked out alongside it.
    pub fn data_chunk<S: SpiDevice>(
        spi: &mut S,
        header: TransmitHeader,
        payload: &[u8; 64],
    ) -> (ReceiveFooter, [u8; 64]) {
        let mut tx = [0u8; 68];
        let mut rx = [0u8; 68];
        tx[..4].copy_from_slice(&header.raw().to_be_bytes());
        tx[4..].copy_from_slice(payload);
        transfer(spi, &tx, &mut rx);
        let footer = ReceiveFooter::from_raw(u32::from_be_bytes(rx[64..68].try_into().unwrap()));
        let mut data = [0u8; 64];
        data.copy_from_slice(&rx[..64]);
        (footer, data)
    }

    /// An empty data chunk: DNC = 1, no transmit data, receive allowed.
    pub fn empty_chunk_header() -> TransmitHeader {
        TransmitHeader::new().with_dnc(true).with_correct_parity()
    }
}

/// Test frames shared by the frame-transfer suites (`tests/frames.rs`, `tests/irq.rs`):
/// broadcast, IEEE local experimental EtherType, payload derived from a sequence number.
pub mod test_frame {
    /// IEEE 802 local experimental EtherType.
    pub const ETHERTYPE: u16 = 0x88B5;
    pub const MAC_A: [u8; 6] = [0x02, 0, 0, 0, 0, 0x0A];
    pub const MAC_B: [u8; 6] = [0x02, 0, 0, 0, 0, 0x0B];
    /// Minimum Ethernet frame without FCS (the MAC appends it).
    pub const MIN_LEN: usize = 60;
    /// Maximum Ethernet frame without FCS.
    pub const MAX_LEN: usize = 1514;

    /// Fill `buf` with a broadcast test frame from `src`; the payload depends on `seq`.
    pub fn build(buf: &mut [u8], src: [u8; 6], seq: u8) {
        buf[0..6].fill(0xFF);
        buf[6..12].copy_from_slice(&src);
        buf[12..14].copy_from_slice(&ETHERTYPE.to_be_bytes());
        for (i, b) in buf[14..].iter_mut().enumerate() {
            *b = (i as u8).wrapping_mul(7).wrapping_add(seq);
        }
    }

    /// Is `got` the frame `build(len, src, seq)` would make? The sending MAC pads a frame under 60
    /// bytes to 60, so `got` must be exactly `max(len, 60)` bytes. The receive FCS must be gone
    /// ([`enable_mac`](crate::enable_mac) strips it): a frame with 4 extra bytes fails.
    pub fn matches(got: &[u8], len: usize, src: [u8; 6], seq: u8) -> bool {
        let mut want = [0u8; MAX_LEN];
        build(&mut want[..len], src, seq);
        if got.len() != len.max(MIN_LEN) {
            defmt::warn!(
                "length {=usize}, want {=usize} (4 extra = FCS not stripped)",
                got.len(),
                len.max(MIN_LEN)
            );
            return false;
        }
        match got[..len]
            .iter()
            .zip(&want[..len])
            .position(|(g, w)| g != w)
        {
            None => true,
            Some(i) => {
                defmt::warn!(
                    "first mismatch at byte {=usize}: got {=u8:#04x}, want {=u8:#04x}",
                    i,
                    got[i],
                    want[i]
                );
                false
            }
        }
    }
}

/// Interrupt-driven servicing of both chips, the way an application runs the driver: the
/// high-priority halves live in statics and only ever run from `IO_IRQ_BANK0`.
///
/// - Each chip's IRQ_N raises `IO_IRQ_BANK0` on a falling edge; the handler calls
///   `on_interrupt()` for that chip.
/// - The service signal ([`FlagSignal`]: a frame was queued, or receive-ring space the driver
///   was stalled on was freed) becomes a "kick": [`forward_kicks`](irq_driven::forward_kicks),
///   called from thread mode, pends the handler, which then calls `on_interrupt()`.
/// - `Service::CallAgain` makes the handler re-pend itself for that chip.
/// - Thread mode only touches the smoltcp halves ([`Lo`]).
///
/// Each binary using this defines the vector itself and forwards to [`on_io_irq`]:
///
/// ```ignore
/// #[rp235x_hal::pac::interrupt]
/// fn IO_IRQ_BANK0() {
///     pico2_bringup::irq_driven::on_io_irq();
/// }
/// ```
///
/// TC6 IRQ_N only (re-)asserts on a transition (spec 7.7), so a handler exit with IRQ_N still
/// low means no new edge is coming for that assertion; [`Stats::left_asserted`] counts those.
///
/// [`on_io_irq`]: irq_driven::on_io_irq
/// [`Stats::left_asserted`]: irq_driven::Stats::left_asserted
pub mod irq_driven {
    use super::*;
    use core::cell::RefCell;
    use core::sync::atomic::AtomicU32;
    use cortex_m::peripheral::NVIC;
    use critical_section::Mutex;
    use hermes_tc6::registers::{addr, mms};
    use hermes_tc6::tc6_driver::{Config, Service};
    use rp235x_hal::gpio::Interrupt::EdgeLow;

    static CHIP_A: Mutex<RefCell<Option<(Hi, IrqPin)>>> = Mutex::new(RefCell::new(None));
    static CHIP_B: Mutex<RefCell<Option<(HiB, IrqPinB)>>> = Mutex::new(RefCell::new(None));

    /// Thread mode has seen the chip's service signal; the handler should run `on_interrupt()`.
    static KICK_A: AtomicBool = AtomicBool::new(false);
    static KICK_B: AtomicBool = AtomicBool::new(false);

    /// The last `on_interrupt()` returned `CallAgain`: run it again even without an edge or kick.
    static AGAIN_A: AtomicBool = AtomicBool::new(false);
    static AGAIN_B: AtomicBool = AtomicBool::new(false);

    /// What the interrupt handler did for one chip.
    pub struct Stats {
        /// Falling edges on IRQ_N that reached the handler.
        pub edges: AtomicU32,
        /// Service-signal kicks handled.
        pub kicks: AtomicU32,
        /// `on_interrupt()` calls that returned `CallAgain`.
        pub call_again: AtomicU32,
        /// Handler exits with IRQ_N still low (no new edge is coming for that assertion).
        pub left_asserted: AtomicU32,
        /// Driver calls that returned `Err`.
        pub errors: AtomicU32,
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

        pub fn get(c: &AtomicU32) -> u32 {
            c.load(Ordering::Relaxed)
        }
    }

    pub static STATS_A: Stats = Stats::new();
    pub static STATS_B: Stats = Stats::new();

    /// `Config::chunks_per_call` for both chips (see `bring_up`).
    pub const CHUNKS_PER_CALL: u32 = 8;

    /// Peripheral clock, saved by [`start`] for [`set_spi`].
    static PERI_HZ: AtomicU32 = AtomicU32::new(0);

    /// The smoltcp halves and a timer, as handed back by [`start`].
    pub struct Link {
        pub lo_a: Lo,
        pub lo_b: Lo,
        pub timer: Timer,
    }

    /// Reset and bring up both chips (polled), set the SPI clock to `spi_hz`, then hand the
    /// high-priority halves to the interrupt handler and unmask it. Once per boot.
    pub fn start(spi_hz: u32) -> Link {
        let mut b = init_both();
        b.ctl_a.hw_reset();
        b.ctl_b.hw_reset();
        let peri_hz = b.ctl_a.peri_hz;
        PERI_HZ.store(peri_hz.to_Hz(), Ordering::Relaxed);
        let (mut hi_a, lo_a) = take_driver(b.a);
        let (mut hi_b, lo_b) = take_driver_b(b.b);
        bring_up(&mut hi_a, "A");
        bring_up(&mut hi_b, "B");
        if spi_hz != SPI_HZ {
            let got_a = set_spi_hz(hi_a.interface_mut(), peri_hz, spi_hz);
            let got_b = set_spi_hz_b(hi_b.interface_mut(), peri_hz, spi_hz);
            defmt::info!("SPI clock: A {=u32} Hz, B {=u32} Hz", got_a, got_b);
        }

        let mut irq_a = b.ctl_a.irq_n;
        let mut irq_b = b.ctl_b.irq_n;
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

    /// `configure()`, enable the MAC (promiscuous, FCS stripped), and release the post-reset
    /// IRQ_N, all polled before the interrupt is enabled.
    fn bring_up<T: Tc6Interface<Error: core::fmt::Debug>>(hi: &mut Driver<T>, name: &str) {
        // One handler services both chips, so keep each call short: while it drains one chip
        // the other's receive buffer (~48 chunks on the LAN8651) must not overflow. With the
        // default 64, sustained traffic lost frames to RXBOE (2026-11-30).
        let cfg = Config {
            chunks_per_call: CHUNKS_PER_CALL,
            ..Config::default()
        };
        if let Err(e) = hi.configure(&cfg) {
            defmt::panic!(
                "{=str}: configure() failed: {}",
                name,
                defmt::Debug2Format(&e)
            );
        }
        enable_mac(hi, true).unwrap();
        let ncr = hi.read_register(mms::MAC, lan865x::MAC_NCR).unwrap();
        let both = lan865x::NCR_TXEN | lan865x::NCR_RXEN;
        defmt::assert_eq!(ncr & both, both, "MAC TX/RX enable did not stick");
        let _ = hi.on_interrupt().unwrap();
    }

    /// Run one chip's driver if anything asked for it: an IRQ_N edge, a kick, or a previous
    /// `CallAgain`. On `CallAgain`, re-pend the handler.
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

    /// The body of the `IO_IRQ_BANK0` handler (see the module docs).
    pub fn on_io_irq() {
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

    /// Change both SPI clocks while the handler owns the drivers.
    pub fn set_spi(hz: u32) {
        critical_section::with(|cs| {
            let mut a = CHIP_A.borrow_ref_mut(cs);
            let mut b = CHIP_B.borrow_ref_mut(cs);
            if let (Some((hi_a, _)), Some((hi_b, _))) = (a.as_mut(), b.as_mut()) {
                let peri = PERI_HZ.load(Ordering::Relaxed).Hz();
                let got_a = set_spi_hz(hi_a.interface_mut(), peri, hz);
                let got_b = set_spi_hz_b(hi_b.interface_mut(), peri, hz);
                defmt::info!("SPI clock: A {=u32} Hz, B {=u32} Hz", got_a, got_b);
            }
        });
    }

    /// Turn the service signals into kicks for the handler. Call it from the thread-mode loop.
    pub fn forward_kicks() {
        let mut pend = false;
        if take_tx_pending() {
            KICK_A.store(true, Ordering::Release);
            pend = true;
        }
        if take_tx_pending_b() {
            KICK_B.store(true, Ordering::Release);
            pend = true;
        }
        if pend {
            NVIC::pend(pac::Interrupt::IO_IRQ_BANK0);
        }
    }

    /// Mask the handler, then log its statistics and each chip's STATUS0 / BUFSTS. Returns the
    /// two STATUS0 values (A, B) so a test can assert on them. The drivers stay masked after this.
    pub fn report() -> (Option<u32>, Option<u32>) {
        NVIC::mask(pac::Interrupt::IO_IRQ_BANK0);
        critical_section::with(|cs| {
            let a = CHIP_A
                .borrow_ref_mut(cs)
                .as_mut()
                .and_then(|(hi, pin)| log_chip(hi, pin.is_low().unwrap(), &STATS_A, "A"));
            let b = CHIP_B
                .borrow_ref_mut(cs)
                .as_mut()
                .and_then(|(hi, pin)| log_chip(hi, pin.is_low().unwrap(), &STATS_B, "B"));
            (a, b)
        })
    }

    fn log_chip<T: Tc6Interface>(
        hi: &mut Driver<T>,
        irq_low: bool,
        s: &Stats,
        name: &str,
    ) -> Option<u32> {
        let s0 = hi.read_register(mms::STANDARD, addr::STATUS0).ok();
        let bufsts = hi.read_register(mms::STANDARD, addr::BUFSTS).ok();
        defmt::info!(
            "{=str}: edges={=u32} kicks={=u32} call_again={=u32} left_asserted={=u32} \
             errors={=u32} IRQ_N low now={} STATUS0={=?} BUFSTS={=?} (TXC=[15:8], RCA=[7:0]) \
             exst_pending={}",
            name,
            Stats::get(&s.edges),
            Stats::get(&s.kicks),
            Stats::get(&s.call_again),
            Stats::get(&s.left_asserted),
            Stats::get(&s.errors),
            irq_low,
            s0,
            bufsts,
            hi.extended_status_pending()
        );
        s0
    }
}
