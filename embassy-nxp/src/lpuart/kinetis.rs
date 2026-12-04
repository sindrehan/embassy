//! LPUART driver for Kinetis.
//!
//! All LPUART instances are clocked from the 48 MHz IRC48M through `SIM_SOPT2[PLLFLLSEL]`, which
//! [`init`](crate::init) selects (the 4 MHz fast IRC in VLPR), so baud rates do not depend on the
//! core clock configuration.
//!
//! The async API is interrupt driven: TX refills the FIFO from the `TDRE` interrupt and RX wakes
//! on `RDRF`, one interrupt per received byte. With DMA channels ([`Lpuart::new_with_dma`]) whole
//! buffers move without per-byte interrupts instead. LPUART0 and LPUART1 have 8-byte FIFOs;
//! LPUART2 has a single buffer, so in interrupt mode it only sustains reception at modest baud
//! rates (9600 is safe on the 21 MHz reset clock, 115200 overruns), while with DMA it keeps up.
//! LPUART2 reaches the NVIC through [INTMUX0](crate::intmux), so its handler is bound to
//! `INTMUX0_0`.
//!
//! Pending async reads and queued transmissions prevent deep sleep. An idle receiver does not:
//! keep the executor in WAIT if bytes must be received without a pending read. Cancelling an
//! inherent read may leave a partially filled buffer. Cancelling a write leaves queued bytes to
//! finish transmitting; deep sleep stays blocked until the final stop bit.
//!
//! The `embedded-io-async` traits work on the driver and its split halves. Trait reads return
//! available bytes without filling the buffer and are cancellation-safe. They use interrupts
//! even on DMA drivers; use the inherent `read` for DMA reception of a known-length frame.
//!
//! [`LpuartRx::into_buffered`] keeps receiving into a static ring while application tasks run.
//! Suspend RX and TX before powering down a connected device: suspension retains ownership,
//! drains TX and disconnects the pins. Resume discards stale receive data before reconnecting.
#![macro_use]

use core::cell::RefCell;
use core::future::poll_fn;
use core::marker::PhantomData;
use core::mem::DropGuard;
use core::task::Poll;

use critical_section::Mutex;
use embassy_hal_internal::{Peri, PeripheralType};
use embassy_sync::waitqueue::AtomicWaker;
use embedded_io::ErrorKind;

use crate::dma::{AnyChannel, Channel, MAX_TRANSFER};
use crate::gpio::{Flex, SealedPin};
use crate::interrupt::typelevel::{Binding, Interrupt};
use crate::pac::SIM;
use crate::pac::common::{RW, Reg};
use crate::pac::lpuart::Lpuart as Regs;
use crate::pac::lpuart::regs::{Data, Stat};
use crate::pac::port::regs::Pcr;
use crate::pac::port::vals::Mux;
use crate::{Async, Blocking, Mode};

#[path = "buffered.rs"]
mod buffered;
pub use buffered::BufferedLpuartRx;

/// Write-1-to-clear flags in STAT: LBKDIF, RXEDGIF, IDLE, OR, NF, FE, PF, MA1F, MA2F.
const STAT_W1C: u32 = 0xC01F_C000;

/// Serial error.
#[derive(Debug, Eq, PartialEq, Copy, Clone)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[non_exhaustive]
pub enum Error {
    /// The receive FIFO or software buffer overflowed and data was lost.
    Overrun,
    /// The received character's parity did not match the configuration.
    Parity,
    /// The received character had no valid stop bit (also raised by a break).
    Framing,
    /// The receiver detected noise on the line.
    Noise,
    /// The DMA controller reported an error moving the data.
    Dma,
    /// This half is suspended. Call `resume` before transferring data.
    Suspended,
}

impl embedded_io::Error for Error {
    fn kind(&self) -> ErrorKind {
        match self {
            Error::Overrun => ErrorKind::Other,
            Error::Parity => ErrorKind::InvalidData,
            Error::Framing => ErrorKind::InvalidData,
            Error::Noise => ErrorKind::Other,
            Error::Dma => ErrorKind::Other,
            Error::Suspended => ErrorKind::Other,
        }
    }
}

impl core::fmt::Display for Error {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        core::fmt::Debug::fmt(self, f)
    }
}

impl core::error::Error for Error {}

/// Parity bit.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Parity {
    /// No parity.
    ParityNone,
    /// Even parity.
    ParityEven,
    /// Odd parity.
    ParityOdd,
}

/// Stop bits.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum StopBits {
    /// 1 stop bit.
    Stop1,
    /// 2 stop bits.
    Stop2,
}

/// UART configuration. Frames always carry 8 data bits.
#[non_exhaustive]
#[derive(Clone, Debug)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Config {
    /// Baud rate. `init` panics if the closest achievable rate is more than 3% off.
    pub baudrate: u32,
    /// Stop bits.
    pub stop_bits: StopBits,
    /// Parity bit.
    pub parity: Parity,
    /// Invert the TX pin output.
    pub invert_tx: bool,
    /// Invert the RX pin input.
    pub invert_rx: bool,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            baudrate: 115200,
            stop_bits: StopBits::Stop1,
            parity: Parity::ParityNone,
            invert_tx: false,
            invert_rx: false,
        }
    }
}

/// Per-instance constants.
pub struct Info {
    pub(crate) regs: Regs,
    pub(crate) disable_clock: fn(),
}

/// Per-instance wakers.
pub struct State {
    tx_waker: AtomicWaker,
    rx_waker: AtomicWaker,
    resources: Mutex<RefCell<Resources>>,
}

struct Resources {
    halves: u8,
    tx_guard: Option<crate::power::WakeGuard>,
    rx_buffer: Option<buffered::RxBuffer>,
}

impl State {
    pub const fn new() -> Self {
        Self {
            tx_waker: AtomicWaker::new(),
            rx_waker: AtomicWaker::new(),
            resources: Mutex::new(RefCell::new(Resources {
                halves: 0,
                tx_guard: None,
                rx_buffer: None,
            })),
        }
    }
}

impl Default for State {
    fn default() -> Self {
        Self::new()
    }
}

/// Bidirectional LPUART driver.
///
/// Dropping a half disconnects its pin without disabling the other half. The last half dropped
/// disables the interrupt source and peripheral clock. Teardown waits for the current character;
/// dropping TX also waits for queued bytes to finish transmitting.
pub struct Lpuart<'d, M: Mode> {
    tx: LpuartTx<'d, M>,
    rx: LpuartRx<'d, M>,
}

/// Transmit half of an LPUART.
pub struct LpuartTx<'d, M: Mode> {
    info: &'static Info,
    state: &'static State,
    dma: Option<(Peri<'d, AnyChannel>, u8)>,
    pin: Flex<'d>,
    mux: Mux,
    suspended: bool,
    disable_interrupt: Option<fn()>,
    _phantom: PhantomData<(&'d (), M)>,
}

/// Receive half of an LPUART.
pub struct LpuartRx<'d, M: Mode> {
    info: &'static Info,
    state: &'static State,
    dma: Option<(Peri<'d, AnyChannel>, u8)>,
    pin: Flex<'d>,
    mux: Mux,
    suspended: bool,
    disable_interrupt: Option<fn()>,
    pending_error: Option<Error>,
    _phantom: PhantomData<(&'d (), M)>,
}

/// Oversampling ratio and baud rate modulo divisor for `baudrate` from the `src` clock, picking
/// the pair with the smallest error like the MCUXpresso SDK does. `None` if the error exceeds 3%.
fn baud_divisors(src: u32, baudrate: u32) -> Option<(u8, u16)> {
    let mut best: Option<(u32, u8, u16)> = None;

    for osr in 4..=32u32 {
        let mut sbr = (src / (baudrate * osr)).max(1);
        let rate = |sbr: u32| src / (osr * sbr);
        let mut diff = rate(sbr).abs_diff(baudrate);
        let diff_next = rate(sbr + 1).abs_diff(baudrate);
        if diff_next < diff {
            sbr += 1;
            diff = diff_next;
        }
        // SBR is a 13-bit field.
        if sbr > 0x1FFF {
            continue;
        }
        if best.is_none_or(|(best_diff, _, _)| diff <= best_diff) {
            best = Some((diff, osr as u8, sbr as u16));
        }
    }

    let (diff, osr, sbr) = best?;
    (diff <= baudrate / 100 * 3).then_some((osr, sbr))
}

/// Clock, baud, frame and pin setup shared by all constructors.
fn init<T: Instance>(tx: Option<(Reg<Pcr, RW>, Mux)>, rx: Option<(Reg<Pcr, RW>, Mux)>, config: &Config) {
    let regs = T::info().regs;

    // All LPUARTs share the clock select: the 48 MHz IRC48M through PLLFLLSEL, or the 4 MHz
    // fast IRC in VLPR.
    let source = crate::clocks::lpuart_source();
    critical_section::with(|_| SIM.sopt2().modify(|w| w.set_lpuartsrc(source)));
    T::enable_clock();
    let src = crate::clocks::clocks().lpuart;

    let (osr, sbr) = match baud_divisors(src, config.baudrate) {
        Some(divisors) => divisors,
        None => panic!("LPUART: baud rate {} not achievable within 3%", config.baudrate),
    };

    // Everything off while configuring.
    regs.ctrl().write(|_| {});
    while regs.ctrl().read().te() || regs.ctrl().read().re() {}
    critical_section::with(|cs| {
        let mut resources = T::state().resources.borrow(cs).borrow_mut();
        resources.halves = u8::from(tx.is_some()) + u8::from(rx.is_some());
        resources.tx_guard.take();
        resources.rx_buffer.take();
    });

    regs.baud().write(|w| {
        w.set_osr(osr - 1);
        w.set_sbr(sbr);
        // Sampling on both edges is required for oversampling ratios below 8.
        w.set_bothedge(osr < 8);
        w.set_sbns(config.stop_bits == StopBits::Stop2);
    });

    let mut stat = Stat(STAT_W1C);
    stat.set_rxinv(config.invert_rx);
    regs.stat().write_value(stat);

    regs.fifo().modify(|w| {
        w.set_txfe(true);
        w.set_rxfe(true);
        w.set_txflush(true);
        w.set_rxflush(true);
    });
    // TDRE when the TX FIFO is empty, RDRF as soon as one byte is in the RX FIFO.
    regs.water().write(|w| {
        w.set_txwater(0);
        w.set_rxwater(0);
    });

    if let Some((pcr, mux)) = tx {
        pcr.modify(|w| w.set_mux(mux));
    }
    if let Some((pcr, mux)) = rx {
        pcr.modify(|w| w.set_mux(mux));
    }

    regs.ctrl().write(|w| {
        // With parity the frame grows to 9 bits: 8 data plus the parity bit.
        w.set_m(config.parity != Parity::ParityNone);
        w.set_pe(config.parity != Parity::ParityNone);
        w.set_pt(config.parity == Parity::ParityOdd);
        w.set_txinv(config.invert_tx);
        w.set_te(tx.is_some());
        w.set_re(rx.is_some());
    });
}

/// Clear the write-1-to-clear STAT flags selected by `flags` without disturbing the others.
fn clear_stat(regs: Regs, flags: impl FnOnce(&mut Stat)) {
    let mut mask = Stat(0);
    flags(&mut mask);
    let mut stat = regs.stat().read();
    stat.0 = (stat.0 & !STAT_W1C) | (mask.0 & STAT_W1C);
    regs.stat().write_value(stat);
}

fn tx_fifo_size(regs: Regs) -> u8 {
    match regs.fifo().read().txfifosize().to_bits() {
        0 => 1,
        n => 1 << (n + 1),
    }
}

impl<'d, M: Mode> LpuartTx<'d, M> {
    fn new_inner<T: Instance>(
        pin: Flex<'d>,
        disable_interrupt: Option<fn()>,
        dma: Option<(Peri<'d, AnyChannel>, u8)>,
    ) -> Self {
        Self {
            info: T::info(),
            state: T::state(),
            dma,
            mux: pin.pin.pcr().read().mux(),
            suspended: false,
            pin,
            disable_interrupt,
            _phantom: PhantomData,
        }
    }

    /// Write all bytes, blocking while the FIFO is full.
    ///
    /// On a blocking driver, call [`blocking_flush`](Self::blocking_flush) to release the
    /// transmission's deep-sleep guard once the bytes have left the shift register.
    pub fn blocking_write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        if buffer.is_empty() {
            return Ok(());
        }
        if self.suspended {
            return Err(Error::Suspended);
        }
        let regs = self.info.regs;
        let _wake_guard = crate::power::wake_guard();
        start_write(regs, self.state);
        let size = tx_fifo_size(regs) as usize;
        let mut written = 0;

        while written < buffer.len() {
            while !regs.stat().read().tdre() {}
            let chunk = size.min(buffer.len() - written);
            for &byte in &buffer[written..written + chunk] {
                regs.data().write_value(Data(byte as u32));
            }
            written += chunk;
        }

        finish_write(regs, self.state, self.disable_interrupt.is_some());
        Ok(())
    }

    /// Block until every queued byte has left the shift register.
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        if self.suspended {
            return Ok(());
        }
        while !self.info.regs.stat().read().tc() {}
        critical_section::with(|cs| {
            self.info.regs.ctrl().modify(|w| w.set_tcie(false));
            self.state.resources.borrow(cs).borrow_mut().tx_guard.take();
        });
        Ok(())
    }

    /// Drain queued bytes, disable the transmitter and disconnect its pin and pulls.
    /// Peripheral and pin ownership are retained. Calling this again has no effect.
    pub fn blocking_suspend(&mut self) {
        if self.suspended {
            return;
        }
        self.blocking_flush().unwrap();
        critical_section::with(|_| self.info.regs.ctrl().modify(|w| w.set_te(false)));
        while self.info.regs.ctrl().read().te() {}
        self.pin.set_as_disconnected();
        self.suspended = true;
    }

    /// Reconnect the pin and enable the transmitter. Does nothing unless suspended.
    pub fn resume(&mut self) {
        if self.suspended {
            critical_section::with(|_| {
                self.info.regs.ctrl().modify(|w| w.set_te(true));
                self.pin.pin.pcr().modify(|w| w.set_mux(self.mux));
            });
            self.suspended = false;
        }
    }

    /// Whether the transmitter and its pin are disconnected.
    pub fn is_suspended(&self) -> bool {
        self.suspended
    }
}

impl<'d> LpuartTx<'d, Blocking> {
    /// Create a transmit-only blocking driver.
    pub fn new_blocking<T: Instance>(_peri: Peri<'d, T>, tx: Peri<'d, impl TxPin<T>>, config: Config) -> Self {
        init::<T>(Some((tx.pcr(), tx.alt())), None, &config);
        Self::new_inner::<T>(Flex::new(tx), None, None)
    }
}

impl<'d> LpuartTx<'d, Async> {
    /// Create a transmit-only async driver.
    pub fn new<T: InterruptInstance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>,
        config: Config,
    ) -> Self {
        init::<T>(Some((tx.pcr(), tx.alt())), None, &config);
        enable_interrupt::<T>();
        Self::new_inner::<T>(Flex::new(tx), Some(disable_interrupt::<T>), None)
    }

    /// Create a transmit-only async driver that moves data with a DMA channel.
    pub fn new_with_dma<T: InterruptInstance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>,
        tx_dma: Peri<'d, impl Channel>,
        config: Config,
    ) -> Self {
        init::<T>(Some((tx.pcr(), tx.alt())), None, &config);
        enable_interrupt::<T>();
        Self::new_inner::<T>(
            Flex::new(tx),
            Some(disable_interrupt::<T>),
            Some((tx_dma.into(), T::TX_DMA_REQUEST)),
        )
    }

    /// Write all bytes: through the DMA channel if one was given, otherwise waiting on the TX
    /// FIFO interrupt while it is full.
    pub async fn write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        if buffer.is_empty() {
            return Ok(());
        }
        if self.suspended {
            return Err(Error::Suspended);
        }
        let regs = self.info.regs;
        let state = self.state;
        let _wake_guard = crate::power::wake_guard();
        start_write(regs, state);
        let _on_drop = DropGuard::new((), move |()| finish_write(regs, state, true));

        if let Some((channel, request)) = &mut self.dma {
            critical_section::with(|_| regs.baud().modify(|w| w.set_tdmae(true)));
            for chunk in buffer.chunks(MAX_TRANSFER) {
                let transfer =
                    unsafe { crate::dma::write(channel.reborrow(), *request, chunk, regs.data().as_ptr() as *mut u8) };
                transfer.await.map_err(|_| Error::Dma)?;
            }
            return Ok(());
        }

        let size = tx_fifo_size(regs);
        let mut written = 0;

        while written < buffer.len() {
            while written < buffer.len() && regs.water().read().txcount() < size {
                regs.data().write_value(Data(buffer[written] as u32));
                written += 1;
            }
            if written == buffer.len() {
                break;
            }

            poll_fn(|cx| {
                self.state.tx_waker.register(cx.waker());
                if regs.stat().read().tdre() {
                    Poll::Ready(())
                } else {
                    // TDRE is level sensitive, so a FIFO that drained between the check and the
                    // arm still raises the interrupt right away. The handler masks it again.
                    critical_section::with(|_| regs.ctrl().modify(|w| w.set_tie(true)));
                    Poll::Pending
                }
            })
            .await;
        }

        Ok(())
    }

    /// Wait until every queued byte has left the shift register.
    pub async fn flush(&mut self) -> Result<(), Error> {
        if self.suspended {
            return Ok(());
        }
        let regs = self.info.regs;
        let state = self.state;
        let _wake_guard = crate::power::wake_guard();
        let _on_drop = DropGuard::new((), move |()| finish_write(regs, state, true));
        poll_fn(|cx| {
            self.state.tx_waker.register(cx.waker());
            if regs.stat().read().tc() {
                Poll::Ready(())
            } else {
                critical_section::with(|_| regs.ctrl().modify(|w| w.set_tcie(true)));
                Poll::Pending
            }
        })
        .await;
        Ok(())
    }

    /// Drain queued bytes asynchronously, then disconnect TX. Cancelling while waiting leaves
    /// TX enabled; queued bytes still finish transmitting.
    pub async fn suspend(&mut self) {
        self.flush().await.unwrap();
        self.blocking_suspend();
    }
}

impl<'d, M: Mode> LpuartRx<'d, M> {
    fn new_inner<T: Instance>(
        pin: Flex<'d>,
        disable_interrupt: Option<fn()>,
        dma: Option<(Peri<'d, AnyChannel>, u8)>,
    ) -> Self {
        Self {
            info: T::info(),
            state: T::state(),
            dma,
            mux: pin.pin.pcr().read().mux(),
            suspended: false,
            pin,
            disable_interrupt,
            pending_error: None,
            _phantom: PhantomData,
        }
    }

    /// One byte from the FIFO if there is one, or a pending error.
    fn try_read_byte(&mut self) -> Option<Result<u8, Error>> {
        if self.suspended {
            return Some(Err(Error::Suspended));
        }
        if let Some(error) = self.pending_error.take() {
            return Some(Err(error));
        }
        let regs = self.info.regs;

        if regs.stat().read().or() {
            clear_stat(regs, |s| s.set_or(true));
            return Some(Err(Error::Overrun));
        }
        if regs.water().read().rxcount() == 0 {
            return None;
        }

        // The error flags travel with each character through the FIFO.
        let data = regs.data().read();
        let error = if data.fretsc() {
            Some(Error::Framing)
        } else if data.paritye() {
            Some(Error::Parity)
        } else if data.noisy() {
            Some(Error::Noise)
        } else {
            None
        };
        if error.is_some() {
            clear_stat(regs, |s| {
                s.set_fe(true);
                s.set_pf(true);
                s.set_nf(true);
            });
        }

        Some(match error {
            Some(e) => Err(e),
            None => Ok(data.0 as u8),
        })
    }

    fn read_available(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        let mut n = 0;
        while n < buf.len() {
            match self.try_read_byte() {
                Some(Ok(byte)) => {
                    buf[n] = byte;
                    n += 1;
                }
                Some(Err(error)) if n == 0 => return Err(error),
                Some(Err(error)) => {
                    // Return already consumed bytes, then report the error on the next read.
                    self.pending_error = Some(error);
                    break;
                }
                None => break,
            }
        }
        Ok(n)
    }

    /// Fill the buffer, blocking until every byte has arrived.
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        for slot in buffer {
            *slot = loop {
                if let Some(byte) = self.try_read_byte() {
                    break byte?;
                }
            };
        }
        Ok(())
    }

    /// Disable reception and disconnect RX and its pulls, retaining ownership.
    ///
    /// Drop any pending read future first. Its cancellation stops DMA and interrupt requests.
    /// This call may wait for the current character to finish. Unread data is discarded.
    pub fn suspend(&mut self) {
        if self.suspended {
            return;
        }
        stop_read(self.info.regs);
        critical_section::with(|_| self.info.regs.ctrl().modify(|w| w.set_re(false)));
        while self.info.regs.ctrl().read().re() {}
        self.pin.set_as_disconnected();
        self.pending_error = None;
        self.suspended = true;
    }

    /// Discard stale data/errors, reconnect RX and enable reception.
    /// Does nothing unless suspended.
    pub fn resume(&mut self) {
        if self.suspended {
            critical_section::with(|_| {
                discard_rx(self.info.regs);
                self.pin.pin.pcr().modify(|w| w.set_mux(self.mux));
                self.info.regs.ctrl().modify(|w| w.set_re(true));
            });
            self.pending_error = None;
            self.suspended = false;
        }
    }

    /// Whether the receiver and its pin are disconnected.
    pub fn is_suspended(&self) -> bool {
        self.suspended
    }
}

impl<'d> LpuartRx<'d, Blocking> {
    /// Create a receive-only blocking driver.
    pub fn new_blocking<T: Instance>(_peri: Peri<'d, T>, rx: Peri<'d, impl RxPin<T>>, config: Config) -> Self {
        init::<T>(None, Some((rx.pcr(), rx.alt())), &config);
        Self::new_inner::<T>(Flex::new(rx), None, None)
    }
}

impl<'d> LpuartRx<'d, Async> {
    /// Create a receive-only async driver.
    pub fn new<T: InterruptInstance>(
        _peri: Peri<'d, T>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>,
        config: Config,
    ) -> Self {
        init::<T>(None, Some((rx.pcr(), rx.alt())), &config);
        enable_interrupt::<T>();
        Self::new_inner::<T>(Flex::new(rx), Some(disable_interrupt::<T>), None)
    }

    /// Create a receive-only async driver that moves data with a DMA channel.
    pub fn new_with_dma<T: InterruptInstance>(
        _peri: Peri<'d, T>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>,
        rx_dma: Peri<'d, impl Channel>,
        config: Config,
    ) -> Self {
        init::<T>(None, Some((rx.pcr(), rx.alt())), &config);
        enable_interrupt::<T>();
        Self::new_inner::<T>(
            Flex::new(rx),
            Some(disable_interrupt::<T>),
            Some((rx_dma.into(), T::RX_DMA_REQUEST)),
        )
    }

    /// Fill the buffer: through the DMA channel if one was given, otherwise waiting on the RX
    /// interrupt for each byte. With DMA the per-character error flags are not available, so
    /// receive errors are reported from the status register once the buffer is full.
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        if buffer.is_empty() {
            return Ok(());
        }
        if self.suspended {
            return Err(Error::Suspended);
        }
        if let Some(error) = self.pending_error.take() {
            return Err(error);
        }
        let regs = self.info.regs;
        let _wake_guard = crate::power::wake_guard();
        let _on_drop = DropGuard::new((), move |()| stop_read(regs));

        if let Some((channel, request)) = &mut self.dma {
            clear_stat(regs, |s| {
                s.set_or(true);
                s.set_fe(true);
                s.set_pf(true);
                s.set_nf(true);
            });
            critical_section::with(|_| regs.baud().modify(|w| w.set_rdmae(true)));
            for chunk in buffer.chunks_mut(MAX_TRANSFER) {
                let transfer =
                    unsafe { crate::dma::read(channel.reborrow(), *request, regs.data().as_ptr() as *const u8, chunk) };
                transfer.await.map_err(|_| Error::Dma)?;
            }
            stop_read(regs);
            let stat = regs.stat().read();
            let error = if stat.or() {
                Some(Error::Overrun)
            } else if stat.fe() {
                Some(Error::Framing)
            } else if stat.pf() {
                Some(Error::Parity)
            } else if stat.nf() {
                Some(Error::Noise)
            } else {
                None
            };
            if let Some(e) = error {
                clear_stat(regs, |s| {
                    s.set_or(true);
                    s.set_fe(true);
                    s.set_pf(true);
                    s.set_nf(true);
                });
                return Err(e);
            }
            return Ok(());
        }

        let mut filled = 0;

        while filled < buffer.len() {
            if let Some(byte) = self.try_read_byte() {
                buffer[filled] = byte?;
                filled += 1;
                continue;
            }

            poll_fn(|cx| {
                self.state.rx_waker.register(cx.waker());
                let stat = regs.stat().read();
                if stat.rdrf() || stat.or() {
                    Poll::Ready(())
                } else {
                    // Both flags are level sensitive; see `LpuartTx::write`.
                    critical_section::with(|_| {
                        regs.ctrl().modify(|w| {
                            w.set_rie(true);
                            w.set_orie(true);
                        })
                    });
                    Poll::Pending
                }
            })
            .await;
        }

        Ok(())
    }

    async fn read_some(&mut self, buffer: &mut [u8]) -> Result<usize, Error> {
        if buffer.is_empty() {
            return Ok(0);
        }
        let regs = self.info.regs;
        let _wake_guard = crate::power::wake_guard();
        let _on_drop = DropGuard::new((), move |()| stop_read(regs));
        poll_fn(|cx| {
            self.state.rx_waker.register(cx.waker());
            match self.read_available(buffer) {
                Ok(0) => {
                    critical_section::with(|_| {
                        regs.ctrl().modify(|w| {
                            w.set_rie(true);
                            w.set_orie(true);
                        })
                    });
                    Poll::Pending
                }
                result => Poll::Ready(result),
            }
        })
        .await
    }
}

/// Read one byte if one is waiting, without blocking. `Ok(None)` when the FIFO is empty.
impl<'d, M: Mode> LpuartRx<'d, M> {
    pub fn try_read(&mut self) -> Result<Option<u8>, Error> {
        self.try_read_byte().transpose()
    }
}

fn start_write(regs: Regs, state: &State) {
    critical_section::with(|cs| {
        regs.ctrl().modify(|w| w.set_tcie(false));
        state
            .resources
            .borrow(cs)
            .borrow_mut()
            .tx_guard
            .get_or_insert_with(crate::power::wake_guard);
    });
}

fn finish_write(regs: Regs, state: &State, interrupt: bool) {
    critical_section::with(|cs| {
        regs.baud().modify(|w| w.set_tdmae(false));
        let done = regs.stat().read().tc();
        regs.ctrl().modify(|w| {
            w.set_tie(false);
            w.set_tcie(interrupt && !done);
        });
        if done {
            state.resources.borrow(cs).borrow_mut().tx_guard.take();
        }
    });
}

fn stop_read(regs: Regs) {
    critical_section::with(|_| {
        regs.baud().modify(|w| w.set_rdmae(false));
        regs.ctrl().modify(|w| {
            w.set_rie(false);
            w.set_orie(false);
        });
    });
}

fn discard_rx(regs: Regs) {
    regs.fifo().modify(|w| w.set_rxflush(true));
    clear_stat(regs, |s| {
        s.set_or(true);
        s.set_fe(true);
        s.set_pf(true);
        s.set_nf(true);
        s.set_idle(true);
    });
}

fn drop_half(info: &Info, state: &State, disable_interrupt: Option<fn()>) {
    critical_section::with(|cs| {
        let mut resources = state.resources.borrow(cs).borrow_mut();
        resources.halves -= 1;
        if resources.halves == 0 {
            info.regs.ctrl().write(|_| {});
            info.regs.baud().modify(|w| {
                w.set_tdmae(false);
                w.set_rdmae(false);
            });
            if let Some(disable) = disable_interrupt {
                disable();
            }
            (info.disable_clock)();
        }
    });
}

impl<M: Mode> Drop for LpuartTx<'_, M> {
    fn drop(&mut self) {
        self.blocking_flush().unwrap();
        let regs = self.info.regs;
        critical_section::with(|_| {
            regs.baud().modify(|w| w.set_tdmae(false));
            regs.ctrl().modify(|w| {
                w.set_tie(false);
                w.set_te(false);
            });
        });
        while regs.ctrl().read().te() {}
        self.pin.set_as_disconnected();
        drop_half(self.info, self.state, self.disable_interrupt);
    }
}

impl<M: Mode> Drop for LpuartRx<'_, M> {
    fn drop(&mut self) {
        let regs = self.info.regs;
        stop_read(regs);
        critical_section::with(|_| regs.ctrl().modify(|w| w.set_re(false)));
        while regs.ctrl().read().re() {}
        self.pin.set_as_disconnected();
        drop_half(self.info, self.state, self.disable_interrupt);
    }
}

fn disable_interrupt<T: InterruptInstance>() {
    if let Some(source) = T::INTMUX_SOURCE {
        crate::intmux::disable_source(crate::intmux::CHANNEL, source);
    } else {
        T::Interrupt::disable();
        T::Interrupt::unpend();
    }
}

fn enable_interrupt<T: InterruptInstance>() {
    if let Some(source) = T::INTMUX_SOURCE {
        crate::intmux::enable_source(crate::intmux::CHANNEL, source);
    } else {
        T::Interrupt::unpend();
    }
    unsafe { T::Interrupt::enable() };
}

/// Interrupt handler. Bind it with [`bind_interrupts!`](crate::bind_interrupts).
pub struct InterruptHandler<T: InterruptInstance> {
    _phantom: PhantomData<T>,
}

impl<T: InterruptInstance> crate::interrupt::typelevel::Handler<T::Interrupt> for InterruptHandler<T> {
    unsafe fn on_interrupt() {
        // On a shared INTMUX line this runs for other peripherals' interrupts too, possibly
        // before this instance exists; its registers bus-fault while the clock gate is closed.
        if !T::clock_enabled() {
            return;
        }
        let regs = T::info().regs;
        let state = T::state();
        let stat = regs.stat().read();
        let ctrl = regs.ctrl().read();

        // Every enable is masked again here; the waiting task re-arms what it still needs. The
        // thread side only modifies CTRL inside a critical section, so this read-modify-write
        // cannot race with it.
        if buffered::on_interrupt(regs, state) {
            // Buffered RX drains the FIFO without waiting for the executor.
        } else if (ctrl.rie() && stat.rdrf()) || (ctrl.orie() && stat.or()) {
            regs.ctrl().modify(|w| {
                w.set_rie(false);
                w.set_orie(false);
            });
            state.rx_waker.wake();
        }
        if ctrl.tie() && stat.tdre() {
            regs.ctrl().modify(|w| w.set_tie(false));
            state.tx_waker.wake();
        }
        if ctrl.tcie() && stat.tc() {
            critical_section::with(|cs| {
                regs.ctrl().modify(|w| w.set_tcie(false));
                state.resources.borrow(cs).borrow_mut().tx_guard.take();
            });
            state.tx_waker.wake();
        }
    }
}

impl<'d> Lpuart<'d, Blocking> {
    /// Create a blocking driver.
    pub fn new_blocking<T: Instance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        config: Config,
    ) -> Self {
        init::<T>(Some((tx.pcr(), tx.alt())), Some((rx.pcr(), rx.alt())), &config);
        Self {
            tx: LpuartTx::new_inner::<T>(Flex::new(tx), None, None),
            rx: LpuartRx::new_inner::<T>(Flex::new(rx), None, None),
        }
    }
}

impl<'d> Lpuart<'d, Async> {
    /// Create an async driver.
    pub fn new<T: InterruptInstance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>,
        config: Config,
    ) -> Self {
        init::<T>(Some((tx.pcr(), tx.alt())), Some((rx.pcr(), rx.alt())), &config);
        enable_interrupt::<T>();
        Self {
            tx: LpuartTx::new_inner::<T>(Flex::new(tx), Some(disable_interrupt::<T>), None),
            rx: LpuartRx::new_inner::<T>(Flex::new(rx), Some(disable_interrupt::<T>), None),
        }
    }

    /// Create an async driver that moves data with DMA channels, one per direction.
    pub fn new_with_dma<T: InterruptInstance>(
        _peri: Peri<'d, T>,
        tx: Peri<'d, impl TxPin<T>>,
        rx: Peri<'d, impl RxPin<T>>,
        _irq: impl Binding<T::Interrupt, InterruptHandler<T>>,
        tx_dma: Peri<'d, impl Channel>,
        rx_dma: Peri<'d, impl Channel>,
        config: Config,
    ) -> Self {
        init::<T>(Some((tx.pcr(), tx.alt())), Some((rx.pcr(), rx.alt())), &config);
        enable_interrupt::<T>();
        Self {
            tx: LpuartTx::new_inner::<T>(
                Flex::new(tx),
                Some(disable_interrupt::<T>),
                Some((tx_dma.into(), T::TX_DMA_REQUEST)),
            ),
            rx: LpuartRx::new_inner::<T>(
                Flex::new(rx),
                Some(disable_interrupt::<T>),
                Some((rx_dma.into(), T::RX_DMA_REQUEST)),
            ),
        }
    }

    /// See [`LpuartTx::write`].
    pub async fn write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        self.tx.write(buffer).await
    }

    /// See [`LpuartTx::flush`].
    pub async fn flush(&mut self) -> Result<(), Error> {
        self.tx.flush().await
    }

    /// See [`LpuartRx::read`].
    pub async fn read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        self.rx.read(buffer).await
    }

    /// Drain TX, then disconnect both pins. Drop any pending transfer futures first.
    /// Cancellation while draining TX leaves both halves enabled.
    pub async fn suspend(&mut self) {
        self.tx.suspend().await;
        self.rx.suspend();
    }
}

impl<'d, M: Mode> Lpuart<'d, M> {
    /// Drain TX and disconnect both pins, retaining ownership and configuration.
    pub fn blocking_suspend(&mut self) {
        self.tx.blocking_suspend();
        self.rx.suspend();
    }

    /// Reconnect both pins, discarding stale RX data and errors.
    pub fn resume(&mut self) {
        self.rx.resume();
        self.tx.resume();
    }

    /// Whether both halves are suspended.
    pub fn is_suspended(&self) -> bool {
        self.tx.is_suspended() && self.rx.is_suspended()
    }

    /// See [`LpuartTx::blocking_write`].
    pub fn blocking_write(&mut self, buffer: &[u8]) -> Result<(), Error> {
        self.tx.blocking_write(buffer)
    }

    /// See [`LpuartTx::blocking_flush`].
    pub fn blocking_flush(&mut self) -> Result<(), Error> {
        self.tx.blocking_flush()
    }

    /// See [`LpuartRx::blocking_read`].
    pub fn blocking_read(&mut self, buffer: &mut [u8]) -> Result<(), Error> {
        self.rx.blocking_read(buffer)
    }

    /// See [`LpuartRx::try_read`].
    pub fn try_read(&mut self) -> Result<Option<u8>, Error> {
        self.rx.try_read()
    }

    /// Split into independently usable transmit and receive halves.
    pub fn split(self) -> (LpuartTx<'d, M>, LpuartRx<'d, M>) {
        (self.tx, self.rx)
    }

    /// Borrow the transmit and receive halves.
    pub fn split_ref(&mut self) -> (&mut LpuartTx<'d, M>, &mut LpuartRx<'d, M>) {
        (&mut self.tx, &mut self.rx)
    }
}

impl<M: Mode> embedded_io::ErrorType for LpuartTx<'_, M> {
    type Error = Error;
}

impl<'d> embedded_io::Write for LpuartTx<'d, Blocking> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        self.blocking_write(buf).map(|_| buf.len())
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        self.blocking_flush()
    }
}

impl<M: Mode> embedded_io::ErrorType for LpuartRx<'_, M> {
    type Error = Error;
}

impl<'d> embedded_io::Read for LpuartRx<'d, Blocking> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        loop {
            match self.read_available(buf) {
                Ok(0) => {}
                result => return result,
            }
        }
    }
}

impl<M: Mode> embedded_io::ErrorType for Lpuart<'_, M> {
    type Error = Error;
}

impl<'d> embedded_io::Write for Lpuart<'d, Blocking> {
    fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        embedded_io::Write::write(&mut self.tx, buf)
    }

    fn flush(&mut self) -> Result<(), Self::Error> {
        embedded_io::Write::flush(&mut self.tx)
    }
}

impl<'d> embedded_io::Read for Lpuart<'d, Blocking> {
    fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        embedded_io::Read::read(&mut self.rx, buf)
    }
}

impl embedded_io_async::Read for LpuartRx<'_, Async> {
    /// Wait for at least one byte, then return available data. Cancellation consumes no bytes.
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        self.read_some(buf).await
    }
}

impl embedded_io_async::Write for LpuartTx<'_, Async> {
    /// Queue the buffer. Cancellation may leave a prefix transmitted or queued.
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        self.write(buf).await.map(|_| buf.len())
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.flush().await
    }
}

impl embedded_io_async::Read for Lpuart<'_, Async> {
    /// Wait for at least one byte, then return available data. Cancellation consumes no bytes.
    async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Self::Error> {
        self.rx.read_some(buf).await
    }
}

impl embedded_io_async::Write for Lpuart<'_, Async> {
    /// Queue the buffer. Cancellation may leave a prefix transmitted or queued.
    async fn write(&mut self, buf: &[u8]) -> Result<usize, Self::Error> {
        embedded_io_async::Write::write(&mut self.tx, buf).await
    }

    async fn flush(&mut self) -> Result<(), Self::Error> {
        self.tx.flush().await
    }
}

pub(crate) trait SealedInstance {
    /// DMAMUX request source for received data.
    const RX_DMA_REQUEST: u8;
    /// DMAMUX request source for transmit data.
    const TX_DMA_REQUEST: u8;
    fn info() -> &'static Info;
    fn state() -> &'static State;
    fn enable_clock();
    fn clock_enabled() -> bool;
}

/// An LPUART instance.
#[allow(private_bounds)]
pub trait Instance: SealedInstance + PeripheralType {}

/// An LPUART instance that can raise an interrupt, usable in async mode.
pub trait InterruptInstance: Instance {
    /// NVIC interrupt for this instance: its own line, or the INTMUX channel it is routed through.
    type Interrupt: Interrupt;
    /// Input number on INTMUX0 for instances without an NVIC line of their own.
    const INTMUX_SOURCE: Option<u8> = None;
}

macro_rules! impl_lpuart_instance {
    ($inst:ident, $rx_request:expr, $tx_request:expr) => {
        impl crate::lpuart::SealedInstance for crate::peripherals::$inst {
            const RX_DMA_REQUEST: u8 = $rx_request;
            const TX_DMA_REQUEST: u8 = $tx_request;

            fn info() -> &'static crate::lpuart::Info {
                static INFO: crate::lpuart::Info = crate::lpuart::Info {
                    regs: crate::pac::$inst,
                    disable_clock: crate::clocks::disable::<crate::peripherals::$inst>,
                };
                &INFO
            }

            fn state() -> &'static crate::lpuart::State {
                static STATE: crate::lpuart::State = crate::lpuart::State::new();
                &STATE
            }

            fn enable_clock() {
                crate::clocks::enable::<crate::peripherals::$inst>();
            }

            fn clock_enabled() -> bool {
                crate::clocks::is_enabled::<crate::peripherals::$inst>()
            }
        }

        impl crate::lpuart::Instance for crate::peripherals::$inst {}
    };
}

macro_rules! impl_lpuart_interrupt {
    ($inst:ident, $irq:ident) => {
        impl crate::lpuart::InterruptInstance for crate::peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
        }
    };
    ($inst:ident, $irq:ident, $source:expr) => {
        impl crate::lpuart::InterruptInstance for crate::peripherals::$inst {
            type Interrupt = crate::interrupt::typelevel::$irq;
            const INTMUX_SOURCE: Option<u8> = Some($source);
        }
    };
}

pub(crate) trait SealedTxPin<T: Instance>: crate::gpio::Pin {
    fn alt(&self) -> Mux;
}

pub(crate) trait SealedRxPin<T: Instance>: crate::gpio::Pin {
    fn alt(&self) -> Mux;
}

/// A pin that can carry `LPUARTn_TX`.
#[allow(private_bounds)]
pub trait TxPin<T: Instance>: SealedTxPin<T> + crate::gpio::Pin {}

/// A pin that can carry `LPUARTn_RX`.
#[allow(private_bounds)]
pub trait RxPin<T: Instance>: SealedRxPin<T> + crate::gpio::Pin {}

macro_rules! impl_lpuart_tx_pin {
    ($pin:ident, $inst:ident, $alt:expr) => {
        impl crate::lpuart::SealedTxPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn alt(&self) -> crate::pac::port::vals::Mux {
                crate::pac::port::vals::Mux::from_bits($alt)
            }
        }
        impl crate::lpuart::TxPin<crate::peripherals::$inst> for crate::peripherals::$pin {}
    };
}

macro_rules! impl_lpuart_rx_pin {
    ($pin:ident, $inst:ident, $alt:expr) => {
        impl crate::lpuart::SealedRxPin<crate::peripherals::$inst> for crate::peripherals::$pin {
            fn alt(&self) -> crate::pac::port::vals::Mux {
                crate::pac::port::vals::Mux::from_bits($alt)
            }
        }
        impl crate::lpuart::RxPin<crate::peripherals::$inst> for crate::peripherals::$pin {}
    };
}
