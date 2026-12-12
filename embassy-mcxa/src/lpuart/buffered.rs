use core::marker::PhantomData;

use embassy_hal_internal::Peri;

#[cfg(feature = "_mcxn")]
use super::edge_wake::MAX_IDLE_BITS;
use super::*;
use crate::clocks::WakeGuard;
use crate::interrupt::typelevel::Interrupt;
use crate::interrupt::{self};

/// Async buffered mode where the bytes are pumped by the interrupt handler.
pub struct Buffered;
impl sealed::Sealed for Buffered {}
impl Mode for Buffered {}

impl<'a> Lpuart<'a, Buffered> {
    /// Common initialization logic
    fn init_buffered<T: Instance>(
        function: FlexcommFunction,
        tx_buffer: Option<&'a mut [u8]>,
        rx_buffer: Option<&'a mut [u8]>,
        config: Config,
        enable_tx: bool,
        enable_rx: bool,
        enable_rts: bool,
        enable_cts: bool,
    ) -> Result<Option<WakeGuard>, Error> {
        // Initialize buffers
        if let Some(tx_buffer) = tx_buffer {
            if tx_buffer.is_empty() {
                return Err(Error::InvalidArgument);
            }
            unsafe { T::state().tx_buf.init(tx_buffer.as_mut_ptr(), tx_buffer.len()) };
        }

        if let Some(rx_buffer) = rx_buffer {
            if rx_buffer.is_empty() {
                return Err(Error::InvalidArgument);
            }
            unsafe { T::state().rx_buf.init(rx_buffer.as_mut_ptr(), rx_buffer.len()) };
            T::state().reset_rx_errors();
        }

        #[cfg(feature = "_mcxn")]
        let idle_bits = config.wake_on_rx_edge;
        #[cfg(feature = "_mcxn")]
        if let Some(bits) = idle_bits
            && (bits == 0 || bits > MAX_IDLE_BITS || config.power != PoweredClock::NormalEnabledDeepSleepDisabled)
        {
            return Err(Error::InvalidArgument);
        }
        #[cfg(feature = "_mcxn")]
        let config = Config {
            wake_on_rx_edge: None,
            ..config
        };

        // Enable clocks and initialize hardware
        #[allow(unused_mut)]
        let mut wake_guard = Self::init_for::<T>(function, enable_tx, enable_rx, enable_cts, enable_rts, config)?;
        #[cfg(feature = "_mcxn")]
        if let Some(bits) = idle_bits {
            T::state().edge_wake.enable(T::info().regs(), bits);
            wake_guard = None;
        }

        // Enable interrupts for buffered operation
        cortex_m::interrupt::free(|_| {
            T::info().regs().ctrl().modify(|w| {
                w.set_rie(true); // RX interrupt
                // RDRF only asserts once the FIFO holds more than RXWATER
                // words, so the idle-line interrupt drains a shorter tail.
                w.set_ilie(true);
                w.set_orie(true); // Overrun interrupt
                w.set_peie(true); // Parity error interrupt
                w.set_feie(true); // Framing error interrupt
                w.set_neie(true); // Noise error interrupt
            });
        });

        // Enable interrupt
        T::Interrupt::unpend();
        unsafe {
            T::Interrupt::enable();
        }

        // The single-wire receiver is armed once it listens on TXD.
        #[cfg(feature = "_mcxn")]
        if enable_rx {
            T::state().edge_wake.arm(T::info().regs());
        }

        Ok(wake_guard)
    }

    /// Helper for full-duplex initialization
    fn new_inner_buffered<T: Instance>(
        tx_pin: Peri<'a, AnyPin>,
        rx_pin: Peri<'a, AnyPin>,
        rts_pin: Option<Peri<'a, AnyPin>>,
        cts_pin: Option<Peri<'a, AnyPin>>,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        let wg = Self::init_buffered::<T>(
            UART_ALONE,
            Some(tx_buffer),
            Some(rx_buffer),
            config,
            true,
            true,
            rts_pin.is_some(),
            cts_pin.is_some(),
        )?;

        Ok(Self {
            tx: LpuartTx::new_inner::<T>(tx_pin, cts_pin, Buffered, wg.clone()),
            rx: LpuartRx::new_inner::<T>(rx_pin, rts_pin, Buffered, wg),
        })
    }

    /// Create a new full duplex buffered LPUART.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `Lpuart` if `rx_buffer` or `tx_buffer` are not
    /// `'static`. This will cause memory corruption.
    pub fn new_buffered<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        rx_pin: Peri<'a, impl RxPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();
        rx_pin.as_rx();

        Self::new_inner_buffered::<T>(tx_pin.into(), rx_pin.into(), None, None, tx_buffer, rx_buffer, config)
    }

    /// Create a new full duplex buffered LPUART that shares its `LP_FLEXCOMMn`
    /// with LPI2Cn, using the UART and I2C personality.
    ///
    /// TXD and RXD move to FC_P2 and FC_P3, leaving FC_P0/FC_P1 to LPI2Cn's
    /// SDA/SCL. LPUARTn and LPI2Cn can be constructed in either order, and
    /// the second must request the same functional clock (`source` and `div`)
    /// as the first. Bind both drivers' handlers to `LP_FLEXCOMMn`.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `Lpuart` if `rx_buffer` or `tx_buffer` are not
    /// `'static`. This will cause memory corruption.
    #[cfg(feature = "_mcxn")]
    pub fn new_buffered_shared<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl SharedTxPin<T>>,
        rx_pin: Peri<'a, impl SharedRxPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        let wg = Self::init_buffered::<T>(
            FlexcommFunction::UartShared,
            Some(tx_buffer),
            Some(rx_buffer),
            config,
            true,
            true,
            false,
            false,
        )?;

        // Muxed after the claim, so a refused claim leaves the pads alone.
        tx_pin.as_shared_tx();
        rx_pin.as_shared_rx();
        Ok(Self {
            tx: LpuartTx::new_inner::<T>(tx_pin.into(), None, Buffered, wg.clone()),
            rx: LpuartRx::new_inner::<T>(rx_pin.into(), None, Buffered, wg),
        })
    }

    /// Create a new buffered LPUART instance with RTS/CTS flow control.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `Lpuart` if `rx_buffer` or `tx_buffer` are not
    /// `'static`. This will cause memory corruption.
    pub fn new_buffered_with_rtscts<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        rx_pin: Peri<'a, impl RxPin<T>>,
        rts_pin: Peri<'a, impl RtsPin<T>>,
        cts_pin: Peri<'a, impl CtsPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();
        rx_pin.as_rx();
        rts_pin.as_rts();
        cts_pin.as_cts();

        Self::new_inner_buffered::<T>(
            tx_pin.into(),
            rx_pin.into(),
            Some(rts_pin.into()),
            Some(cts_pin.into()),
            tx_buffer,
            rx_buffer,
            config,
        )
    }

    /// Create a new buffered LPUART with only RTS flow control (RX flow control).
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `Lpuart` if `rx_buffer` or `tx_buffer` are not
    /// `'static`. This will cause memory corruption.
    pub fn new_buffered_with_rts<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        rx_pin: Peri<'a, impl RxPin<T>>,
        rts_pin: Peri<'a, impl RtsPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();
        rx_pin.as_rx();
        rts_pin.as_rts();

        Self::new_inner_buffered::<T>(
            tx_pin.into(),
            rx_pin.into(),
            Some(rts_pin.into()),
            None,
            tx_buffer,
            rx_buffer,
            config,
        )
    }

    /// Create a new buffered LPUART with only CTS flow control (TX flow control).
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `Lpuart` if `rx_buffer` or `tx_buffer` are not
    /// `'static`. This will cause memory corruption.
    pub fn new_buffered_with_cts<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        rx_pin: Peri<'a, impl RxPin<T>>,
        cts_pin: Peri<'a, impl CtsPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();
        rx_pin.as_rx();
        cts_pin.as_cts();

        Self::new_inner_buffered::<T>(
            tx_pin.into(),
            rx_pin.into(),
            None,
            Some(cts_pin.into()),
            tx_buffer,
            rx_buffer,
            config,
        )
    }

    /// Create a new buffered single-wire half-duplex LPUART on the TXD pin
    /// (RM 66.5.2.6.4).
    ///
    /// The receiver listens on TXD, which is an input except while the
    /// transmitter drives it: queuing bytes takes the line, and the interrupt
    /// handler releases it once the last queued character has shifted out, by
    /// the time [`Self::flush`] returns. The receiver does not see the
    /// transmitter's own characters.
    ///
    /// TXD gets the pad's pull-up, so the line idles high when neither side
    /// drives it.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `Lpuart` if `rx_buffer` or `tx_buffer` are not
    /// `'static`. This will cause memory corruption.
    pub fn new_buffered_half_duplex<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();
        let tx_pin: Peri<'a, AnyPin> = tx_pin.into();
        // The receiver reads the TXD pad, so it needs the input buffer that
        // a transmit-only pad leaves off.
        tx_pin.set_enable_input_buffer(true);
        tx_pin.set_pull(crate::gpio::Pull::Up);

        let wg = Self::init_buffered::<T>(
            UART_ALONE,
            Some(tx_buffer),
            Some(rx_buffer),
            config,
            true,
            false,
            false,
            false,
        )?;
        Self::enter_single_wire::<T>();
        #[cfg(feature = "_mcxn")]
        T::state().edge_wake.arm(T::info().regs());
        Ok(Self {
            tx: LpuartTx::new_inner::<T>(tx_pin, None, Buffered, wg.clone()),
            rx: LpuartRx::new_inner_single_wire::<T>(Buffered, wg),
        })
    }

    /// Write data asynchronously
    pub async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        self.tx.write(buf).await
    }

    /// Flush the TX buffer and wait for transmission to complete
    pub async fn flush(&mut self) -> Result<(), Error> {
        self.tx.flush().await
    }

    /// Try to write without blocking
    ///
    /// May return 0 if the provided buf is zero, or there are no bytes available
    pub fn try_write(&mut self, buf: &[u8]) -> usize {
        self.tx.try_write(buf)
    }

    /// Read data asynchronously
    pub async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        self.rx.read(buf).await
    }

    /// Try to read without blocking
    ///
    /// May return zero bytes if none are available, or the provided buffer is
    /// of zero length.
    pub fn try_read(&mut self, buf: &mut [u8]) -> usize {
        self.rx.try_read(buf)
    }

    /// See [`LpuartRx::wake_drops`].
    #[cfg(feature = "_mcxn")]
    pub fn wake_drops(&self) -> u32 {
        self.rx.wake_drops()
    }

    /// See [`LpuartRx::rx_error_counts`].
    pub fn rx_error_counts(&self) -> RxErrorCounts {
        self.rx.rx_error_counts()
    }
}

impl<'a> LpuartTx<'a, Buffered> {
    /// Helper for TX-only initialization
    fn new_inner_buffered<T: Instance>(
        tx_pin: Peri<'a, AnyPin>,
        cts_pin: Option<Peri<'a, AnyPin>>,
        tx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        let wg = Lpuart::<'a, Buffered>::init_buffered::<T>(
            UART_ALONE,
            Some(tx_buffer),
            None,
            config,
            true,
            false,
            false,
            cts_pin.is_some(),
        )?;

        Ok(Self::new_inner::<T>(tx_pin, cts_pin, Buffered, wg))
    }

    /// Create a new TX-only LPUART.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `LpuartTx` if `tx_buffer` is not `'static`.
    /// This will potentially send "garbage" data via the UART.
    pub fn new<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();

        let res = Self::new_inner_buffered::<T>(tx_pin.into(), None, tx_buffer, config)?;

        Ok(res)
    }

    /// Create a new TX-only buffered LPUART with CTS flow control.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `LpuartTx` if `tx_buffer` is not `'static`.
    /// This will potentially send "garbage" data via the UART.
    pub fn new_with_cts<T: Instance>(
        _inner: Peri<'a, T>,
        tx_pin: Peri<'a, impl TxPin<T>>,
        cts_pin: Peri<'a, impl CtsPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        tx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        tx_pin.as_tx();
        cts_pin.as_cts();

        let res = Self::new_inner_buffered::<T>(tx_pin.into(), Some(cts_pin.into()), tx_buffer, config)?;

        // Enable interrupt
        T::Interrupt::unpend();
        unsafe {
            T::Interrupt::enable();
        }

        Ok(res)
    }

    /// Write data asynchronously
    pub async fn write(&mut self, buf: &[u8]) -> Result<usize, Error> {
        if buf.is_empty() {
            return Ok(0);
        }
        // Wait for space in the buffer
        self.state.tx_waker.wait_for(|| !self.state.tx_buf.is_full()).await?;

        // We now know there is space, so do a normal try_write
        Ok(self.try_write(buf))
    }

    /// Flush the TX buffer and wait for transmission to complete
    pub async fn flush(&mut self) -> Result<(), Error> {
        // Wait for TX buffer to empty and transmission to complete
        Ok(self
            .state
            .tx_waker
            .wait_for(|| self.state.tx_buf.is_empty() && tx_complete(self.info))
            .await?)
    }

    /// Try to write without blocking
    ///
    /// May return 0 if the provided buf is zero, or there are no bytes available
    pub fn try_write(&mut self, buf: &[u8]) -> usize {
        if buf.is_empty() {
            return 0;
        }

        // SAFETY: Ring buffer is initialized on `new`, there can only be one `LpuartTx`
        // live at once, exclusive access is guaranteed by `&mut self`.
        let mut writer = unsafe { self.state.tx_buf.writer() };
        let starting_len = buf.len();
        let mut window = buf;

        // This will usually run once, and at most twice, if we are in a wrap-around
        // condition.
        loop {
            // Get destination
            let dst = writer.push_slice();
            // Copy what is possible
            let to_copy = dst.len().min(window.len());
            let (now, later) = window.split_at(to_copy);
            dst[..to_copy].copy_from_slice(now);

            // Update the "to send" window to only contain the remaining unsent bytes
            window = later;
            // Update the ring buffer with the pushed bytes
            writer.push_done(to_copy);

            // If the copy is complete, or the buffer is full, we are done copying
            if to_copy == 0 || window.is_empty() {
                break;
            }
        }

        let written = starting_len - window.len();

        if written > 0 {
            #[cfg(feature = "_mcxn")]
            self.state.edge_wake.tx_start();
            // Take the line in single-wire mode, then enable the TX interrupt
            // to start transmission.
            cortex_m::interrupt::free(|_| {
                single_wire_drive(self.info, self.state);
                self.info.regs().ctrl().modify(|w| w.set_tie(true));
            });
        }

        written
    }
}

impl<'a> LpuartRx<'a, Buffered> {
    /// Helper for RX-only initialization
    fn new_inner_buffered<T: Instance>(
        rx_pin: Peri<'a, AnyPin>,
        rts_pin: Option<Peri<'a, AnyPin>>,
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        let wg = Lpuart::<'a, Buffered>::init_buffered::<T>(
            UART_ALONE,
            None,
            Some(rx_buffer),
            config,
            false,
            true,
            rts_pin.is_some(),
            false,
        )?;

        Ok(Self::new_inner::<T>(rx_pin, rts_pin, Buffered, wg))
    }

    /// Create a new RX-only buffered LPUART.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `LpuartRx` if `rx_buffer` is not `'static`.
    /// This will cause memory corruption.
    pub fn new<T: Instance>(
        _inner: Peri<'a, T>,
        rx_pin: Peri<'a, impl RxPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        rx_pin.as_rx();

        let res = Self::new_inner_buffered::<T>(rx_pin.into(), None, rx_buffer, config)?;

        // Enable interrupt
        T::Interrupt::unpend();
        unsafe {
            T::Interrupt::enable();
        }

        Ok(res)
    }

    /// Create a new RX-only buffered LPUART with RTS flow control.
    ///
    /// Any external pin will be placed into Disabled state upon Drop.
    ///
    /// ## SAFETY
    ///
    /// You must NOT call `core::mem::forget` on `LpuartRx` if `rx_buffer` is not `'static`.
    /// This will cause memory corruption.
    pub fn new_with_rts<T: Instance>(
        _inner: Peri<'a, T>,
        rx_pin: Peri<'a, impl RxPin<T>>,
        rts_pin: Peri<'a, impl RtsPin<T>>,
        _irq: impl interrupt::typelevel::Binding<T::Interrupt, BufferedInterruptHandler<T>> + 'a,
        rx_buffer: &'a mut [u8],
        config: Config,
    ) -> Result<Self, Error> {
        rx_pin.as_rx();
        rts_pin.as_rts();

        let res = Self::new_inner_buffered::<T>(rx_pin.into(), Some(rts_pin.into()), rx_buffer, config)?;

        // Enable interrupt
        T::Interrupt::unpend();
        unsafe {
            T::Interrupt::enable();
        }

        Ok(res)
    }

    /// Read data asynchronously.
    ///
    /// # Errors
    ///
    /// A receive error the interrupt handler saw since the previous read
    /// ([`Error::Overrun`], [`Error::Parity`], [`Error::Framing`] or
    /// [`Error::Noise`], the most serious when there were several) is
    /// returned once, ahead of the data. The bytes received around it stay
    /// in the buffer for the next read; after an overrun, some are missing.
    /// [`rx_error_counts`](Self::rx_error_counts) counts every error.
    pub async fn read(&mut self, buf: &mut [u8]) -> Result<usize, Error> {
        if buf.is_empty() {
            return Ok(0);
        }

        // Wait for some data or an error
        self.state
            .rx_waker
            .wait_for(|| !self.state.rx_buf.is_empty() || self.state.rx_error.load(Ordering::Relaxed) != 0)
            .await?;
        if let Some(e) = self.state.take_rx_error() {
            return Err(e);
        }

        // Now do a normal try_read, we know it will return a non-zero amount
        Ok(self.try_read(buf))
    }

    /// Try to read without blocking
    ///
    /// May return zero bytes if none are available, or the provided buffer is
    /// of zero length.
    pub fn try_read(&mut self, buf: &mut [u8]) -> usize {
        if buf.is_empty() {
            return 0;
        }

        // SAFETY: Ring buffer is initialized on `new`, there can only be one `LpuartRx`
        // live at once, exclusive access is guaranteed by `&mut self`.
        let mut reader = unsafe { self.state.rx_buf.reader() };
        let starting_len = buf.len();
        let mut window = buf;

        // This will usually run once, and at most twice, if we are in a wrap-around
        // condition.
        loop {
            // Get source amount
            let src = reader.pop_slice();
            // Determine the amount to copy, do so
            let to_copy = src.len().min(window.len());
            let (now, later) = window.split_at_mut(to_copy);
            now.copy_from_slice(&src[..to_copy]);
            // Tell the ring buffer the space is now free
            reader.pop_done(to_copy);
            // The "to recv" window is the amount we didn't just fill
            window = later;

            // If we copied nothing or there are no bytes left to be copied,
            // then we are done
            if to_copy == 0 || window.is_empty() {
                break;
            }
        }

        if starting_len != window.len() {
            cortex_m::interrupt::free(|_| {
                let regs = self.info.regs();
                if !regs.ctrl().read().rie() && !self.state.rx_buf.is_full() {
                    regs.ctrl().modify(|w| {
                        w.set_rie(true);
                        w.set_ilie(true);
                    });
                    // IDLE may already have been acknowledged with a tail
                    // still below the FIFO watermark.
                    if has_rx_data_pending(self.info) {
                        (self.info.int_pend)();
                    }
                }
            });
        }
        starting_len - window.len()
    }
}

/// Buffered UART interrupt handler.
pub struct BufferedInterruptHandler<T: Instance> {
    _phantom: PhantomData<T>,
}

impl<T: Instance> crate::interrupt::typelevel::Handler<T::Interrupt> for BufferedInterruptHandler<T> {
    unsafe fn on_interrupt() {
        T::PERF_INT_INCR();
        #[cfg(feature = "_mcxn")]
        if !crate::clocks::periph_helpers::flexcomm_hosts(
            T::FLEXCOMM,
            crate::clocks::periph_helpers::FlexcommFunction::Uart,
        ) {
            return;
        }

        let regs = T::info().regs();
        let state = T::state();

        #[cfg(feature = "_mcxn")]
        state.edge_wake.on_interrupt_edge(regs);
        #[cfg(feature = "_mcxn")]
        let discard = state.edge_wake.discarding();
        #[cfg(not(feature = "_mcxn"))]
        let discard = false;

        let ctrl = regs.ctrl().read();
        let stat = regs.stat().read();
        let param = regs.param().read();
        let has_rx_fifo = param.rxfifo() > 0;
        let has_tx_fifo = param.txfifo() > 0;

        let errors = stat.0 & STAT_RX_ERRORS;
        let drain = ctrl.rie() && (has_rx_data_pending(T::info()) || stat.idle());
        // IDLE is cleared before the FIFO is drained: a byte that lands
        // after the drain then raises IDLE again once the line goes quiet,
        // rather than having that event cleared with the earlier one and
        // waiting below the watermark for more data.
        let clear = errors | if drain && stat.idle() { STAT_IDLE } else { 0 };
        if clear != 0 {
            regs.stat().write(|w| w.0 = (stat.0 & STAT_RW) | clear);
        }
        if errors != 0 && !discard {
            state.record_rx_errors(errors);
            T::PERF_INT_WAKE_INCR();
            state.rx_waker.wake();
        }

        // Handle RX data
        if drain {
            let mut pushed_any = false;
            let mut writer = unsafe { state.rx_buf.writer() };

            if has_rx_fifo {
                // Read from FIFO as long as there is data available and
                // somewhere to put it
                while regs.water().read().rxcount() > 0 && (discard || !state.rx_buf.is_full()) {
                    let byte = regs.data().read().0 as u8;
                    if !discard {
                        writer.push_one(byte);
                        pushed_any = true;
                    }
                }
            } else {
                // Read single byte if possible
                if regs.stat().read().rdrf() && (discard || !state.rx_buf.is_full()) {
                    let byte = (regs.data().read().0 & 0xFF) as u8;
                    if !discard {
                        writer.push_one(byte);
                        pushed_any = true;
                    }
                }
            }

            // RDRF is level-sensitive. A full software ring cannot drain
            // it and would keep re-entering the ISR ahead of the reader.
            if !discard && state.rx_buf.is_full() {
                cortex_m::interrupt::free(|_| {
                    if state.rx_buf.is_full() {
                        regs.ctrl().modify(|w| {
                            w.set_rie(false);
                            w.set_ilie(false);
                        });
                    }
                });
            }
            if pushed_any {
                T::PERF_INT_WAKE_INCR();
                state.rx_waker.wake();
            }
        }

        // Handle TX data
        if ctrl.tie() {
            let mut sent_any = false;
            let mut reader = unsafe { state.tx_buf.reader() };
            let to_pop = if has_tx_fifo {
                // tx fifo size is 2^param.txfifo, we want to pop enough to fill
                // the fifo, minus whatever is in there now.
                (1 << param.txfifo()) - regs.water().read().txcount()
            } else if regs.stat().read().tdre() {
                1
            } else {
                0
            };

            // Send data while TX buffer is ready and we have data
            for _ in 0..to_pop {
                if let Some(byte) = reader.pop_one() {
                    regs.data().write(|w| w.0 = u32::from(byte));
                    sent_any = true;
                } else {
                    // No more data to send
                    break;
                }
            }

            if sent_any {
                T::PERF_INT_WAKE_INCR();
                state.tx_waker.wake();
            }

            // If buffer is empty, switch to TC interrupt or disable
            if state.tx_buf.is_empty() {
                cortex_m::interrupt::free(|_| {
                    regs.ctrl().modify(|w| {
                        w.set_tie(false);
                        w.set_tcie(true);
                    });
                });
            }
        }

        // Handle transmission complete
        if ctrl.tcie() && regs.stat().read().tc() {
            // Disable TC interrupt, and in single-wire mode release the line
            // unless more bytes were queued since.
            cortex_m::interrupt::free(|_| {
                regs.ctrl().modify(|w| w.set_tcie(false));
                if state.tx_buf.is_empty() {
                    single_wire_release(T::info(), state);
                    #[cfg(feature = "_mcxn")]
                    state.edge_wake.tx_done();
                }
            });

            T::PERF_INT_WAKE_INCR();
            state.tx_waker.wake();
        }

        #[cfg(feature = "_mcxn")]
        state.edge_wake.on_interrupt_idle(regs);
    }
}

impl embedded_io_async::Write for LpuartTx<'_, Buffered> {
    async fn write(&mut self, buf: &[u8]) -> core::result::Result<usize, Self::Error> {
        self.write(buf).await
    }

    async fn flush(&mut self) -> core::result::Result<(), Self::Error> {
        self.flush().await
    }
}

impl embedded_io_async::Read for LpuartRx<'_, Buffered> {
    async fn read(&mut self, buf: &mut [u8]) -> core::result::Result<usize, Self::Error> {
        self.read(buf).await
    }
}

impl embedded_io_async::Write for Lpuart<'_, Buffered> {
    async fn write(&mut self, buf: &[u8]) -> core::result::Result<usize, Self::Error> {
        self.write(buf).await
    }

    async fn flush(&mut self) -> core::result::Result<(), Self::Error> {
        self.flush().await
    }
}

impl embedded_io_async::Read for Lpuart<'_, Buffered> {
    async fn read(&mut self, buf: &mut [u8]) -> core::result::Result<usize, Self::Error> {
        self.read(buf).await
    }
}
