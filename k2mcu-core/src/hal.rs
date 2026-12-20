//! Hardware abstraction trait for `k2mcu-core` (implemented by GD32F303 HAL in `k2mcu-fw`
//! and by deterministic virtual rigs in host unit / SIL tests).

/// Hardware operations required by `k2mcu-core`.
pub trait McuHardware {
    /// Read free-running `32-bit` `120 MHz` master clock (`DWT->CYCCNT`).
    fn clock_ticks(&self) -> u32;
    /// Program one-shot hardware wakeup interrupt (`SysTick`) for target `waketime` tick.
    fn set_next_timer(&mut self, waketime: u32);
    /// Disable global IRQs and return prior `PRIMASK` state.
    fn disable_irqs(&mut self) -> u32;
    /// Restore prior `PRIMASK` state.
    fn restore_irqs(&mut self, primask: u32);
    /// Reload hardware `IWDG` watchdog (`500 ms` timeout).
    fn watchdog_feed(&mut self);
    /// Immediately reset the MCU into the `12 KiB` factory bootloader (`NVIC_SystemReset`).
    fn system_reset(&mut self) -> !;

    /// Configure `pin` as push-pull digital output with initial logic level `high`.
    fn gpio_config_output(&mut self, pin: u8, high: bool);
    /// Configure `pin` as digital input (`pull_up > 0`: pull-up, `< 0`: pull-down, `0`: floating).
    fn gpio_config_input(&mut self, pin: u8, pull_up: i8);
    /// Drive an output pin (`BOP` / `BC`).
    fn gpio_write(&mut self, pin: u8, high: bool);
    /// Toggle an output pin (`OCTL` bit flip).
    fn gpio_toggle(&mut self, pin: u8);
    /// Read physical input state (`GPIOx->ISTAT`, offset `+0x08`).
    fn gpio_read_input(&self, pin: u8) -> bool;
    /// Read output latch state (`GPIOx->OCTL`, offset `+0x0C` — used by `query_gpio_status`).
    fn gpio_read_output(&self, pin: u8) -> bool;

    /// Configure `pin` for analog conversion (`ADC1`). Returns `false` if invalid ADC pin.
    fn adc_setup(&mut self, pin: u8) -> bool;
    /// Start a single `ADC1` conversion on `pin`. Returns `false` if busy or invalid.
    fn adc_start_sample(&mut self, pin: u8) -> bool;
    /// Poll whether `ADC1` conversion completed, returning `12-bit` sample (`0..=4095`).
    fn adc_poll_sample(&mut self) -> Option<u16>;

    /// Enqueue serialized Klipper bytes onto host `USART2` TX buffer.
    fn serial_tx_push(&mut self, bytes: &[u8]) -> bool;
    /// Pop next received byte from host `USART2` RX ring, if any.
    fn serial_rx_pop(&mut self) -> Option<u8>;

    /// Enable auxiliary `USART3` (`PB10`/`PB11`) at `baud` (`transparent_send`, `nozzle_mcu` only).
    fn aux_uart_enable(&mut self, baud: u32);
    /// True if `USART3` TX data register can accept a byte (`TXE`).
    fn aux_uart_tx_ready(&self) -> bool;
    /// True if `USART3` transmission has shifted out completely (`TC`).
    fn aux_uart_tx_complete(&self) -> bool;
    /// Write one byte to `USART3->DATA`.
    fn aux_uart_write_byte(&mut self, byte: u8);
    /// Pop one byte from `USART3->DATA` if `RXNE` is set.
    fn aux_uart_read_byte(&mut self) -> Option<u8>;

    /// Busy-wait `ticks` at `120 MHz` (used only for short bit-bang edges in CS1237 / software SPI / TMC UART).
    fn delay_ticks(&mut self, ticks: u32) {
        let start = self.clock_ticks();
        while self.clock_ticks().wrapping_sub(start) < ticks {}
    }

    /// Busy-wait until master clock reaches `deadline` (drift-free bit-bang UART pacing).
    fn wait_until(&mut self, deadline: u32) {
        while time_is_before(self.clock_ticks(), deadline) {
            let rem = deadline.wrapping_sub(self.clock_ticks());
            self.delay_ticks(rem.min(16).max(1));
        }
    }

    /// Enter low-power interrupt wait (`WFI` on Cortex-M4) when the background loop has no pending work.
    fn cpu_idle(&mut self) {}

    /// Read safe read-only reset/fault diagnostic word (used by `debug_read`).
    fn debug_read_diag(&self, addr: u32) -> u32 {
        let _ = addr;
        0
    }
}

/// Signed modular 32-bit tick comparison: returns `true` iff `a` is strictly before `b`.
#[inline]
pub const fn time_is_before(a: u32, b: u32) -> bool {
    (a.wrapping_sub(b) as i32) < 0
}

/// Signed modular 32-bit tick comparison: returns `true` iff `a` is at or after `b`.
#[inline]
pub const fn time_is_after_or_eq(a: u32, b: u32) -> bool {
    (a.wrapping_sub(b) as i32) >= 0
}
