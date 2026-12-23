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

    /// Attempt to accelerate software-SPI pin tuple `(miso, mosi, sclk)` via a hardware SPI peripheral.
    /// Returns `Some(bus_id)` on hardware promotion, or `None` to use software bit-banging.
    fn spi_hw_configure(
        &mut self,
        _miso: u8,
        _mosi: u8,
        _sclk: u8,
        _mode: u8,
        _rate: u32,
    ) -> Option<u8> {
        None
    }

    /// Configure a named hardware SPI bus (`bus = 0` -> GD32 `SPI0`). Returns `false` if unsupported.
    fn spi_hw_configure_bus(&mut self, _bus: u8, _mode: u8, _rate: u32) -> bool {
        false
    }

    /// Execute full-duplex byte slice transfer on hardware SPI `bus` (CS handled by caller).
    fn spi_hw_transfer(&mut self, _bus: u8, _data: &mut [u8], _receive: bool) {}

    /// Gate hardware SPI `bus` peripheral clock ON (`true`) before CS asserts and OFF (`false`) after CS deasserts.
    fn spi_hw_set_active(&mut self, _bus: u8, _active: bool) {}

    /// True if auxiliary `USART3` uses asynchronous IRQ-driven TX/RX rings instead of timer polling.
    fn aux_uart_irq_driven(&self) -> bool {
        false
    }

    /// Enqueue a complete `transparent_send` payload for asynchronous `USART3` IRQ transmission.
    fn aux_uart_start_tx(&mut self, _bytes: &[u8]) {}

    /// Stop/abort any active `USART3` IRQ transmission and clear pending RX bytes.
    fn aux_uart_stop(&mut self) {}

    /// Gate auxiliary `USART3` peripheral clock ON (`true`) while a transaction is active
    /// or OFF (`false`) while idle to reduce MCU APB1 dynamic power.
    fn aux_uart_set_active(&mut self, _active: bool) {}

    /// Attach a hardware both-edge `EXTI` line to `PulseCounter` slot `counter_idx`.
    /// Returns `true` when accelerated in hardware (eliminates periodic polling and high-RPM aliasing).
    fn exti_attach_counter(&mut self, _pin: u8, _counter_idx: u8) -> bool {
        false
    }

    /// Detach all hardware `EXTI` lines (called on config reset and shutdown).
    fn exti_reset_all(&mut self) {}

    /// Read `(edge_count, last_edge_dwt_clock)` captured by hardware `EXTI` for `counter_idx`.
    fn exti_read_counter(&self, _counter_idx: u8) -> (u32, u32) {
        (0, 0)
    }

    /// Arm a falling-edge hardware `EXTI` wakeup for PRTouch (`mcu0:PC7` swap or `noz0:PB14` CS1237 DRDY).
    fn exti_arm_prtouch_falling(&mut self, _pin: u8) -> bool {
        false
    }

    /// Disarm PRTouch falling-edge `EXTI` (used around CS1237 clocking and on stop/shutdown).
    fn exti_disarm_prtouch(&mut self, _pin: u8) {}

    /// Take and clear a pending PRTouch `EXTI` falling-edge timestamp, if one fired.
    fn exti_take_prtouch_event(&mut self) -> Option<u32> {
        None
    }

    /// Attach a hardware both-edge `EXTI` line to `ButtonsGroup` slot `group_idx`.
    /// Returns `true` when accelerated in hardware (eliminates `500 Hz` idle button polling!).
    fn exti_attach_button(&mut self, _pin: u8, _group_idx: u8) -> bool {
        false
    }

    /// Take and clear a pending hardware `EXTI` edge event for `ButtonsGroup` `group_idx`.
    fn exti_take_button_dirty(&mut self, _group_idx: u8) -> bool {
        false
    }

    /// Cycle host `USART2` between primary (`625,000` bps) and legacy (`230,400` bps) baud rates
    /// prior to locking onto the first valid CRC-16 Klipper frame.
    fn serial_cycle_baud(&mut self) {}

    /// Attempt to promote a `DigitalOut` PWM pin (`max_duration == 0`) to a native GD32F303 hardware
    /// timer channel (`TIMER0`/`TIMER2`/`TIMER3`/`TIMER4`), eliminating periodic software PWM IRQs.
    fn hw_pwm_attach(&mut self, _pin: u8, _cycle_ticks: u32, _initial_high: bool) -> bool {
        false
    }

    /// Update hardware timer PWM compare register for `pin` (`0` = 0%, `>= cycle_ticks` = 100%).
    fn hw_pwm_set_duty(&mut self, _pin: u8, _on_ticks: u32, _cycle_ticks: u32) {}

    /// Detach `pin` from hardware timer PWM and restore normal GPIO push-pull output control.
    fn hw_pwm_detach(&mut self, _pin: u8) {}

    /// Disable all hardware PWM timer channels (called on config reset and shutdown).
    fn hw_pwm_reset_all(&mut self) {}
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
