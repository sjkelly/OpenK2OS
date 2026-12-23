//! Bare-metal GD32F303 `McuHardware` HAL implementation:
//! - Host `USART2` (`PA2/PA3`) driven by **`DMA0_CH5` circular RX + `IDLEF`** and **`DMA0_CH6` TX**
//!   (zero per-byte RX/TX interrupts, zero `dmb sy` barriers, zero bounds checks!).
//! - Dual-tier **`120 MHz` free-running `TIMER1` (`CH0CV`)** (`<= 250 us`) + **`24-bit SysTick`** (`> 250 us`).
//! - Hardware **`SPI0`** (`PA5/PA6/PA7`, `APB2 = 120 MHz`) acceleration for `nozzle_mcu` `LIS2DW`.
//! - Hardware **`EXTI`** (`EXTI9_5` / `EXTI15_10`) for fan tachometers (zero high-RPM aliasing!) & PRTouch wakeups.
//! - Compile-time-gated interrupt-driven **`USART3`** (`PB10/PB11`, IRQ 39, `nozzle_mcu` ONLY).

use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

use crate::pac::{
    dma0_ch_cnt, dma0_ch_ctl, dma0_ch_maddr, dma0_ch_paddr, gpio_base, rd32, wr32, wr8, ADC_CTL0,
    ADC_CTL1, ADC_RDATA, ADC_RSQ0, ADC_RSQ2, ADC_SAMPT0, ADC_SAMPT1, ADC_STAT, AFIO_EXTISS0,
    AFIO_PCF0, DMA0_INTC, DMA_CTL_CHEN, DMA_CTL_CMEN, DMA_CTL_DIR_M2P, DMA_CTL_FTFIE,
    DMA_CTL_HTFIE, DMA_CTL_MNAGA, DMA_CTL_PRIO_HIGH, DMA_CTL_PRIO_MED, DMA_INTC_GIFC5,
    DMA_INTC_GIFC6, DWT_CYCCNT, EXTI_FTEN, EXTI_INTEN, EXTI_PD, EXTI_RTEN, GPIO_BC_OFF,
    GPIO_BOP_OFF, GPIO_CTL0_OFF, GPIO_CTL1_OFF, GPIO_ISTAT_OFF, GPIO_OCTL_OFF, IWDG_CTL, NVIC_IP,
    NVIC_ISER, RCU_AHBEN, RCU_APB1EN, RCU_APB2EN, SPI0_CTL0, SPI0_CTL1, SPI0_DATA, SPI0_STAT,
    SPI_STAT_RBNE, SPI_STAT_TBE, SPI_STAT_TRANS, SYSTICK_CTRL, SYSTICK_LOAD, SYSTICK_VAL,
    TIMER0_BASE, TIMER1_CH0CV, TIMER1_CNT, TIMER1_DMAINTEN, TIMER1_INTF, TIMER1_SWEVG, TIMER2_BASE,
    TIMER3_BASE, TIMER4_BASE, TIMER_CAR_OFF, TIMER_CCHP_OFF, TIMER_CCHP_POEN, TIMER_CH0CV_OFF,
    TIMER_CHCTL0_OFF, TIMER_CHCTL1_OFF, TIMER_CHCTL2_OFF, TIMER_CNT_OFF, TIMER_CTL0_ARSE,
    TIMER_CTL0_CEN, TIMER_CTL0_OFF, TIMER_DMAINTEN_CH0IE, TIMER_PSC_OFF, TIMER_SWEVG_CH0G,
    TIMER_SWEVG_OFF, TIMER_SWEVG_UPG, USART2_BASE, USART3_BASE, USART3_IRQN, USART_BAUD_OFF,
    USART_CTL0_OFF, USART_CTL0_RE, USART_CTL0_RXNEIE, USART_CTL0_TE, USART_CTL0_TXEIE,
    USART_CTL0_UE, USART_CTL1_OFF, USART_CTL2_DENR, USART_CTL2_DENT, USART_CTL2_OFF,
    USART_DATA_OFF, USART_STAT_IDLE, USART_STAT_OFF, USART_STAT_ORE, USART_STAT_RXNE,
    USART_STAT_TC, USART_STAT_TXE,
};
use crate::rt::{
    disable_irqs, fault_cutoff_and_reset_tagged, mask_timer_irqs, read_reset_diag, restore_irqs,
    restore_timer_irqs, RESET_TAG_CMD,
};
use k2mcu_core::board::{
    BoardProfile, PA0, PA5, PA6, PA7, PB0, PB1, PB14, PB15, PB4, PB7, PIN_ADC_TEMPERATURE,
};
use k2mcu_core::McuHardware;

// ============================================================================
// 1. Host USART2 DMA0_CH5 (Circular RX) + DMA0_CH6 (Burst TX)
// ============================================================================

const USART2_DMA_RX_LEN: usize = 512; // Power of 2 (> RECEIVE_WINDOW 384 + MESSAGE_MAX 64 = 448 B -> zero wrap drops!)
const USART2_DMA_RX_MASK: usize = USART2_DMA_RX_LEN - 1;
const USART2_TX_RING_LEN: usize = 512; // Power of 2 (handles burst LIS2DW + PRTouch + ACKs with zero wait)
const USART2_TX_RING_MASK: usize = USART2_TX_RING_LEN - 1;
/// Tier 0 host UART baud (`60 MHz / 48 = 1,250,000.000 bps` — exact `0.000%` error on GD32F303 & T113-i `DL=5`!).
const USART2_BRR_1250K: u32 = 0x0030;
/// Tier 1 host UART baud (`60 MHz / 96 = 625,000.000 bps` — exact `0.000%` error on GD32F303 & T113-i `DL=10`!).
const USART2_BRR_625K: u32 = 0x0060;
/// Tier 2 legacy host UART baud (`60 MHz / 260 = 230,769 bps`, `+0.16%`) for backward-compat auto-baud.
const USART2_BRR_230K4: u32 = 0x0104;
/// Hold CPU awake after PA3 start-bit wakeup or any popped RX byte so the final `0x7E` frame byte
/// is dispatched within `< 1 us` of stop bit without EVER reading `USART2_DATA` from CPU:
/// `30 us` (~3.75 byte times @ `1.25M`), `50 us` (~3.1 @ `625k`), or `100 us` (~2.3 @ `230.4k`).
const USART2_RX_WAKE_HOLD_1250K: u32 = 3_600;
const USART2_RX_WAKE_HOLD_625K: u32 = 6_000;
const USART2_RX_WAKE_HOLD_230K4: u32 = 12_000;

static mut G_USART2_RX_BUF: [u8; USART2_DMA_RX_LEN] = [0; USART2_DMA_RX_LEN];
static mut G_USART2_RX_TAIL: usize = 0;
static mut G_USART2_RX_ACTIVE_UNTIL: u32 = 0;
static mut G_USART2_RX_HOLD_ACTIVE: bool = false;
/// Active auto-baud tier (`0` = `1,250,000`, `1` = `625,000`, `2` = `230,400`; zero-init `.bss`).
static mut G_USART2_BAUD_TIER: u8 = 0;

#[inline(always)]
unsafe fn usart2_rx_wake_hold_ticks() -> u32 {
    match read_volatile(addr_of!(G_USART2_BAUD_TIER)) {
        0 => USART2_RX_WAKE_HOLD_1250K,
        1 => USART2_RX_WAKE_HOLD_625K,
        _ => USART2_RX_WAKE_HOLD_230K4,
    }
}

static mut G_USART2_TX_BUF: [u8; USART2_TX_RING_LEN] = [0; USART2_TX_RING_LEN];
static mut G_USART2_TX_HEAD: usize = 0;
static mut G_USART2_TX_TAIL: usize = 0;
static mut G_USART2_TX_DMA_LEN: usize = 0;

#[inline(always)]
unsafe fn usart2_rx_head() -> usize {
    let rem = (rd32(dma0_ch_cnt(5)) as usize).min(USART2_DMA_RX_LEN);
    USART2_DMA_RX_LEN.wrapping_sub(rem) & USART2_DMA_RX_MASK
}

#[inline(always)]
unsafe fn usart2_kick_tx_dma() {
    let head = read_volatile(addr_of!(G_USART2_TX_HEAD));
    let tail = read_volatile(addr_of!(G_USART2_TX_TAIL));
    if head == tail {
        return;
    }
    let len = if head > tail {
        head - tail
    } else {
        USART2_TX_RING_LEN - tail
    };
    write_volatile(addr_of_mut!(G_USART2_TX_DMA_LEN), len);
    wr32(dma0_ch_ctl(6), 0);
    wr32(DMA0_INTC, DMA_INTC_GIFC6);
    wr32(dma0_ch_paddr(6), (USART2_BASE + USART_DATA_OFF) as u32);
    wr32(
        dma0_ch_maddr(6),
        addr_of!(G_USART2_TX_BUF).cast::<u8>().add(tail) as u32,
    );
    wr32(dma0_ch_cnt(6), len as u32);
    wr32(
        dma0_ch_ctl(6),
        DMA_CTL_PRIO_MED | DMA_CTL_MNAGA | DMA_CTL_DIR_M2P | DMA_CTL_FTFIE | DMA_CTL_CHEN,
    );
}

/// Initialize `USART2` (`PA2` TX AF_PP, `PA3` RX floating, `230,400` 8N1) with `DMA0_CH5` circular
/// RX + `IDLEIE` and `DMA0_CH6` TX.
pub unsafe fn usart2_init() {
    // Enable DMA0 on AHB (bit 0) and USART2 on APB1 (bit 17).
    wr32(RCU_AHBEN, rd32(RCU_AHBEN) | (1 << 0));
    wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 17));

    // PA2 = AF_PP 50 MHz (0xB), PA3 = Input Floating (0x4).
    let pa = gpio_base(0);
    let ctl0 = rd32(pa + GPIO_CTL0_OFF) & !0x0000_FF00;
    wr32(pa + GPIO_CTL0_OFF, ctl0 | 0x0000_4B00);

    wr32(USART2_BASE + USART_CTL0_OFF, 0);
    wr32(USART2_BASE + USART_CTL1_OFF, 0);
    wr32(USART2_BASE + USART_CTL2_OFF, 0);

    // Reset ring cursors.
    write_volatile(addr_of_mut!(G_USART2_RX_TAIL), 0);
    write_volatile(addr_of_mut!(G_USART2_RX_ACTIVE_UNTIL), 0);
    write_volatile(addr_of_mut!(G_USART2_RX_HOLD_ACTIVE), false);
    write_volatile(addr_of_mut!(G_USART2_BAUD_TIER), 0);
    write_volatile(addr_of_mut!(G_USART2_TX_HEAD), 0);
    write_volatile(addr_of_mut!(G_USART2_TX_TAIL), 0);
    write_volatile(addr_of_mut!(G_USART2_TX_DMA_LEN), 0);

    // Configure PA3 (USART2_RX) -> EXTI3 falling-edge wakeup (armed ONLY inside `cpu_idle()`).
    wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !(1 << 3));
    wr32(AFIO_EXTISS0, rd32(AFIO_EXTISS0) & !0x0000_F000); // EXTI3 = Port A (0b0000)
    wr32(EXTI_RTEN, rd32(EXTI_RTEN) & !(1 << 3));
    wr32(EXTI_FTEN, rd32(EXTI_FTEN) | (1 << 3));
    wr32(EXTI_PD, 1 << 3);

    // Configure DMA0_CH5 for continuous circular P2M RX from USART2->DATA.
    wr32(dma0_ch_ctl(5), 0);
    wr32(DMA0_INTC, DMA_INTC_GIFC5 | DMA_INTC_GIFC6);
    wr32(dma0_ch_paddr(5), (USART2_BASE + USART_DATA_OFF) as u32);
    wr32(dma0_ch_maddr(5), addr_of!(G_USART2_RX_BUF) as u32);
    wr32(dma0_ch_cnt(5), USART2_DMA_RX_LEN as u32);
    wr32(
        dma0_ch_ctl(5),
        DMA_CTL_PRIO_HIGH | DMA_CTL_MNAGA | DMA_CTL_CMEN | DMA_CTL_HTFIE | DMA_CTL_FTFIE | DMA_CTL_CHEN,
    );

    // Leave DMA0_CH6 idle until first `serial_tx_push`.
    wr32(dma0_ch_ctl(6), 0);

    wr32(USART2_BASE + USART_BAUD_OFF, USART2_BRR_1250K); // 60 MHz / 48 = 1,250,000.000 baud (0.000%!)
    wr32(USART2_BASE + USART_CTL2_OFF, USART_CTL2_DENR | USART_CTL2_DENT);
    // Keep IDLEIE/RXNEIE disabled: DMA0_CH5 has 100% exclusive ownership of USART2_DATA!
    wr32(
        USART2_BASE + USART_CTL0_OFF,
        USART_CTL0_UE | USART_CTL0_TE | USART_CTL0_RE,
    );
}

/// `EXTI3` (`PA3` `USART2_RX` start-bit) wakeup handler (priority `0x00`): disarms itself immediately
/// and holds the CPU awake so `DMA0_CH5` completes the frame with ZERO CPU reads of `USART2_DATA`!
#[inline(always)]
pub unsafe fn exti3_irq_handler() {
    wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !(1 << 3));
    wr32(EXTI_PD, 1 << 3);
    write_volatile(
        addr_of_mut!(G_USART2_RX_ACTIVE_UNTIL),
        rd32(DWT_CYCCNT).wrapping_add(usart2_rx_wake_hold_ticks()),
    );
    write_volatile(addr_of_mut!(G_USART2_RX_HOLD_ACTIVE), true);
}

/// `USART2` fallback handler (normally silent since `IDLEIE`/`RXNEIE` stay off under `DMA0_CH5` + `EXTI3`).
#[inline(always)]
pub unsafe fn usart2_irq_handler() {
    let stat = rd32(USART2_BASE + USART_STAT_OFF);
    if (stat & (USART_STAT_IDLE | USART_STAT_ORE)) != 0 {
        let mut spin = 0u32;
        while (rd32(USART2_BASE + USART_STAT_OFF) & USART_STAT_RXNE) != 0 && spin < 64 {
            spin += 1;
        }
        let _ = rd32(USART2_BASE + USART_DATA_OFF);
    }
}

/// `DMA0_CH5` half/full RX buffer interrupt handler (priority `0x00`): wakes `WFI` during continuous streams.
#[inline(always)]
pub unsafe fn dma0_ch5_irq_handler() {
    wr32(DMA0_INTC, DMA_INTC_GIFC5);
}

/// `DMA0_CH6` TX transfer-complete interrupt handler (priority `0x00`): advances TX ring tail & kicks next burst.
#[inline(always)]
pub unsafe fn dma0_ch6_irq_handler() {
    wr32(dma0_ch_ctl(6), 0);
    wr32(DMA0_INTC, DMA_INTC_GIFC6);
    let done = read_volatile(addr_of!(G_USART2_TX_DMA_LEN));
    if done > 0 {
        let tail = read_volatile(addr_of!(G_USART2_TX_TAIL));
        write_volatile(
            addr_of_mut!(G_USART2_TX_TAIL),
            (tail + done) & USART2_TX_RING_MASK,
        );
        write_volatile(addr_of_mut!(G_USART2_TX_DMA_LEN), 0);
    }
    usart2_kick_tx_dma();
}

// ============================================================================
// 2. Interrupt-Driven Aux USART3 (`nozzle_mcu` ONLY — dead-stripped on `mcu0`!)
// ============================================================================

const USART3_BUF_LEN: usize = 64;
const USART3_BUF_MASK: usize = USART3_BUF_LEN - 1;

static mut G_USART3_TX_BUF: [u8; USART3_BUF_LEN] = [0; USART3_BUF_LEN];
static mut G_USART3_TX_LEN: usize = 0;
static mut G_USART3_TX_POS: usize = 0;

static mut G_USART3_RX_BUF: [u8; USART3_BUF_LEN] = [0; USART3_BUF_LEN];
static mut G_USART3_RX_HEAD: usize = 0;
static mut G_USART3_RX_TAIL: usize = 0;

/// `USART3` (`GD32 USART2`, IRQ 39, priority `0x30`) ISR for `nozzle_mcu` <-> `022` RS485 bridge.
/// NEVER linked into `k2mcu_main_gd32f303xe`!
#[inline(always)]
pub unsafe fn usart3_irq_handler() {
    let mut stat = rd32(USART3_BASE + USART_STAT_OFF);
    while (stat & (USART_STAT_RXNE | USART_STAT_ORE)) != 0 {
        let byte = (rd32(USART3_BASE + USART_DATA_OFF) & 0xFF) as u8;
        let head = read_volatile(addr_of!(G_USART3_RX_HEAD));
        let next = (head + 1) & USART3_BUF_MASK;
        if next != read_volatile(addr_of!(G_USART3_RX_TAIL)) {
            write_volatile(addr_of_mut!(G_USART3_RX_BUF).cast::<u8>().add(head), byte);
            write_volatile(addr_of_mut!(G_USART3_RX_HEAD), next);
        }
        stat = rd32(USART3_BASE + USART_STAT_OFF);
    }
    let ctl0 = rd32(USART3_BASE + USART_CTL0_OFF);
    if (ctl0 & USART_CTL0_TXEIE) != 0 && (stat & USART_STAT_TXE) != 0 {
        let pos = read_volatile(addr_of!(G_USART3_TX_POS));
        let len = read_volatile(addr_of!(G_USART3_TX_LEN));
        if pos < len {
            let b = read_volatile(addr_of!(G_USART3_TX_BUF).cast::<u8>().add(pos));
            write_volatile(addr_of_mut!(G_USART3_TX_POS), pos + 1);
            wr32(USART3_BASE + USART_DATA_OFF, b as u32);
        } else {
            wr32(USART3_BASE + USART_CTL0_OFF, ctl0 & !USART_CTL0_TXEIE);
        }
    }
}

// ============================================================================
// 3. Hardware EXTI (Fan Tachometers & PRTouch Falling-Edge Wakeups)
// ============================================================================

const EXTI_MAX_COUNTERS: usize = 6;
const EXTI_MAX_BUTTON_GROUPS: usize = 4;
const EXTI_OWNER_NONE: u8 = 0;
const EXTI_OWNER_BUTTON_BASE: u8 = 0x80;
const EXTI_OWNER_PRTOUCH: u8 = 0xFF;
/// 100 us (`12,000` ticks @ 120 MHz) edge-blanking window: rejects sub-100 us open-collector
/// pull-up chatter & PWM EMI spikes while cleanly counting tachs up to 5 kHz (`150,000 RPM` @ 2 PPR).
const EXTI_TACH_DEBOUNCE_TICKS: u32 = 12_000;

static mut G_EXTI_OWNER: [u8; 16] = [0; 16];
static mut G_EXTI_PIN: [u8; EXTI_MAX_COUNTERS] = [0; EXTI_MAX_COUNTERS];
static mut G_EXTI_LAST_LVL: [u8; EXTI_MAX_COUNTERS] = [0; EXTI_MAX_COUNTERS];
static mut G_EXTI_CNT: [u32; EXTI_MAX_COUNTERS] = [0; EXTI_MAX_COUNTERS];
static mut G_EXTI_CLK: [u32; EXTI_MAX_COUNTERS] = [0; EXTI_MAX_COUNTERS];
static mut G_EXTI_PRTOUCH_FIRED: bool = false;
static mut G_EXTI_PRTOUCH_TICK: u32 = 0;
static mut G_EXTI_BUTTON_DIRTY: u8 = 0;

#[inline(always)]
unsafe fn exti_dispatch_range(mask: u32) {
    let pend = rd32(EXTI_PD) & mask;
    if pend == 0 {
        return;
    }
    wr32(EXTI_PD, pend); // Write-1-to-clear
    let now = rd32(DWT_CYCCNT);
    let mut bits = pend;
    while bits != 0 {
        let line = bits.trailing_zeros() as usize;
        bits &= bits - 1;
        let owner = read_volatile(addr_of!(G_EXTI_OWNER).cast::<u8>().add(line));
        if owner == EXTI_OWNER_PRTOUCH {
            write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_TICK), now);
            write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_FIRED), true);
        } else if (owner & 0xF0) == EXTI_OWNER_BUTTON_BASE {
            let gidx = (owner & 0x0F) as usize;
            if gidx < EXTI_MAX_BUTTON_GROUPS {
                let d = read_volatile(addr_of!(G_EXTI_BUTTON_DIRTY));
                write_volatile(addr_of_mut!(G_EXTI_BUTTON_DIRTY), d | (1u8 << gidx));
            }
        } else if (1..=(EXTI_MAX_COUNTERS as u8)).contains(&owner) {
            let idx = (owner - 1) as usize;
            let pin = read_volatile(addr_of!(G_EXTI_PIN).cast::<u8>().add(idx));
            let cur_lvl =
                ((rd32(gpio_base(pin >> 4) + GPIO_ISTAT_OFF) >> (pin & 0x0F)) & 1) as u8;
            let lvl_ptr = addr_of_mut!(G_EXTI_LAST_LVL).cast::<u8>().add(idx);
            let prev_lvl = read_volatile(lvl_ptr);
            let c_ptr = addr_of_mut!(G_EXTI_CNT).cast::<u32>().add(idx);
            let cnt = read_volatile(c_ptr);
            let clk_ptr = addr_of_mut!(G_EXTI_CLK).cast::<u32>().add(idx);
            let prev_clk = read_volatile(clk_ptr);
            if cur_lvl != prev_lvl
                && (cnt == 0 || now.wrapping_sub(prev_clk) >= EXTI_TACH_DEBOUNCE_TICKS)
            {
                write_volatile(lvl_ptr, cur_lvl);
                write_volatile(c_ptr, cnt.wrapping_add(1));
                write_volatile(clk_ptr, now);
            }
        }
    }
}

/// `EXTI9_5` ISR (IRQ 23, priority `0x10`): handles `PC6` PTC fan tach & `PC7` PRTouch swap.
#[inline(always)]
pub unsafe fn exti9_5_irq_handler() {
    exti_dispatch_range(0x03E0); // Lines 5..=9
}

/// `EXTI15_10` ISR (IRQ 40, priority `0x10`): handles `PA12`/`PC13` fan tachs & `PB14` CS1237 DRDY.
#[inline(always)]
pub unsafe fn exti15_10_irq_handler() {
    exti_dispatch_range(0xFC00); // Lines 10..=15
}

/// Acknowledge and quiesce both hardware scheduler timers on `_k2mcu_timer_isr` entry.
#[inline(always)]
pub unsafe fn timer_isr_ack() {
    wr32(TIMER1_DMAINTEN, 0);
    wr32(TIMER1_INTF, 0);
    wr32(SYSTICK_CTRL, 0x04);
}

// ============================================================================
// 4. Gd32F303Hal<ALLOW_USART3> (`McuHardware` Implementation)
// ============================================================================

/// Bare-metal GD32F303 HAL parameterized by `ALLOW_USART3` so `k2mcu_main_gd32f303xe`
/// structurally dead-code-eliminates every `0x4000_4800` (`USART3`) register reference!
/// All fields are zero-initialized so static `McuEngine` instances live 100% in `.bss`.
pub struct Gd32F303Hal<const ALLOW_USART3: bool> {
    adc_initialized: bool,
    adc_busy: bool,
    spi0_ctl0: u32,
    usart3_configured: bool,
}

impl<const ALLOW_USART3: bool> Gd32F303Hal<ALLOW_USART3> {
    pub const fn new() -> Self {
        Self {
            adc_initialized: false,
            adc_busy: false,
            spi0_ctl0: 0,
            usart3_configured: false,
        }
    }

    #[inline(always)]
    unsafe fn rcu_apb2_set(bits: u32) {
        let pm = disable_irqs();
        wr32(RCU_APB2EN, rd32(RCU_APB2EN) | bits);
        let _ = rd32(RCU_APB2EN);
        restore_irqs(pm);
    }

    #[inline(always)]
    unsafe fn rcu_apb2_clear(bits: u32) {
        let pm = disable_irqs();
        wr32(RCU_APB2EN, rd32(RCU_APB2EN) & !bits);
        restore_irqs(pm);
    }

    #[inline(always)]
    const fn profile() -> BoardProfile {
        if ALLOW_USART3 {
            BoardProfile::NozzleGd32f303xb
        } else {
            BoardProfile::MainGd32f303xe
        }
    }

    fn ensure_adc_init(&mut self) {
        if self.adc_initialized {
            return;
        }
        unsafe {
            // Enable ADC1 clock on APB2 (bit 9).
            Self::rcu_apb2_set(1 << 9);
            wr32(ADC_CTL0, 0);
            // EXTTRIG (1 << 20) | EXTSEL = SWSTART (0b111 << 17) | ADCON (1 << 0).
            // TSVREN (bit 23) is enabled on demand only when PIN_ADC_TEMPERATURE is configured.
            wr32(ADC_CTL1, (1 << 20) | (7 << 17) | 1);
            // 239.5-cycle sample time (0b111) across all channels 0..=17 (`23.95 us` @ 10 MHz ADCCLK;
            // meets GD32F303 >= 17.1 us internal temperature sensor & 100k NTC source impedance specs).
            wr32(ADC_SAMPT0, 0x00FF_FFFF);
            wr32(ADC_SAMPT1, 0x3FFF_FFFF);
            wr32(ADC_RSQ0, 0); // 1 conversion in regular sequence
            // Wait ADC stabilization (`t_STAB >= 14 ADC cycles` -> ~5 us @ 120 MHz) before calibrating.
            let t0 = rd32(DWT_CYCCNT);
            while rd32(DWT_CYCCNT).wrapping_sub(t0) < 600 {}
            // Reset & run ADC calibration (preserved while ADCON stays 1 per UM §12.4.1).
            wr32(ADC_CTL1, rd32(ADC_CTL1) | (1 << 3)); // RSTCLB
            while (rd32(ADC_CTL1) & (1 << 3)) != 0 {}
            wr32(ADC_CTL1, rd32(ADC_CTL1) | (1 << 2)); // CLB
            while (rd32(ADC_CTL1) & (1 << 2)) != 0 {}
            // Gate ADC1 APB2 clock off between conversions while keeping ADCON=1 calibration latched.
            Self::rcu_apb2_clear(1 << 9);
        }
        self.adc_busy = false;
        self.adc_initialized = true;
    }

    fn configure_gpio_mode(pin: u8, mode4: u32) {
        let port = pin >> 4;
        let bit = pin & 0x0F;
        let base = gpio_base(port);
        let ctl_reg = if bit < 8 {
            base + GPIO_CTL0_OFF
        } else {
            base + GPIO_CTL1_OFF
        };
        let shift = ((bit & 7) as u32) * 4;
        unsafe {
            let v = rd32(ctl_reg) & !(0xFu32 << shift);
            wr32(ctl_reg, v | ((mode4 & 0xF) << shift));
        }
    }

    unsafe fn afio_select_exti(pin: u8) {
        let port = (pin >> 4) as u32;
        let bit = (pin & 0x0F) as usize;
        let reg = AFIO_EXTISS0 + (bit >> 2) * 4;
        let shift = ((bit & 3) as u32) * 4;
        let v = rd32(reg) & !(0xFu32 << shift);
        wr32(reg, v | ((port & 0xF) << shift));
    }
}

impl<const ALLOW_USART3: bool> McuHardware for Gd32F303Hal<ALLOW_USART3> {
    #[inline(always)]
    fn clock_ticks(&self) -> u32 {
        unsafe { rd32(DWT_CYCCNT) }
    }

    #[inline(always)]
    fn wait_until(&mut self, deadline: u32) {
        while k2mcu_core::hal::time_is_before(self.clock_ticks(), deadline) {}
    }

    #[inline(always)]
    fn cpu_idle(&mut self) {
        #[cfg(all(target_arch = "arm", target_os = "none"))]
        unsafe {
            let pm = disable_irqs();
            let host_rx_empty = usart2_rx_head() == read_volatile(addr_of!(G_USART2_RX_TAIL));
            let mut rx_hold_expired = !read_volatile(addr_of!(G_USART2_RX_HOLD_ACTIVE));
            if !rx_hold_expired {
                let now = rd32(DWT_CYCCNT);
                if now.wrapping_sub(read_volatile(addr_of!(G_USART2_RX_ACTIVE_UNTIL))) as i32 >= 0 {
                    write_volatile(addr_of_mut!(G_USART2_RX_HOLD_ACTIVE), false);
                    rx_hold_expired = true;
                }
            }
            let aux_rx_empty = if ALLOW_USART3 {
                read_volatile(addr_of!(G_USART3_RX_HEAD))
                    == read_volatile(addr_of!(G_USART3_RX_TAIL))
            } else {
                true
            };
            let exti_idle = !read_volatile(addr_of!(G_EXTI_PRTOUCH_FIRED));
            if host_rx_empty && rx_hold_expired && aux_rx_empty && exti_idle {
                // Check latched `EXTI_PD[3]` BEFORE arming WFI: if a start bit fell while the CPU
                // was busy (e.g. a trailing `0x7E` with 7 HIGH bits currently finishing its stop bit),
                // stay awake for one hold window instead of blindly clearing `EXTI_PD[3]` and sleeping!
                if (rd32(EXTI_PD) & (1 << 3)) != 0 {
                    wr32(EXTI_PD, 1 << 3);
                    write_volatile(
                        addr_of_mut!(G_USART2_RX_ACTIVE_UNTIL),
                        rd32(DWT_CYCCNT).wrapping_add(usart2_rx_wake_hold_ticks()),
                    );
                    write_volatile(addr_of_mut!(G_USART2_RX_HOLD_ACTIVE), true);
                    restore_irqs(pm);
                    return;
                }
                // Arm PA3 falling-edge EXTI3 start-bit wakeup ONLY while sleeping in WFI.
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) | (1 << 3));
                let pa3_idle_high = (rd32(gpio_base(0) + GPIO_ISTAT_OFF) & (1 << 3)) != 0;
                if (rd32(EXTI_PD) & (1 << 3)) == 0
                    && pa3_idle_high
                    && usart2_rx_head() == read_volatile(addr_of!(G_USART2_RX_TAIL))
                {
                    core::arch::asm!("dsb sy", "wfi", options(nomem, nostack));
                }
                restore_irqs(pm);
                // Any pending EXTI3 ISR has now run, disarmed EXTI3, and armed the RX hold.
                // Also disarm EXTI3 in case TIMER1/SysTick/DMA woke WFI instead.
                let pm2 = disable_irqs();
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !(1 << 3));
                restore_irqs(pm2);
                return;
            }
            restore_irqs(pm);
        }
    }

    #[inline(always)]
    fn set_next_timer(&mut self, waketime: u32) {
        let pm = disable_irqs();
        unsafe {
            let now = rd32(DWT_CYCCNT);
            let diff = waketime.wrapping_sub(now) as i32;
            if diff <= 30_000 {
                // Free-running 120 MHz TIMER1 hardware compare (`<= 250 us`): zero counter stopping,
                // zero preemption drift, 8.33 ns edge resolution!
                wr32(SYSTICK_CTRL, 0x04);
                let ticks = diff.max(24) as u16;
                let cnt = rd32(TIMER1_CNT) as u16;
                let target = cnt.wrapping_add(ticks);
                wr32(TIMER1_CH0CV, target as u32);
                wr32(TIMER1_INTF, 0);
                wr32(TIMER1_DMAINTEN, TIMER_DMAINTEN_CH0IE);
                if ((rd32(TIMER1_CNT) as u16).wrapping_sub(target) as i16) >= 0 {
                    wr32(TIMER1_SWEVG, TIMER_SWEVG_CH0G);
                }
            } else {
                // Long delay (`> 250 us`, up to 100 ms idle WFI): 24-bit SysTick avoids 16-bit wrap wakeups.
                wr32(TIMER1_DMAINTEN, 0);
                wr32(TIMER1_INTF, 0);
                let ticks = (diff as u32).min(0x00FF_FFFF);
                wr32(SYSTICK_CTRL, 0x04);
                wr32(SYSTICK_LOAD, ticks);
                wr32(SYSTICK_VAL, 0);
                wr32(SYSTICK_CTRL, 0x07);
            }
        }
        restore_irqs(pm);
    }

    #[inline(always)]
    fn disable_irqs(&mut self) -> u32 {
        mask_timer_irqs()
    }

    #[inline(always)]
    fn restore_irqs(&mut self, primask: u32) {
        restore_timer_irqs(primask)
    }

    #[inline(always)]
    fn watchdog_feed(&mut self) {
        unsafe {
            wr32(IWDG_CTL, 0xAAAA);
        }
    }

    fn system_reset(&mut self) -> ! {
        unsafe { fault_cutoff_and_reset_tagged(Self::profile(), RESET_TAG_CMD) }
    }

    fn gpio_config_output(&mut self, pin: u8, high: bool) {
        let pm = mask_timer_irqs();
        self.gpio_write(pin, high);
        Self::configure_gpio_mode(pin, 0x3); // 50 MHz Push-Pull Output
        restore_timer_irqs(pm);
    }

    fn gpio_config_input(&mut self, pin: u8, pull_up: i8) {
        let pm = mask_timer_irqs();
        if pull_up == 0 {
            Self::configure_gpio_mode(pin, 0x4); // Floating input
        } else {
            self.gpio_write(pin, pull_up > 0);
            Self::configure_gpio_mode(pin, 0x8); // Input with pull-up/pull-down
        }
        restore_timer_irqs(pm);
    }

    #[inline(always)]
    fn gpio_write(&mut self, pin: u8, high: bool) {
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe {
            if high {
                wr32(base + GPIO_BOP_OFF, mask);
            } else {
                wr32(base + GPIO_BC_OFF, mask);
            }
        }
    }

    #[inline(always)]
    fn gpio_toggle(&mut self, pin: u8) {
        let pm = mask_timer_irqs();
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe {
            if (rd32(base + GPIO_OCTL_OFF) & mask) != 0 {
                wr32(base + GPIO_BC_OFF, mask);
            } else {
                wr32(base + GPIO_BOP_OFF, mask);
            }
        }
        restore_timer_irqs(pm);
    }

    #[inline(always)]
    fn gpio_read_input(&self, pin: u8) -> bool {
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe { (rd32(base + GPIO_ISTAT_OFF) & mask) != 0 }
    }

    #[inline(always)]
    fn gpio_read_output(&self, pin: u8) -> bool {
        let base = gpio_base(pin >> 4);
        let mask = 1u32 << (pin & 0x0F);
        unsafe { (rd32(base + GPIO_OCTL_OFF) & mask) != 0 }
    }

    fn adc_setup(&mut self, pin: u8) -> bool {
        let Some(_ch) = Self::profile().adc_channel(pin) else {
            return false;
        };
        self.ensure_adc_init();
        if pin == PIN_ADC_TEMPERATURE {
            let pm = mask_timer_irqs();
            unsafe {
                Self::rcu_apb2_set(1 << 9);
                wr32(ADC_CTL1, rd32(ADC_CTL1) | (1 << 23)); // TSVREN
                if !self.adc_busy {
                    Self::rcu_apb2_clear(1 << 9);
                }
            }
            restore_timer_irqs(pm);
        } else {
            Self::configure_gpio_mode(pin, 0x0); // Analog input mode
        }
        true
    }

    fn adc_start_sample(&mut self, pin: u8) -> bool {
        if self.adc_busy {
            return false;
        }
        let Some(ch) = Self::profile().adc_channel(pin) else {
            return false;
        };
        self.ensure_adc_init();
        unsafe {
            Self::rcu_apb2_set(1 << 9);
            wr32(ADC_RSQ2, (ch as u32) & 0x1F);
            let mut ctl1 = rd32(ADC_CTL1) | (1 << 22); // SWSTART
            if ch == 16 {
                ctl1 |= 1 << 23;
            }
            wr32(ADC_CTL1, ctl1);
        }
        self.adc_busy = true;
        true
    }

    fn adc_poll_sample(&mut self) -> Option<u16> {
        if !self.adc_busy {
            return None;
        }
        unsafe {
            if (rd32(ADC_STAT) & 0x02) != 0 {
                let val = (rd32(ADC_RDATA) & 0x0FFF) as u16;
                self.adc_busy = false;
                Self::rcu_apb2_clear(1 << 9);
                Some(val)
            } else {
                None
            }
        }
    }

    fn serial_tx_push(&mut self, bytes: &[u8]) -> bool {
        if bytes.is_empty() {
            return true;
        }
        // Mask timer IRQs (`0x20`) so `on_timer_isr -> trigger_shutdown` cannot race main on TX ring,
        // while keeping `DMA0_CH6` (`0x00`) unmasked to keep draining TX while waiting for space!
        let bp = mask_timer_irqs();
        let t0 = self.clock_ticks();
        let head = unsafe { read_volatile(addr_of!(G_USART2_TX_HEAD)) };
        loop {
            let tail = unsafe { read_volatile(addr_of!(G_USART2_TX_TAIL)) };
            let used = head.wrapping_sub(tail) & USART2_TX_RING_MASK;
            let free = (USART2_TX_RING_LEN - 1) - used;
            if free >= bytes.len() {
                break;
            }
            if self.clock_ticks().wrapping_sub(t0) > 360_000 {
                restore_timer_irqs(bp);
                return false;
            }
        }
        // Copy burst into ring buffer (no per-byte atomic/dmb barriers!).
        let mut h = head;
        unsafe {
            let dst = addr_of_mut!(G_USART2_TX_BUF).cast::<u8>();
            for &b in bytes {
                write_volatile(dst.add(h), b);
                h = (h + 1) & USART2_TX_RING_MASK;
            }
            let pm = disable_irqs();
            write_volatile(addr_of_mut!(G_USART2_TX_HEAD), h);
            if read_volatile(addr_of!(G_USART2_TX_DMA_LEN)) == 0 {
                usart2_kick_tx_dma();
            }
            restore_irqs(pm);
        }
        restore_timer_irqs(bp);
        true
    }

    #[inline(always)]
    fn serial_rx_pop(&mut self) -> Option<u8> {
        unsafe {
            let tail = read_volatile(addr_of!(G_USART2_RX_TAIL));
            let head = usart2_rx_head();
            if tail == head {
                return None;
            }
            let b = read_volatile(addr_of!(G_USART2_RX_BUF).cast::<u8>().add(tail));
            write_volatile(
                addr_of_mut!(G_USART2_RX_TAIL),
                (tail + 1) & USART2_DMA_RX_MASK,
            );
            // Clear EXTI_PD[3] from the already-delivered byte so any subsequent falling edge on PA3
            // cleanly signals an in-flight next byte to `cpu_idle()`.
            wr32(EXTI_PD, 1 << 3);
            write_volatile(
                addr_of_mut!(G_USART2_RX_ACTIVE_UNTIL),
                rd32(DWT_CYCCNT).wrapping_add(usart2_rx_wake_hold_ticks()),
            );
            write_volatile(addr_of_mut!(G_USART2_RX_HOLD_ACTIVE), true);
            Some(b)
        }
    }

    fn spi_hw_configure(
        &mut self,
        miso: u8,
        mosi: u8,
        sclk: u8,
        mode: u8,
        rate: u32,
    ) -> Option<u8> {
        if miso == PA6 && mosi == PA7 && sclk == PA5 && self.spi_hw_configure_bus(0, mode, rate) {
            Some(0)
        } else {
            None
        }
    }

    fn spi_hw_configure_bus(&mut self, bus: u8, mode: u8, rate: u32) -> bool {
        if bus != 0 || mode > 3 {
            return false;
        }
        let pm = mask_timer_irqs();
        unsafe {
            // Enable SPI0 clock on 120 MHz APB2 (bit 12) for configuration, then gate off until transfer.
            Self::rcu_apb2_set(1 << 12);
            // PA5 (SCK) & PA7 (MOSI) = AF_PP 50 MHz (0xB), PA6 (MISO) = Input Floating (0x4).
            Self::configure_gpio_mode(PA5, 0xB);
            Self::configure_gpio_mode(PA7, 0xB);
            Self::configure_gpio_mode(PA6, 0x4);
            // Select smallest prescaler `2 << psc` such that `120 MHz / div <= rate` (clamped 0..=7).
            let req = rate.max(468_750);
            let mut psc: u32 = 0;
            while psc < 7 && (120_000_000u32 >> (psc + 1)) > req {
                psc += 1;
            }
            wr32(SPI0_CTL0, 0);
            wr32(SPI0_CTL1, 0);
            // SWNSSEN (1<<9) | SWNSS (1<<8) | SPIEN (1<<6) | PSC[2:0] | MSTMOD (1<<2) | CKPL | CKPH.
            let ctl0 = (1 << 9) | (1 << 8) | (1 << 6) | (psc << 3) | (1 << 2) | (mode as u32 & 3);
            wr32(SPI0_CTL0, ctl0);
            self.spi0_ctl0 = ctl0;
            Self::rcu_apb2_clear(1 << 12);
        }
        restore_timer_irqs(pm);
        true
    }

    fn spi_hw_set_active(&mut self, bus: u8, active: bool) {
        if bus != 0 || self.spi0_ctl0 == 0 {
            return;
        }
        unsafe {
            if active {
                Self::rcu_apb2_set(1 << 12);
                wr32(SPI0_CTL0, self.spi0_ctl0);
                let _ = rd32(SPI0_STAT);
                // Allow SCK idle level (CPOL=1) to settle before caller asserts CS LOW.
                let t0 = rd32(DWT_CYCCNT);
                while rd32(DWT_CYCCNT).wrapping_sub(t0) < 60 {}
            } else {
                Self::rcu_apb2_clear(1 << 12);
            }
        }
    }

    fn spi_hw_transfer(&mut self, bus: u8, data: &mut [u8], receive: bool) {
        if bus != 0 {
            return;
        }
        unsafe {
            let was_gated = (rd32(RCU_APB2EN) & (1 << 12)) == 0;
            if was_gated {
                Self::rcu_apb2_set(1 << 12);
            }
            if (rd32(SPI0_STAT) & SPI_STAT_RBNE) != 0 {
                let _ = rd32(SPI0_DATA);
            }
            for byte in data.iter_mut() {
                while (rd32(SPI0_STAT) & SPI_STAT_TBE) == 0 {}
                wr32(SPI0_DATA, *byte as u32);
                while (rd32(SPI0_STAT) & SPI_STAT_RBNE) == 0 {}
                let r = (rd32(SPI0_DATA) & 0xFF) as u8;
                if receive {
                    *byte = r;
                }
            }
            while (rd32(SPI0_STAT) & SPI_STAT_TRANS) != 0 {}
            if was_gated {
                Self::rcu_apb2_clear(1 << 12);
            }
        }
    }

    #[inline(always)]
    fn aux_uart_irq_driven(&self) -> bool {
        ALLOW_USART3
    }

    fn aux_uart_enable(&mut self, baud: u32) {
        if !ALLOW_USART3 {
            return;
        }
        let pm = disable_irqs();
        unsafe {
            // Enable USART3 clock on APB1 (bit 18).
            wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 18));
            let _ = rd32(RCU_APB1EN);
            // PB10 = AF_PP 50 MHz (0xB, OCTL=1 idle HIGH), PB11 = Input Floating (0x4).
            let pb = gpio_base(1);
            wr32(pb + GPIO_BOP_OFF, 1 << 10);
            let ctl1 = rd32(pb + GPIO_CTL1_OFF) & !0x0000_FF00;
            wr32(pb + GPIO_CTL1_OFF, ctl1 | 0x0000_4B00);

            write_volatile(addr_of_mut!(G_USART3_TX_LEN), 0);
            write_volatile(addr_of_mut!(G_USART3_TX_POS), 0);
            write_volatile(addr_of_mut!(G_USART3_RX_HEAD), 0);
            write_volatile(addr_of_mut!(G_USART3_RX_TAIL), 0);

            wr32(USART3_BASE + USART_CTL0_OFF, 0);
            wr32(USART3_BASE + USART_CTL1_OFF, 0);
            wr32(USART3_BASE + USART_CTL2_OFF, 0);
            let brr = (60_000_000u32 + baud / 2) / baud.max(9600);
            wr32(USART3_BASE + USART_BAUD_OFF, brr);
            wr32(
                USART3_BASE + USART_CTL0_OFF,
                USART_CTL0_UE | USART_CTL0_TE | USART_CTL0_RE | USART_CTL0_RXNEIE,
            );
            // Priority 0x30 (below stepper timer 0x20 so RS485 never adds step jitter!).
            wr8(NVIC_IP + USART3_IRQN, 0x30);
            wr32(
                NVIC_ISER + (USART3_IRQN / 32) * 4,
                1u32 << (USART3_IRQN % 32),
            );
            self.usart3_configured = true;
        }
        restore_irqs(pm);
    }

    fn aux_uart_start_tx(&mut self, bytes: &[u8]) {
        if !ALLOW_USART3 || bytes.is_empty() {
            return;
        }
        let n = bytes.len().min(USART3_BUF_LEN);
        let pm = disable_irqs();
        unsafe {
            wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 18));
            let _ = rd32(RCU_APB1EN);
            let dst = addr_of_mut!(G_USART3_TX_BUF).cast::<u8>();
            for (i, &b) in bytes[..n].iter().enumerate() {
                write_volatile(dst.add(i), b);
            }
            write_volatile(addr_of_mut!(G_USART3_TX_POS), 0);
            write_volatile(addr_of_mut!(G_USART3_TX_LEN), n);
            let ctl0 = rd32(USART3_BASE + USART_CTL0_OFF);
            wr32(USART3_BASE + USART_CTL0_OFF, ctl0 | USART_CTL0_TXEIE);
        }
        restore_irqs(pm);
    }

    fn aux_uart_stop(&mut self) {
        if !ALLOW_USART3 {
            return;
        }
        let pm = disable_irqs();
        unsafe {
            if (rd32(RCU_APB1EN) & (1 << 18)) != 0 {
                let ctl0 = rd32(USART3_BASE + USART_CTL0_OFF);
                wr32(USART3_BASE + USART_CTL0_OFF, ctl0 & !USART_CTL0_TXEIE);
            }
            write_volatile(addr_of_mut!(G_USART3_TX_LEN), 0);
            write_volatile(addr_of_mut!(G_USART3_TX_POS), 0);
            write_volatile(addr_of_mut!(G_USART3_RX_HEAD), 0);
            write_volatile(addr_of_mut!(G_USART3_RX_TAIL), 0);
            wr32(RCU_APB1EN, rd32(RCU_APB1EN) & !(1 << 18));
        }
        restore_irqs(pm);
    }

    fn aux_uart_set_active(&mut self, active: bool) {
        if !ALLOW_USART3 || !self.usart3_configured {
            return;
        }
        let pm = disable_irqs();
        unsafe {
            if active {
                wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1 << 18));
                let _ = rd32(RCU_APB1EN);
            } else if (rd32(RCU_APB1EN) & (1 << 18)) != 0 {
                let tx_done = read_volatile(addr_of!(G_USART3_TX_POS))
                    >= read_volatile(addr_of!(G_USART3_TX_LEN))
                    && (rd32(USART3_BASE + USART_STAT_OFF) & USART_STAT_TC) != 0;
                if tx_done {
                    wr32(RCU_APB1EN, rd32(RCU_APB1EN) & !(1 << 18));
                }
            }
        }
        restore_irqs(pm);
    }

    #[inline(always)]
    fn aux_uart_tx_ready(&self) -> bool {
        if !ALLOW_USART3 {
            return false;
        }
        unsafe { (rd32(USART3_BASE + USART_STAT_OFF) & USART_STAT_TXE) != 0 }
    }

    #[inline(always)]
    fn aux_uart_tx_complete(&self) -> bool {
        if !ALLOW_USART3 {
            return true;
        }
        unsafe { (rd32(USART3_BASE + USART_STAT_OFF) & USART_STAT_TC) != 0 }
    }

    #[inline(always)]
    fn aux_uart_write_byte(&mut self, byte: u8) {
        if !ALLOW_USART3 {
            return;
        }
        unsafe {
            wr32(USART3_BASE + USART_DATA_OFF, byte as u32);
        }
    }

    #[inline(always)]
    fn aux_uart_read_byte(&mut self) -> Option<u8> {
        if !ALLOW_USART3 {
            return None;
        }
        unsafe {
            let tail = read_volatile(addr_of!(G_USART3_RX_TAIL));
            let head = read_volatile(addr_of!(G_USART3_RX_HEAD));
            if tail == head {
                return None;
            }
            let b = read_volatile(addr_of!(G_USART3_RX_BUF).cast::<u8>().add(tail));
            write_volatile(addr_of_mut!(G_USART3_RX_TAIL), (tail + 1) & USART3_BUF_MASK);
            Some(b)
        }
    }

    fn exti_attach_counter(&mut self, pin: u8, counter_idx: u8) -> bool {
        let line = (pin & 0x0F) as usize;
        let idx = counter_idx as usize;
        if line < 5 || idx >= EXTI_MAX_COUNTERS {
            return false;
        }
        let pm = disable_irqs();
        let ok = unsafe {
            let owner_ptr = addr_of_mut!(G_EXTI_OWNER).cast::<u8>().add(line);
            let cur = read_volatile(owner_ptr);
            if cur != EXTI_OWNER_NONE && cur != (counter_idx + 1) {
                false
            } else {
                let bit_mask = 1u32 << line;
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !bit_mask);
                Self::afio_select_exti(pin);
                let init_lvl =
                    ((rd32(gpio_base(pin >> 4) + GPIO_ISTAT_OFF) >> (pin & 0x0F)) & 1) as u8;
                write_volatile(addr_of_mut!(G_EXTI_PIN).cast::<u8>().add(idx), pin);
                write_volatile(addr_of_mut!(G_EXTI_LAST_LVL).cast::<u8>().add(idx), init_lvl);
                write_volatile(addr_of_mut!(G_EXTI_CNT).cast::<u32>().add(idx), 0);
                write_volatile(addr_of_mut!(G_EXTI_CLK).cast::<u32>().add(idx), 0);
                write_volatile(owner_ptr, counter_idx + 1);
                wr32(EXTI_RTEN, rd32(EXTI_RTEN) | bit_mask);
                wr32(EXTI_FTEN, rd32(EXTI_FTEN) | bit_mask);
                wr32(EXTI_PD, bit_mask);
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) | bit_mask);
                true
            }
        };
        restore_irqs(pm);
        ok
    }

    fn exti_reset_all(&mut self) {
        let pm = disable_irqs();
        unsafe {
            // Preserve line 3 (`PA3` USART2_RX WFI wakeup) while clearing user lines 5..=15.
            const USER_LINES: u32 = 0xFFE0;
            wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !USER_LINES);
            wr32(EXTI_RTEN, rd32(EXTI_RTEN) & !USER_LINES);
            wr32(EXTI_FTEN, rd32(EXTI_FTEN) & !USER_LINES);
            wr32(EXTI_PD, USER_LINES);
            for i in 0..16usize {
                write_volatile(addr_of_mut!(G_EXTI_OWNER).cast::<u8>().add(i), 0);
            }
            for i in 0..EXTI_MAX_COUNTERS {
                write_volatile(addr_of_mut!(G_EXTI_PIN).cast::<u8>().add(i), 0);
                write_volatile(addr_of_mut!(G_EXTI_LAST_LVL).cast::<u8>().add(i), 0);
                write_volatile(addr_of_mut!(G_EXTI_CNT).cast::<u32>().add(i), 0);
                write_volatile(addr_of_mut!(G_EXTI_CLK).cast::<u32>().add(i), 0);
            }
            write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_FIRED), false);
            write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_TICK), 0);
            write_volatile(addr_of_mut!(G_EXTI_BUTTON_DIRTY), 0);
        }
        restore_irqs(pm);
    }

    #[inline(always)]
    fn exti_read_counter(&self, counter_idx: u8) -> (u32, u32) {
        let idx = counter_idx as usize;
        if idx >= EXTI_MAX_COUNTERS {
            return (0, 0);
        }
        let pm = disable_irqs();
        let res = unsafe {
            (
                read_volatile(addr_of!(G_EXTI_CNT).cast::<u32>().add(idx)),
                read_volatile(addr_of!(G_EXTI_CLK).cast::<u32>().add(idx)),
            )
        };
        restore_irqs(pm);
        res
    }

    fn exti_arm_prtouch_falling(&mut self, pin: u8) -> bool {
        let line = (pin & 0x0F) as usize;
        if line < 5 {
            return false;
        }
        let pm = disable_irqs();
        let ok = unsafe {
            let owner_ptr = addr_of_mut!(G_EXTI_OWNER).cast::<u8>().add(line);
            let cur = read_volatile(owner_ptr);
            if cur != EXTI_OWNER_NONE && cur != EXTI_OWNER_PRTOUCH {
                false
            } else {
                let bit_mask = 1u32 << line;
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !bit_mask);
                Self::afio_select_exti(pin);
                write_volatile(owner_ptr, EXTI_OWNER_PRTOUCH);
                write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_FIRED), false);
                wr32(EXTI_RTEN, rd32(EXTI_RTEN) & !bit_mask);
                wr32(EXTI_FTEN, rd32(EXTI_FTEN) | bit_mask);
                wr32(EXTI_PD, bit_mask);
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) | bit_mask);
                true
            }
        };
        restore_irqs(pm);
        ok
    }

    fn exti_disarm_prtouch(&mut self, pin: u8) {
        let line = (pin & 0x0F) as usize;
        if line < 5 {
            return;
        }
        let pm = disable_irqs();
        unsafe {
            let owner_ptr = addr_of_mut!(G_EXTI_OWNER).cast::<u8>().add(line);
            if read_volatile(owner_ptr) == EXTI_OWNER_PRTOUCH {
                let bit_mask = 1u32 << line;
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !bit_mask);
                wr32(EXTI_FTEN, rd32(EXTI_FTEN) & !bit_mask);
                wr32(EXTI_PD, bit_mask);
                write_volatile(owner_ptr, EXTI_OWNER_NONE);
                write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_FIRED), false);
            }
        }
        restore_irqs(pm);
    }

    fn exti_take_prtouch_event(&mut self) -> Option<u32> {
        let pm = disable_irqs();
        let res = unsafe {
            if read_volatile(addr_of!(G_EXTI_PRTOUCH_FIRED)) {
                write_volatile(addr_of_mut!(G_EXTI_PRTOUCH_FIRED), false);
                Some(read_volatile(addr_of!(G_EXTI_PRTOUCH_TICK)))
            } else {
                None
            }
        };
        restore_irqs(pm);
        res
    }

    fn exti_attach_button(&mut self, pin: u8, group_idx: u8) -> bool {
        let line = (pin & 0x0F) as usize;
        let gidx = group_idx as usize;
        if line < 5 || gidx >= EXTI_MAX_BUTTON_GROUPS {
            return false;
        }
        let tag = EXTI_OWNER_BUTTON_BASE | (group_idx & 0x0F);
        let pm = disable_irqs();
        let ok = unsafe {
            let owner_ptr = addr_of_mut!(G_EXTI_OWNER).cast::<u8>().add(line);
            let cur = read_volatile(owner_ptr);
            if cur != EXTI_OWNER_NONE && cur != tag {
                false
            } else {
                let bit_mask = 1u32 << line;
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) & !bit_mask);
                Self::afio_select_exti(pin);
                write_volatile(owner_ptr, tag);
                wr32(EXTI_RTEN, rd32(EXTI_RTEN) | bit_mask);
                wr32(EXTI_FTEN, rd32(EXTI_FTEN) | bit_mask);
                wr32(EXTI_PD, bit_mask);
                wr32(EXTI_INTEN, rd32(EXTI_INTEN) | bit_mask);
                true
            }
        };
        restore_irqs(pm);
        ok
    }

    fn exti_take_button_dirty(&mut self, group_idx: u8) -> bool {
        let gidx = group_idx as usize;
        if gidx >= EXTI_MAX_BUTTON_GROUPS {
            return false;
        }
        let bit = 1u8 << gidx;
        let pm = disable_irqs();
        let fired = unsafe {
            let cur = read_volatile(addr_of!(G_EXTI_BUTTON_DIRTY));
            if (cur & bit) != 0 {
                write_volatile(addr_of_mut!(G_EXTI_BUTTON_DIRTY), cur & !bit);
                true
            } else {
                false
            }
        };
        restore_irqs(pm);
        fired
    }

    fn debug_read_diag(&self, addr: u32) -> u32 {
        read_reset_diag(addr)
    }

    fn serial_cycle_baud(&mut self) {
        let pm = disable_irqs();
        unsafe {
            let next_tier = (read_volatile(addr_of!(G_USART2_BAUD_TIER)) + 1) % 3;
            write_volatile(addr_of_mut!(G_USART2_BAUD_TIER), next_tier);
            let brr = match next_tier {
                0 => USART2_BRR_1250K,
                1 => USART2_BRR_625K,
                _ => USART2_BRR_230K4,
            };
            // Pause USART2 + DMA0_CH5/6 briefly to apply new BRR cleanly with empty RX ring.
            wr32(USART2_BASE + USART_CTL0_OFF, 0);
            wr32(dma0_ch_ctl(5), 0);
            wr32(dma0_ch_ctl(6), 0);
            wr32(DMA0_INTC, DMA_INTC_GIFC5 | DMA_INTC_GIFC6);
            write_volatile(addr_of_mut!(G_USART2_RX_TAIL), 0);
            write_volatile(addr_of_mut!(G_USART2_RX_HOLD_ACTIVE), false);
            write_volatile(addr_of_mut!(G_USART2_TX_HEAD), 0);
            write_volatile(addr_of_mut!(G_USART2_TX_TAIL), 0);
            write_volatile(addr_of_mut!(G_USART2_TX_DMA_LEN), 0);
            wr32(dma0_ch_cnt(5), USART2_DMA_RX_LEN as u32);
            wr32(
                dma0_ch_ctl(5),
                DMA_CTL_PRIO_HIGH
                    | DMA_CTL_MNAGA
                    | DMA_CTL_CMEN
                    | DMA_CTL_HTFIE
                    | DMA_CTL_FTFIE
                    | DMA_CTL_CHEN,
            );
            wr32(USART2_BASE + USART_BAUD_OFF, brr);
            wr32(
                USART2_BASE + USART_CTL0_OFF,
                USART_CTL0_UE | USART_CTL0_TE | USART_CTL0_RE,
            );
        }
        restore_irqs(pm);
    }

    fn hw_pwm_attach(&mut self, pin: u8, cycle_ticks: u32, initial_high: bool) -> bool {
        let Some(slot) = hw_pwm_lookup(ALLOW_USART3, pin) else {
            return false;
        };
        if cycle_ticks < 2 {
            return false;
        }
        let pm = disable_irqs();
        let ok = unsafe {
            let tidx = slot.timer_idx as usize;
            let cur_cycle = read_volatile(addr_of!(G_HW_PWM_CYCLE).cast::<u32>().add(tidx));
            let cur_mask = read_volatile(addr_of!(G_HW_PWM_MASK).cast::<u8>().add(tidx));
            if cur_mask != 0 && cur_cycle != cycle_ticks {
                // Another channel on the same timer owns a different PWM period -> fall back cleanly to soft PWM.
                false
            } else {
                // Enable timer peripheral clock (all run at 120.000 MHz: APB2=120M, APB1 timers=2*60M).
                if slot.on_apb2 {
                    wr32(RCU_APB2EN, rd32(RCU_APB2EN) | (1u32 << slot.rcu_bit));
                } else {
                    wr32(RCU_APB1EN, rd32(RCU_APB1EN) | (1u32 << slot.rcu_bit));
                }
                if slot.remap_timer2_partial {
                    let pcf = rd32(AFIO_PCF0) & !(0x3u32 << 10);
                    wr32(AFIO_PCF0, pcf | (0x2u32 << 10)); // TIMER2 partial remap: PB4/PB5/PB0/PB1
                }

                // Compute exact 16-bit prescaler & ARR so `arr_plus_1 <= 65_535` (true 0% and 100% glitch-free!).
                let div = cycle_ticks.saturating_add(65_534) / 65_535;
                let psc = div.saturating_sub(1);
                let arr_plus_1 = ((cycle_ticks + (div >> 1)) / div).clamp(2, 65_535);
                let car = arr_plus_1 - 1;

                if cur_mask == 0 {
                    wr32(slot.base + TIMER_CTL0_OFF, 0);
                    wr32(slot.base + TIMER_PSC_OFF, psc);
                    wr32(slot.base + TIMER_CAR_OFF, car);
                    wr32(slot.base + TIMER_CNT_OFF, 0);
                    write_volatile(
                        addr_of_mut!(G_HW_PWM_CYCLE).cast::<u32>().add(tidx),
                        cycle_ticks,
                    );
                    write_volatile(
                        addr_of_mut!(G_HW_PWM_DIV).cast::<u32>().add(tidx),
                        div,
                    );
                    write_volatile(
                        addr_of_mut!(G_HW_PWM_ARR).cast::<u32>().add(tidx),
                        arr_plus_1,
                    );
                }

                // Configure channel for PWM mode 0 (`0b110`) + shadow preload (`CHxCOMSEN=1`) -> `0x68`.
                let chctl_off = if slot.ch < 2 {
                    TIMER_CHCTL0_OFF
                } else {
                    TIMER_CHCTL1_OFF
                };
                let ch_shift = ((slot.ch & 1) as u32) * 8;
                let chctl = rd32(slot.base + chctl_off) & !(0xFFu32 << ch_shift);
                wr32(slot.base + chctl_off, chctl | (0x68u32 << ch_shift));

                // Pre-load initial compare value BEFORE enabling output pin (zero startup glitch!).
                let init_ccr = if initial_high { arr_plus_1 } else { 0 };
                wr32(
                    slot.base + TIMER_CH0CV_OFF + (slot.ch as usize) * 4,
                    init_ccr,
                );
                // Mirror initial state in GPIO OCTL for `query_gpio_status`.
                let gbase = gpio_base(pin >> 4);
                let gbit = pin & 0x0F;
                if initial_high {
                    wr32(gbase + GPIO_BOP_OFF, 1u32 << gbit);
                } else {
                    wr32(gbase + GPIO_BC_OFF, 1u32 << gbit);
                }

                // Force UPG to latch PSC/CAR/CHxCV shadows if timer is starting fresh.
                if cur_mask == 0 {
                    wr32(slot.base + TIMER_SWEVG_OFF, TIMER_SWEVG_UPG);
                }

                // Enable channel output bit (`CHxNEN` for TIMER0 complementary pins, `CHxEN` for TIMER2/3/4).
                // Per GD32F30x UM Table 16-2: `POEN=1, CHxEN=0, CHxNEN=1, CHxNP=0` -> `CHx_ON = OxCPRE` (active-HIGH).
                let chctl2 = rd32(slot.base + TIMER_CHCTL2_OFF);
                let en_bit = if slot.complementary {
                    1u32 << (slot.ch * 4 + 2) // CHxNEN (bit 6 for CH1N, bit 10 for CH2N)
                } else {
                    1u32 << (slot.ch * 4) // CHxEN
                };
                let pol_clr = 0xFu32 << (slot.ch * 4);
                wr32(slot.base + TIMER_CHCTL2_OFF, (chctl2 & !pol_clr) | en_bit);

                if slot.complementary {
                    wr32(slot.base + TIMER_CCHP_OFF, TIMER_CCHP_POEN);
                }
                if cur_mask == 0 {
                    wr32(
                        slot.base + TIMER_CTL0_OFF,
                        TIMER_CTL0_ARSE | TIMER_CTL0_CEN,
                    );
                }
                write_volatile(
                    addr_of_mut!(G_HW_PWM_MASK).cast::<u8>().add(tidx),
                    cur_mask | (1u8 << slot.ch),
                );
                // Switch GPIO pin to Alternate Function Push-Pull 50 MHz (`0xB`).
                Self::configure_gpio_mode(pin, 0xB);
                true
            }
        };
        restore_irqs(pm);
        ok
    }

    #[inline(always)]
    fn hw_pwm_set_duty(&mut self, pin: u8, on_ticks: u32, cycle_ticks: u32) {
        let Some(slot) = hw_pwm_lookup(ALLOW_USART3, pin) else {
            return;
        };
        unsafe {
            let tidx = slot.timer_idx as usize;
            let div = read_volatile(addr_of!(G_HW_PWM_DIV).cast::<u32>().add(tidx)).max(1);
            let arr_plus_1 = read_volatile(addr_of!(G_HW_PWM_ARR).cast::<u32>().add(tidx));
            let ccr = if on_ticks == 0 {
                0
            } else if on_ticks >= cycle_ticks {
                arr_plus_1
            } else {
                ((on_ticks + (div >> 1)) / div).min(arr_plus_1)
            };
            wr32(slot.base + TIMER_CH0CV_OFF + (slot.ch as usize) * 4, ccr);
            // Mirror active state in GPIO OCTL for `query_gpio_status`.
            let gbase = gpio_base(pin >> 4);
            let gbit = pin & 0x0F;
            if on_ticks > 0 {
                wr32(gbase + GPIO_BOP_OFF, 1u32 << gbit);
            } else {
                wr32(gbase + GPIO_BC_OFF, 1u32 << gbit);
            }
        }
    }

    fn hw_pwm_detach(&mut self, pin: u8) {
        let Some(slot) = hw_pwm_lookup(ALLOW_USART3, pin) else {
            return;
        };
        let pm = disable_irqs();
        unsafe {
            let tidx = slot.timer_idx as usize;
            let cur_mask = read_volatile(addr_of!(G_HW_PWM_MASK).cast::<u8>().add(tidx));
            if (cur_mask & (1u8 << slot.ch)) != 0 {
                let clr_mask = 0xFu32 << (slot.ch * 4);
                wr32(
                    slot.base + TIMER_CHCTL2_OFF,
                    rd32(slot.base + TIMER_CHCTL2_OFF) & !clr_mask,
                );
                let next_mask = cur_mask & !(1u8 << slot.ch);
                write_volatile(
                    addr_of_mut!(G_HW_PWM_MASK).cast::<u8>().add(tidx),
                    next_mask,
                );
                if next_mask == 0 {
                    if slot.complementary {
                        wr32(slot.base + TIMER_CCHP_OFF, 0);
                    }
                    wr32(slot.base + TIMER_CTL0_OFF, 0);
                    write_volatile(addr_of_mut!(G_HW_PWM_CYCLE).cast::<u32>().add(tidx), 0);
                }
            }
        }
        restore_irqs(pm);
    }

    fn hw_pwm_reset_all(&mut self) {
        let pm = disable_irqs();
        unsafe {
            for (tidx, &(base, on_apb2, rcu_bit, has_cchp)) in HW_PWM_TIMERS.iter().enumerate() {
                let mask = read_volatile(addr_of!(G_HW_PWM_MASK).cast::<u8>().add(tidx));
                if mask != 0 {
                    let enabled = if on_apb2 {
                        (rd32(RCU_APB2EN) & (1u32 << rcu_bit)) != 0
                    } else {
                        (rd32(RCU_APB1EN) & (1u32 << rcu_bit)) != 0
                    };
                    if enabled {
                        if has_cchp {
                            wr32(base + TIMER_CCHP_OFF, 0);
                        }
                        wr32(base + TIMER_CHCTL2_OFF, 0);
                        wr32(base + TIMER_CTL0_OFF, 0);
                    }
                    write_volatile(addr_of_mut!(G_HW_PWM_MASK).cast::<u8>().add(tidx), 0);
                    write_volatile(addr_of_mut!(G_HW_PWM_CYCLE).cast::<u32>().add(tidx), 0);
                    write_volatile(addr_of_mut!(G_HW_PWM_DIV).cast::<u32>().add(tidx), 0);
                    write_volatile(addr_of_mut!(G_HW_PWM_ARR).cast::<u32>().add(tidx), 0);
                }
            }
        }
        restore_irqs(pm);
    }
}

// ============================================================================
// 4. GD32F303 Hardware Timer PWM Table (`TIMER0`/`TIMER2`/`TIMER3`/`TIMER4`)
// ============================================================================

#[derive(Clone, Copy)]
struct HwPwmSlot {
    timer_idx: u8,
    base: usize,
    ch: u8,
    rcu_bit: u8,
    on_apb2: bool,
    complementary: bool,
    remap_timer2_partial: bool,
}

const HW_PWM_TIMERS: [(usize, bool, u8, bool); 4] = [
    (TIMER0_BASE, true, 11, true),   // idx 0: TIMER0 (APB2EN bit 11, CCHP.POEN)
    (TIMER2_BASE, false, 1, false),  // idx 1: TIMER2 (APB1EN bit 1)
    (TIMER3_BASE, false, 2, false),  // idx 2: TIMER3 (APB1EN bit 2)
    (TIMER4_BASE, false, 3, false),  // idx 3: TIMER4 (APB1EN bit 3, mcu0 RET6)
];

static mut G_HW_PWM_CYCLE: [u32; 4] = [0; 4];
static mut G_HW_PWM_DIV: [u32; 4] = [0; 4];
static mut G_HW_PWM_ARR: [u32; 4] = [0; 4];
static mut G_HW_PWM_MASK: [u8; 4] = [0; 4];

#[inline(always)]
const fn hw_pwm_lookup(is_nozzle: bool, pin: u8) -> Option<HwPwmSlot> {
    if is_nozzle {
        // `nozzle_mcu` (`GD32F303CBT6` 48-pin): fan PWM pins only (never hotend heater PB8!)
        match pin {
            PB15 => Some(HwPwmSlot {
                timer_idx: 0,
                base: TIMER0_BASE,
                ch: 2,
                rcu_bit: 11,
                on_apb2: true,
                complementary: true, // TIMER0_CH2_ON (`[fan]` part-cooling blower)
                remap_timer2_partial: false,
            }),
            PB7 => Some(HwPwmSlot {
                timer_idx: 2,
                base: TIMER3_BASE,
                ch: 1,
                rcu_bit: 2,
                on_apb2: false,
                complementary: false, // TIMER3_CH1 (`[heater_fan hotend_fan]`)
                remap_timer2_partial: false,
            }),
            PB1 => Some(HwPwmSlot {
                timer_idx: 1,
                base: TIMER2_BASE,
                ch: 3,
                rcu_bit: 1,
                on_apb2: false,
                complementary: false, // TIMER2_CH3 (`[output_pin extruder_fan]`)
                remap_timer2_partial: false,
            }),
            _ => None,
        }
    } else {
        // `mcu` (`GD32F303RET6` 64-pin): fan & chamber LED PWM pins only (never heaters PC8/PC12!)
        match pin {
            PB14 => Some(HwPwmSlot {
                timer_idx: 0,
                base: TIMER0_BASE,
                ch: 1,
                rcu_bit: 11,
                on_apb2: true,
                complementary: true, // TIMER0_CH1_ON (`[heater_fan ptc_fan]`)
                remap_timer2_partial: false,
            }),
            PA0 => Some(HwPwmSlot {
                timer_idx: 3,
                base: TIMER4_BASE,
                ch: 0,
                rcu_bit: 3,
                on_apb2: false,
                complementary: false, // TIMER4_CH0 (`[fan_generic exhaust_fan]`)
                remap_timer2_partial: false,
            }),
            PB4 => Some(HwPwmSlot {
                timer_idx: 1,
                base: TIMER2_BASE,
                ch: 0,
                rcu_bit: 1,
                on_apb2: false,
                complementary: false, // TIMER2_CH0 partial remap (`[fan_generic auxiliary_fan]`)
                remap_timer2_partial: true,
            }),
            PB0 => Some(HwPwmSlot {
                timer_idx: 1,
                base: TIMER2_BASE,
                ch: 2,
                rcu_bit: 1,
                on_apb2: false,
                complementary: false, // TIMER2_CH2 (`[output_pin chamber_led]`)
                remap_timer2_partial: false,
            }),
            PB1 => Some(HwPwmSlot {
                timer_idx: 1,
                base: TIMER2_BASE,
                ch: 3,
                rcu_bit: 1,
                on_apb2: false,
                complementary: false, // TIMER2_CH3 (`[heater_fan hotend_fan]` board)
                remap_timer2_partial: false,
            }),
            _ => None,
        }
    }
}
