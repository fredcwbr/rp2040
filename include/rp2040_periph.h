#pragma once

#include <cstdint>
#include <deque>
#include <functional>

namespace rp2040 {

class CortexM0Plus;
class Bus;
class VirtualSdCard;
class VirtualDs1307;
class ConsoleBridge;

// RP2040 APB & AHB Peripherals:
//   SYSINFO, SYSCFG, CLOCKS, RESETS, PSM, IO_BANK0, IO_QSPI, PADS_BANK0, PADS_QSPI,
//   XOSC, PLL_SYS, PLL_USB, UART0/1, SPI0/1, I2C0/1, ADC, PWM, TIMER, WATCHDOG, RTC, ROSC, VREG, TBMAN, DMA
class Peripherals {
public:
    Peripherals();

    void attach(CortexM0Plus *cpu, Bus *bus, VirtualSdCard *sd,
                VirtualDs1307 *ds1307, ConsoleBridge *console);
    void reset();

    // APB read/write (0x40000000 .. 0x4006FFFF) with atomic alias decoding
    uint32_t apb_read32(uint32_t addr);
    void apb_write32(uint32_t addr, uint32_t val);

    // DMA read/write (0x50000000 .. 0x5000FFFF)
    uint32_t dma_read32(uint32_t addr);
    void dma_write32(uint32_t addr, uint32_t val);

    // Advance microsecond timer & check hardware alarms (triggers TIMER_IRQ_0..3)
    void advance_time_us(uint64_t delta_us);
    uint64_t time_us() const { return time_us_; }

    // Poll UART0 RX from console if UART console mode is active
    void poll_uart_rx();

    void set_uart_console(bool enabled) { uart_console_ = enabled; }
    bool uart_console() const { return uart_console_; }

private:
    CortexM0Plus  *cpu_     = nullptr;
    Bus           *bus_     = nullptr;
    VirtualSdCard *sd_      = nullptr;
    VirtualDs1307 *ds1307_  = nullptr;
    ConsoleBridge *console_ = nullptr;
    bool uart_console_      = false;

    // Clocks & Resets
    uint32_t resets_reset_ = 0x01FFFFFFu;
    uint32_t clocks_ctrl_[10] = {};
    uint32_t clocks_div_[10] = {};
    uint32_t xosc_ctrl_ = 0;
    uint32_t pll_sys_[4] = {};
    uint32_t pll_usb_[4] = {};
    uint32_t watchdog_tick_ = 0;
    uint32_t watchdog_ctrl_ = 0;
    uint32_t watchdog_scratch_[8] = {};
    uint32_t io_bank0_ctrl_[30] = {};
    uint32_t pads_bank0_[32] = {};
    uint32_t io_qspi_ctrl_[6] = {};
    uint32_t pads_qspi_[8] = {};

    // 64-bit Microsecond Timer & 4 Alarms
    uint64_t time_us_ = 0;
    uint32_t time_latched_hi_ = 0;
    uint32_t timer_alarm_[4] = {};
    uint32_t timer_armed_ = 0;
    uint32_t timer_intr_ = 0;
    uint32_t timer_inte_ = 0;
    uint32_t timer_intf_ = 0;

    // UART0 & UART1 (PL011)
    struct UartState {
        uint32_t cr = 0;
        uint32_t lcr_h = 0;
        uint32_t ibrd = 0;
        uint32_t fbrd = 0;
        uint32_t imsc = 0;
        uint32_t ris = 0;
        std::deque<uint8_t> rx_fifo;
    } uart_[2];

    // SPI0 & SPI1 (PL022 SSP)
    struct SpiState {
        uint32_t cr0 = 0;
        uint32_t cr1 = 0;
        uint32_t cpsr = 2;
        uint32_t imsc = 0;
        std::deque<uint8_t> rx_fifo;
    } spi_[2];

    // I2C0 & I2C1 (DW_apb_i2c)
    struct I2cState {
        uint32_t con = 0;
        uint32_t tar = 0;
        uint32_t enable = 0;
        uint32_t raw_intr_stat = 0x10u; // TX_EMPTY
        uint32_t tx_abrt_source = 0;
        std::deque<uint8_t> rx_fifo;
    } i2c_[2];

    // DMA (12 channels)
    struct DmaChannel {
        uint32_t read_addr = 0;
        uint32_t write_addr = 0;
        uint32_t trans_count = 0;
        uint32_t ctrl = 0;
    } dma_ch_[12];
    uint32_t dma_intr_ = 0;
    uint32_t dma_inte0_ = 0;
    uint32_t dma_inte1_ = 0;

    void update_timer_irqs();
    void update_uart_irq(int idx);
    uint32_t read_block_raw(uint32_t base, uint32_t offset);
    void write_block_raw(uint32_t base, uint32_t offset, uint32_t val);
    void dma_trigger(int ch);
};

} // namespace rp2040
