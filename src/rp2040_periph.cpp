#include "rp2040_periph.h"
#include "rp2040_cpu.h"
#include "rp2040_bus.h"
#include "rp2040_sd.h"
#include "rp2040_ds1307.h"
#include "rp2040_console.h"
#include <cstring>

namespace rp2040 {

namespace {

// RP2040 NVIC IRQ numbers
constexpr uint32_t IRQ_TIMER_0 = 0;
constexpr uint32_t IRQ_UART_0  = 20;
constexpr uint32_t IRQ_UART_1  = 21;

// RP2040 APB peripheral base addresses
constexpr uint32_t BASE_SYSINFO  = 0x40000000u;
constexpr uint32_t BASE_SYSCFG   = 0x40004000u;
constexpr uint32_t BASE_CLOCKS   = 0x40008000u;
constexpr uint32_t BASE_RESETS   = 0x4000C000u;
constexpr uint32_t BASE_PSM      = 0x40010000u;
constexpr uint32_t BASE_IO_BANK0 = 0x40014000u;
constexpr uint32_t BASE_IO_QSPI  = 0x40018000u;
constexpr uint32_t BASE_PADS_B0  = 0x4001C000u;
constexpr uint32_t BASE_PADS_QS  = 0x40020000u;
constexpr uint32_t BASE_XOSC     = 0x40024000u;
constexpr uint32_t BASE_PLL_SYS  = 0x40028000u;
constexpr uint32_t BASE_PLL_USB  = 0x4002C000u;
constexpr uint32_t BASE_UART0    = 0x40034000u;
constexpr uint32_t BASE_UART1    = 0x40038000u;
constexpr uint32_t BASE_SPI0     = 0x4003C000u;
constexpr uint32_t BASE_SPI1     = 0x40040000u;
constexpr uint32_t BASE_I2C0     = 0x40044000u;
constexpr uint32_t BASE_I2C1     = 0x40048000u;
constexpr uint32_t BASE_TIMER    = 0x40054000u;
constexpr uint32_t BASE_WATCHDOG = 0x40058000u;
constexpr uint32_t BASE_ROSC     = 0x40060000u;
constexpr uint32_t BASE_VREG     = 0x40064000u;
constexpr uint32_t BASE_TBMAN    = 0x4006C000u;

} // namespace

Peripherals::Peripherals() {
    reset();
}

void Peripherals::attach(CortexM0Plus *cpu, Bus *bus, VirtualSdCard *sd,
                         VirtualDs1307 *ds1307, ConsoleBridge *console) {
    cpu_ = cpu;
    bus_ = bus;
    sd_ = sd;
    ds1307_ = ds1307;
    console_ = console;
}

void Peripherals::reset() {
    resets_reset_ = 0x01FFFFFFu;
    std::memset(clocks_ctrl_, 0, sizeof(clocks_ctrl_));
    std::memset(clocks_div_, 0, sizeof(clocks_div_));
    xosc_ctrl_ = 0;
    std::memset(pll_sys_, 0, sizeof(pll_sys_));
    std::memset(pll_usb_, 0, sizeof(pll_usb_));
    watchdog_tick_ = 0;
    watchdog_ctrl_ = 0;
    std::memset(watchdog_scratch_, 0, sizeof(watchdog_scratch_));
    std::memset(io_bank0_ctrl_, 0, sizeof(io_bank0_ctrl_));
    std::memset(pads_bank0_, 0, sizeof(pads_bank0_));
    std::memset(io_qspi_ctrl_, 0, sizeof(io_qspi_ctrl_));
    std::memset(pads_qspi_, 0, sizeof(pads_qspi_));

    time_us_ = 0;
    time_latched_hi_ = 0;
    std::memset(timer_alarm_, 0, sizeof(timer_alarm_));
    timer_armed_ = 0;
    timer_intr_ = 0;
    timer_inte_ = 0;
    timer_intf_ = 0;

    for (auto &u : uart_) { u = UartState{}; }
    for (auto &s : spi_)  { s = SpiState{}; }
    for (auto &i : i2c_)  { i = I2cState{}; }
    for (auto &d : dma_ch_) { d = DmaChannel{}; }
    dma_intr_ = dma_inte0_ = dma_inte1_ = 0;
}

void Peripherals::update_timer_irqs() {
    if (!cpu_) return;
    uint32_t ints = (timer_intr_ | timer_intf_) & timer_inte_;
    for (uint32_t i = 0; i < 4u; i++) {
        cpu_->set_irq_level(IRQ_TIMER_0 + i, ((ints >> i) & 1u) != 0u);
    }
}

void Peripherals::update_uart_irq(int idx) {
    if (!cpu_) return;
    auto &u = uart_[idx];
    if (!u.rx_fifo.empty()) u.ris |= (1u << 4); // RXRIS
    else                    u.ris &= ~(1u << 4);
    bool active = (u.ris & u.imsc) != 0u;
    cpu_->set_irq_level(idx == 0 ? IRQ_UART_0 : IRQ_UART_1, active);
}

void Peripherals::advance_time_us(uint64_t delta_us) {
    if (delta_us == 0u) return;
    uint64_t prev = time_us_;
    time_us_ += delta_us;

    uint32_t prev_lo = static_cast<uint32_t>(prev);
    uint32_t curr_lo = static_cast<uint32_t>(time_us_);
    bool fired = false;

    for (uint32_t i = 0; i < 4u; i++) {
        if ((timer_armed_ & (1u << i)) == 0u) continue;
        uint32_t target = timer_alarm_[i];
        // Check if unsigned 32-bit counter crossed target in (prev_lo, curr_lo]
        uint32_t dist_to_target = target - prev_lo;
        if (dist_to_target <= delta_us || curr_lo == target) {
            timer_armed_ &= ~(1u << i);
            timer_intr_ |= (1u << i);
            fired = true;
        }
    }
    if (fired) {
        update_timer_irqs();
    }
}

void Peripherals::poll_uart_rx() {
    if (!uart_console_ || !console_) return;
    uint8_t buf[64];
    size_t n = console_->pop_rx(buf, sizeof(buf));
    if (n > 0) {
        for (size_t i = 0; i < n; i++) uart_[0].rx_fifo.push_back(buf[i]);
        update_uart_irq(0);
    }
}

uint32_t Peripherals::read_block_raw(uint32_t base, uint32_t off) {
    switch (base) {
        case BASE_SYSINFO:
            if (off == 0x00u) return 0x20002927u; // RP2040 B2 (rev=2 in bits[31:28])
            if (off == 0x04u) return 0x00000002u; // PLATFORM: ASIC=0, FPGA=0 (bit1=ASIC)
            return 0u;

        case BASE_SYSCFG:
            return 0u;

        case BASE_CLOCKS: {
            if (off < 0x78u) {
                uint32_t idx = off / 12u;
                uint32_t sub = off % 12u;
                if (idx < 10u) {
                    if (sub == 0u) return clocks_ctrl_[idx];
                    if (sub == 4u) return clocks_div_[idx];
                    if (sub == 8u) { // SELECTED (1-hot bit reflecting CTRL.SRC)
                        uint32_t src = clocks_ctrl_[idx] & 0x3u;
                        return 1u << src;
                    }
                }
            }
            if (off == 0x98u) return 125000u; // FC0_RESULT (125 MHz)
            if (off == 0x94u) return 0x10u;   // FC0_STATUS: DONE=1
            return 0u;
        }

        case BASE_RESETS:
            if (off == 0x00u) return resets_reset_;
            if (off == 0x08u) return (~resets_reset_) & 0x01FFFFFFu; // RESET_DONE
            return 0u;

        case BASE_PSM:
            if (off == 0x0Cu) return 0x0001FFFFu; // DONE
            return 0u;

        case BASE_IO_BANK0: {
            if (off < 30u * 8u) {
                uint32_t pin = off >> 3;
                if ((off & 4u) == 4u) return io_bank0_ctrl_[pin];
                uint32_t in_bit = (bus_ && ((bus_->gpio_in() >> pin) & 1u)) ? (1u << 17) : 0u;
                uint32_t out_bit = (bus_ && ((bus_->gpio_out() >> pin) & 1u)) ? (1u << 8) : 0u;
                return in_bit | out_bit;
            }
            return 0u;
        }

        case BASE_IO_QSPI: {
            if (off < 6u * 8u && (off & 4u) == 4u) return io_qspi_ctrl_[off >> 3];
            return 0u;
        }

        case BASE_PADS_B0:
            if ((off >> 2) < 32u) return pads_bank0_[off >> 2];
            return 0u;

        case BASE_PADS_QS:
            if ((off >> 2) < 8u) return pads_qspi_[off >> 2];
            return 0u;

        case BASE_XOSC:
            if (off == 0x00u) return xosc_ctrl_;
            if (off == 0x04u) return (1u << 31) | (1u << 12); // STABLE | ENABLED
            return 0u;

        case BASE_PLL_SYS:
            if (off == 0x00u) return pll_sys_[0] | (1u << 31); // LOCK=1
            if ((off >> 2) < 4u) return pll_sys_[off >> 2];
            return 0u;

        case BASE_PLL_USB:
            if (off == 0x00u) return pll_usb_[0] | (1u << 31); // LOCK=1
            if ((off >> 2) < 4u) return pll_usb_[off >> 2];
            return 0u;

        case BASE_UART0:
        case BASE_UART1: {
            int idx = (base == BASE_UART0) ? 0 : 1;
            auto &u = uart_[idx];
            switch (off) {
                case 0x00u: { // UARTDR
                    if (u.rx_fifo.empty()) return 0u;
                    uint8_t b = u.rx_fifo.front();
                    u.rx_fifo.pop_front();
                    update_uart_irq(idx);
                    return b;
                }
                case 0x18u: { // UARTFR: TXFE=bit7, RXFE=bit4
                    uint32_t fr = (1u << 7); // TX FIFO always empty / ready
                    if (u.rx_fifo.empty()) fr |= (1u << 4);
                    return fr;
                }
                case 0x24u: return u.ibrd;
                case 0x28u: return u.fbrd;
                case 0x2Cu: return u.lcr_h;
                case 0x30u: return u.cr;
                case 0x38u: return u.imsc;
                case 0x3Cu: return u.ris;
                case 0x40u: return u.ris & u.imsc;
                default: return 0u;
            }
        }

        case BASE_SPI0:
        case BASE_SPI1: {
            int idx = (base == BASE_SPI0) ? 0 : 1;
            auto &s = spi_[idx];
            switch (off) {
                case 0x00u: return s.cr0;
                case 0x04u: return s.cr1;
                case 0x08u: { // SSPDR
                    if (s.rx_fifo.empty()) return 0xFFu;
                    uint8_t v = s.rx_fifo.front();
                    s.rx_fifo.pop_front();
                    return v;
                }
                case 0x0Cu: { // SSPSR: TFE(0)=1, TNF(1)=1, RNE(2)=!empty, BSY(4)=0
                    uint32_t sr = 0x03u;
                    if (!s.rx_fifo.empty()) sr |= 0x04u;
                    return sr;
                }
                case 0x10u: return s.cpsr;
                case 0x14u: return s.imsc;
                default: return 0u;
            }
        }

        case BASE_I2C0:
        case BASE_I2C1: {
            int idx = (base == BASE_I2C0) ? 0 : 1;
            auto &ic = i2c_[idx];
            switch (off) {
                case 0x00u: return ic.con;
                case 0x04u: return ic.tar;
                case 0x10u: { // IC_DATA_CMD
                    if (ic.rx_fifo.empty()) return 0xFFu;
                    uint8_t v = ic.rx_fifo.front();
                    ic.rx_fifo.pop_front();
                    return v;
                }
                case 0x34u: return ic.raw_intr_stat; // IC_RAW_INTR_STAT
                case 0x40u: ic.raw_intr_stat &= ~(1u << 6); ic.tx_abrt_source = 0; return 0u; // CLR_INTR
                case 0x54u: ic.raw_intr_stat &= ~(1u << 6); ic.tx_abrt_source = 0; return 0u; // CLR_TX_ABRT
                case 0x6Cu: return ic.enable;
                case 0x70u: { // IC_STATUS: TFE(2)=1, TFNF(1)=1, RFNE(3)=!empty
                    uint32_t st = 0x06u;
                    if (!ic.rx_fifo.empty()) st |= 0x08u;
                    return st;
                }
                case 0x74u: return 0u; // IC_TXFLR (always empty -> tx complete)
                case 0x78u: return static_cast<uint32_t>(ic.rx_fifo.size()); // IC_RXFLR
                case 0x80u: return ic.tx_abrt_source; // IC_TX_ABRT_SOURCE
                case 0x9Cu: return ic.enable & 1u; // IC_ENABLE_STATUS
                default: return 0u;
            }
        }

        case BASE_TIMER:
            switch (off) {
                case 0x08u: return static_cast<uint32_t>(time_us_ >> 32); // TIMEHR (latched read usually via TIMELR)
                case 0x0Cu: // TIMELR (latches upper 32 bits)
                    time_latched_hi_ = static_cast<uint32_t>(time_us_ >> 32);
                    return static_cast<uint32_t>(time_us_);
                case 0x10u: return timer_alarm_[0];
                case 0x14u: return timer_alarm_[1];
                case 0x18u: return timer_alarm_[2];
                case 0x1Cu: return timer_alarm_[3];
                case 0x20u: return timer_armed_;
                case 0x24u: return static_cast<uint32_t>(time_us_ >> 32); // TIMERAWH
                case 0x28u: return static_cast<uint32_t>(time_us_);       // TIMERAWL
                case 0x34u: return timer_intr_;
                case 0x38u: return timer_inte_;
                case 0x3Cu: return timer_intf_;
                case 0x40u: return (timer_intr_ | timer_intf_) & timer_inte_;
                default: return 0u;
            }

        case BASE_WATCHDOG:
            if (off == 0x00u) return watchdog_ctrl_;
            if (off == 0x0Cu && (off >> 2) < 16u) return 0u;
            if (off == 0x2Cu) return watchdog_tick_ | ((watchdog_tick_ & (1u << 9)) ? (1u << 10) : 0u); // RUNNING
            if (off >= 0x0Cu && off < 0x2Cu) return watchdog_scratch_[(off - 0x0Cu) >> 2];
            return 0u;

        case BASE_ROSC:
            if (off == 0x18u) return (1u << 31) | (1u << 12); // STABLE | ENABLED
            if (off == 0x1Cu) return 1u; // RANDOMBIT
            return 0u;

        case BASE_VREG:
            if (off == 0x00u) return (1u << 12) | 0xB1u; // ROK=1
            return 0u;

        case BASE_TBMAN:
            return 0u;

        default:
            return 0u;
    }
}

void Peripherals::write_block_raw(uint32_t base, uint32_t off, uint32_t val) {
    switch (base) {
        case BASE_CLOCKS:
            if (off < 0x78u) {
                uint32_t idx = off / 12u;
                uint32_t sub = off % 12u;
                if (idx < 10u) {
                    if (sub == 0u) clocks_ctrl_[idx] = val;
                    else if (sub == 4u) clocks_div_[idx] = val;
                }
            }
            break;

        case BASE_RESETS:
            if (off == 0x00u) resets_reset_ = val & 0x01FFFFFFu;
            break;

        case BASE_IO_BANK0:
            if (off < 30u * 8u && (off & 4u) == 4u) io_bank0_ctrl_[off >> 3] = val;
            break;

        case BASE_IO_QSPI:
            if (off < 6u * 8u && (off & 4u) == 4u) io_qspi_ctrl_[off >> 3] = val;
            break;

        case BASE_PADS_B0:
            if ((off >> 2) < 32u) pads_bank0_[off >> 2] = val;
            break;

        case BASE_PADS_QS:
            if ((off >> 2) < 8u) pads_qspi_[off >> 2] = val;
            break;

        case BASE_XOSC:
            if (off == 0x00u) xosc_ctrl_ = val;
            break;

        case BASE_PLL_SYS:
            if ((off >> 2) < 4u) pll_sys_[off >> 2] = val;
            break;

        case BASE_PLL_USB:
            if ((off >> 2) < 4u) pll_usb_[off >> 2] = val;
            break;

        case BASE_UART0:
        case BASE_UART1: {
            int idx = (base == BASE_UART0) ? 0 : 1;
            auto &u = uart_[idx];
            switch (off) {
                case 0x00u: // UARTDR TX
                    if (idx == 0 && uart_console_ && console_) {
                        console_->tx_byte(static_cast<uint8_t>(val & 0xFFu));
                    }
                    break;
                case 0x24u: u.ibrd = val; break;
                case 0x28u: u.fbrd = val; break;
                case 0x2Cu: u.lcr_h = val; break;
                case 0x30u: u.cr = val; break;
                case 0x38u: u.imsc = val; update_uart_irq(idx); break;
                case 0x44u: u.ris &= ~val; update_uart_irq(idx); break;
                default: break;
            }
            break;
        }

        case BASE_SPI0:
        case BASE_SPI1: {
            int idx = (base == BASE_SPI0) ? 0 : 1;
            auto &s = spi_[idx];
            switch (off) {
                case 0x00u: s.cr0 = val; break;
                case 0x04u: s.cr1 = val; break;
                case 0x08u: { // SSPDR TX -> exchange with attached SPI device (SD card on SPI0)
                    uint8_t tx = static_cast<uint8_t>(val & 0xFFu);
                    uint8_t rx = 0xFFu;
                    if (idx == 0 && sd_) {
                        rx = sd_->transfer_byte(tx);
                    }
                    if (s.rx_fifo.size() < 16u) s.rx_fifo.push_back(rx);
                    break;
                }
                case 0x10u: s.cpsr = val; break;
                case 0x14u: s.imsc = val; break;
                default: break;
            }
            break;
        }

        case BASE_I2C0:
        case BASE_I2C1: {
            int idx = (base == BASE_I2C0) ? 0 : 1;
            auto &ic = i2c_[idx];
            switch (off) {
                case 0x00u: ic.con = val; break;
                case 0x04u:
                    ic.tar = val & 0x3FFu;
                    if (idx == 1 && ds1307_) ds1307_->start_transaction();
                    break;
                case 0x6Cu:
                    ic.enable = val;
                    if ((val & 1u) == 0u) ic.rx_fifo.clear();
                    break;
                case 0x10u: { // IC_DATA_CMD
                    bool is_read = (val & (1u << 8)) != 0u;
                    bool is_stop = (val & (1u << 9)) != 0u;
                    bool is_restart = (val & (1u << 10)) != 0u;
                    if (is_restart && idx == 1 && ds1307_ && ic.tar == VirtualDs1307::I2C_ADDR) {
                        // DS1307 repeated-start keeps reg_ptr_ intact
                    }
                    if (idx == 1 && ds1307_ && ds1307_->enabled() && ic.tar == VirtualDs1307::I2C_ADDR) {
                        if (is_read) {
                            ic.rx_fifo.push_back(ds1307_->read_byte());
                        } else {
                            ds1307_->write_byte(static_cast<uint8_t>(val & 0xFFu));
                        }
                        if (is_stop) {
                            ic.raw_intr_stat |= (1u << 9); // STOP_DET
                            ds1307_->start_transaction();
                        }
                    } else {
                        // NACK: no I2C device at this address
                        ic.tx_abrt_source |= 1u; // ABRT_7B_ADDR_NOACK
                        ic.raw_intr_stat |= (1u << 6) | (1u << 9); // TX_ABRT | STOP_DET
                    }
                    break;
                }
                default: break;
            }
            break;
        }

        case BASE_TIMER:
            switch (off) {
                case 0x00u: time_us_ = (time_us_ & 0xFFFFFFFFULL) | (static_cast<uint64_t>(val) << 32); break;
                case 0x04u: time_us_ = (time_us_ & 0xFFFFFFFF00000000ULL) | val; break;
                case 0x10u: case 0x14u: case 0x18u: case 0x1Cu: {
                    uint32_t idx = (off - 0x10u) >> 2;
                    timer_alarm_[idx] = val;
                    timer_armed_ |= (1u << idx);
                    break;
                }
                case 0x20u: timer_armed_ &= ~val; break; // W1C
                case 0x34u: timer_intr_ &= ~val; update_timer_irqs(); break; // W1C
                case 0x38u: timer_inte_ = val & 0xFu; update_timer_irqs(); break;
                case 0x3Cu: timer_intf_ = val & 0xFu; update_timer_irqs(); break;
                default: break;
            }
            break;

        case BASE_WATCHDOG:
            if (off == 0x00u) watchdog_ctrl_ = val;
            else if (off == 0x2Cu) watchdog_tick_ = val;
            else if (off >= 0x0Cu && off < 0x2Cu) watchdog_scratch_[(off - 0x0Cu) >> 2] = val;
            break;

        default:
            break;
    }
}

uint32_t Peripherals::apb_read32(uint32_t addr) {
    uint32_t base = addr & 0xFFFFC000u;
    uint32_t off  = addr & 0x00000FFCu;
    return read_block_raw(base, off);
}

void Peripherals::apb_write32(uint32_t addr, uint32_t val) {
    uint32_t base  = addr & 0xFFFFC000u;
    uint32_t alias = (addr >> 12) & 0x3u;
    uint32_t off   = addr & 0x00000FFCu;

    // Special handling for W1C registers under atomic SET/CLR aliases
    if (base == BASE_TIMER && (off == 0x20u || off == 0x34u)) {
        if (alias == 0u || alias == 3u) { // normal or CLR clears bits
            write_block_raw(base, off, val);
        }
        return;
    }

    if (alias == 0u) {
        write_block_raw(base, off, val);
    } else {
        uint32_t cur = read_block_raw(base, off);
        uint32_t next = cur;
        if (alias == 1u)      next = cur ^ val;
        else if (alias == 2u) next = cur | val;
        else if (alias == 3u) next = cur & ~val;
        write_block_raw(base, off, next);
    }
}

void Peripherals::dma_trigger(int ch) {
    if (!bus_ || ch < 0 || ch >= 12) return;
    auto &c = dma_ch_[ch];
    if ((c.ctrl & 1u) == 0u) return; // EN=0
    uint32_t size_code = (c.ctrl >> 2) & 3u;
    uint32_t step = 1u << size_code;
    bool incr_r = (c.ctrl & (1u << 4)) != 0u;
    bool incr_w = (c.ctrl & (1u << 5)) != 0u;
    uint32_t count = c.trans_count;

    for (uint32_t i = 0; i < count; i++) {
        if (step == 1u)      bus_->write8(c.write_addr, bus_->read8(c.read_addr));
        else if (step == 2u) bus_->write16(c.write_addr, bus_->read16(c.read_addr));
        else                 bus_->write32(c.write_addr, bus_->read32(c.read_addr));
        if (incr_r) c.read_addr += step;
        if (incr_w) c.write_addr += step;
    }
    c.trans_count = 0;
    dma_intr_ |= (1u << ch);
}

uint32_t Peripherals::dma_read32(uint32_t addr) {
    uint32_t off = addr & 0x0FFCu;
    if (off < 12u * 0x40u) {
        int ch = static_cast<int>(off >> 6);
        uint32_t reg = off & 0x3Cu;
        auto &c = dma_ch_[ch];
        switch (reg) {
            case 0x00u: case 0x1Cu: case 0x2Cu: case 0x3Cu: return c.read_addr;
            case 0x04u: case 0x18u: case 0x28u: case 0x34u: return c.write_addr;
            case 0x08u: case 0x14u: case 0x24u: case 0x38u: return c.trans_count;
            case 0x0Cu: case 0x10u: case 0x20u: case 0x30u: return c.ctrl & ~(1u << 24); // BUSY=0
            default: return 0u;
        }
    }
    if (off == 0x400u) return dma_intr_;
    if (off == 0x404u) return dma_inte0_;
    if (off == 0x40Cu) return dma_intr_ & dma_inte0_;
    if (off == 0x414u) return dma_inte1_;
    if (off == 0x41Cu) return dma_intr_ & dma_inte1_;
    return 0u;
}

void Peripherals::dma_write32(uint32_t addr, uint32_t val) {
    uint32_t off = addr & 0x0FFCu;
    if (off < 12u * 0x40u) {
        int ch = static_cast<int>(off >> 6);
        uint32_t reg = off & 0x3Cu;
        auto &c = dma_ch_[ch];
        switch (reg) {
            case 0x00u: c.read_addr = val; break;
            case 0x04u: c.write_addr = val; break;
            case 0x08u: c.trans_count = val; break;
            case 0x0Cu: c.ctrl = val; dma_trigger(ch); break;
            case 0x10u: c.ctrl = val; break;
            case 0x14u: c.read_addr = val; break;
            case 0x18u: c.write_addr = val; break;
            case 0x1Cu: c.trans_count = val; dma_trigger(ch); break;
            case 0x20u: c.ctrl = val; break;
            case 0x24u: c.trans_count = val; break;
            case 0x28u: c.read_addr = val; break;
            case 0x2Cu: c.write_addr = val; dma_trigger(ch); break;
            case 0x30u: c.ctrl = val; break;
            case 0x34u: c.write_addr = val; break;
            case 0x38u: c.trans_count = val; break;
            case 0x3Cu: c.read_addr = val; dma_trigger(ch); break;
            default: break;
        }
        return;
    }
    if (off == 0x400u || off == 0x40Cu || off == 0x41Cu) dma_intr_ &= ~val;
    else if (off == 0x404u) dma_inte0_ = val;
    else if (off == 0x414u) dma_inte1_ = val;
    else if (off == 0x430u) { // MULTI_CHAN_TRIGGER
        for (int ch = 0; ch < 12; ch++) {
            if (val & (1u << ch)) dma_trigger(ch);
        }
    }
}

} // namespace rp2040
