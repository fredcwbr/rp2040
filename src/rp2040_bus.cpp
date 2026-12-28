#include "rp2040_bus.h"
#include "rp2040_cpu.h"
#include "rp2040_periph.h"
#include "rp2040_usb.h"
#include "rp2040_pio.h"
#include <cmath>
#include <cstdio>
#include <cstring>

namespace rp2040 {

namespace {

// Synthetic BootROM trap IDs (executed via BKPT #id inside 0x00000000..0x00003FFF)
enum RomTrap : uint8_t {
    TRAP_TABLE_LOOKUP = 0x01,
    TRAP_POPCOUNT32   = 0x02,
    TRAP_REVERSE32    = 0x03,
    TRAP_CLZ32        = 0x04,
    TRAP_CTZ32        = 0x05,
    TRAP_MEMSET       = 0x06,
    TRAP_MEMSET4      = 0x07,
    TRAP_MEMCPY       = 0x08,
    TRAP_MEMCPY44     = 0x09,
    TRAP_NOOP_OK      = 0x0A, // connect_internal_flash, flash_exit_xip, flash_flush_cache, flash_enter_cmd_xip
    TRAP_USB_BOOT     = 0x0B,

    // Soft-float ROM table functions ('S','F')
    TRAP_FADD = 0x20, TRAP_FSUB, TRAP_FMUL, TRAP_FDIV,
    TRAP_FSQRT, TRAP_F2INT, TRAP_F2FIX, TRAP_F2UINT, TRAP_F2UFIX,
    TRAP_INT2F, TRAP_FIX2F, TRAP_UINT2F, TRAP_UFIX2F,
    TRAP_FCOS, TRAP_FSIN, TRAP_FTAN, TRAP_FEXP, TRAP_FLN,
    TRAP_FCMP, TRAP_FATAN2, TRAP_F2INT64, TRAP_F2FIX64,
    TRAP_F2UINT64, TRAP_F2UFIX64, TRAP_INT642F, TRAP_FIX642F,
    TRAP_UINT642F, TRAP_UFIX642F, TRAP_F2D,

    // Soft-double ROM table functions ('S','D')
    TRAP_DADD = 0x40, TRAP_DSUB, TRAP_DMUL, TRAP_DDIV,
    TRAP_DSQRT, TRAP_D2INT, TRAP_D2FIX, TRAP_D2UINT, TRAP_D2UFIX,
    TRAP_INT2D, TRAP_FIX2D, TRAP_UINT2D, TRAP_UFIX2D,
    TRAP_DCOS, TRAP_DSIN, TRAP_DTAN, TRAP_DEXP, TRAP_DLN,
    TRAP_DCMP, TRAP_DATAN2, TRAP_D2INT64, TRAP_D2FIX64,
    TRAP_D2UINT64, TRAP_D2UFIX64, TRAP_INT642D, TRAP_FIX642D,
    TRAP_UINT642D, TRAP_UFIX642D, TRAP_D2F
};

inline uint16_t rom_code(char c1, char c2) {
    return static_cast<uint16_t>(static_cast<uint8_t>(c1) | (static_cast<uint16_t>(static_cast<uint8_t>(c2)) << 8));
}

inline float bits_to_f(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }
inline uint32_t f_to_bits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
inline double bits_to_d(uint32_t lo, uint32_t hi) {
    uint64_t u = static_cast<uint64_t>(lo) | (static_cast<uint64_t>(hi) << 32);
    double d; std::memcpy(&d, &u, 8); return d;
}
inline void d_to_regs(double d, CortexM0Plus &cpu) {
    uint64_t u; std::memcpy(&u, &d, 8);
    cpu.set_reg(0, static_cast<uint32_t>(u & 0xFFFFFFFFu));
    cpu.set_reg(1, static_cast<uint32_t>(u >> 32));
}

} // namespace

Bus::Bus()
    : rom_(ROM_SIZE, 0),
      flash_(FLASH_SIZE, 0xFF),
      xip_sram_(XIP_SRAM_SIZE, 0),
      sram_(SRAM_SIZE, 0) {
    init_synthetic_bootrom();
}

void Bus::attach(CortexM0Plus *cpu, Peripherals *periph, UsbController *usb,
                 PioBlock *pio0, PioBlock *pio1) {
    cpu_ = cpu;
    periph_ = periph;
    usb_ = usb;
    pio0_ = pio0;
    pio1_ = pio1;
}

void Bus::reset() {
    std::memset(xip_sram_.data(), 0, xip_sram_.size());
    std::memset(sram_.data(), 0, sram_.size());
    gpio_out_ = 0;
    gpio_oe_ = 0;
    gpio_in_ext_ = 0xFFFFFFFFu;
    spinlocks_ = 0;
    div_udividend_ = 0;
    div_udivisor_ = 1;
    div_sdividend_ = 0;
    div_sdivisor_ = 1;
    div_quotient_ = 0;
    div_remainder_ = 0;
    div_csr_ = 1;
    std::memset(ssi_regs_, 0, sizeof(ssi_regs_));
    ssi_rx_head_ = ssi_rx_tail_ = 0;
    ssi_tx_count_ = 0;
    ssi_cmd_ = 0;
}

void Bus::init_synthetic_bootrom() {
    std::memset(rom_.data(), 0, rom_.size());

    auto put16 = [&](uint32_t off, uint16_t v) {
        rom_[off]     = static_cast<uint8_t>(v & 0xFFu);
        rom_[off + 1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    };
    auto put32 = [&](uint32_t off, uint32_t v) {
        put16(off, static_cast<uint16_t>(v & 0xFFFFu));
        put16(off + 2, static_cast<uint16_t>(v >> 16));
    };

    // RP2040 BootROM header (Datasheet 2.8.3)
    rom_[0x10] = 'M';
    rom_[0x11] = 'u';
    rom_[0x12] = 0x01;
    rom_[0x13] = 0x02; // RP2040 B1/B2 BootROM v2

    constexpr uint16_t FUNC_TABLE_ADDR = 0x0100u;
    constexpr uint16_t DATA_TABLE_ADDR = 0x0200u;
    constexpr uint16_t SF_TABLE_ADDR   = 0x0300u;
    constexpr uint16_t SD_TABLE_ADDR   = 0x0400u;
    uint16_t stub_pc = 0x0080u;

    auto emit_stub = [&](uint8_t trap_id) -> uint16_t {
        uint16_t addr = stub_pc;
        put16(stub_pc, static_cast<uint16_t>(0xBE00u | trap_id)); // BKPT #trap_id
        put16(stub_pc + 2u, 0x4770u);                              // BX LR
        stub_pc += 4u;
        return static_cast<uint16_t>(addr | 1u); // Thumb bit
    };

    uint16_t lookup_fn = emit_stub(TRAP_TABLE_LOOKUP);
    put16(0x14, FUNC_TABLE_ADDR);
    put16(0x16, DATA_TABLE_ADDR);
    put16(0x18, lookup_fn);

    // Build function table
    uint32_t ft = FUNC_TABLE_ADDR;
    auto add_func = [&](char c1, char c2, uint8_t trap_id) {
        put16(ft, rom_code(c1, c2));
        put16(ft + 2, emit_stub(trap_id));
        ft += 4;
    };
    add_func('P', '3', TRAP_POPCOUNT32);
    add_func('R', '3', TRAP_REVERSE32);
    add_func('L', '3', TRAP_CLZ32);
    add_func('T', '3', TRAP_CTZ32);
    add_func('M', 'S', TRAP_MEMSET);
    add_func('S', '4', TRAP_MEMSET4);
    add_func('M', 'C', TRAP_MEMCPY);
    add_func('C', '4', TRAP_MEMCPY44);
    add_func('I', 'F', TRAP_NOOP_OK);
    add_func('E', 'X', TRAP_NOOP_OK);
    add_func('F', 'C', TRAP_NOOP_OK);
    add_func('C', 'X', TRAP_NOOP_OK);
    add_func('R', 'E', TRAP_NOOP_OK);
    add_func('R', 'P', TRAP_NOOP_OK);
    add_func('U', 'B', TRAP_USB_BOOT);
    put16(ft, 0);

    // Soft-float table ('S','F') — 29 function pointers (RP2040 BootROM v2 order)
    stub_pc = 0x0500u;
    const uint8_t sf_traps[] = {
        TRAP_FADD, TRAP_FSUB, TRAP_FMUL, TRAP_FDIV,
        TRAP_NOOP_OK, TRAP_NOOP_OK, TRAP_FSQRT,
        TRAP_F2INT, TRAP_F2FIX, TRAP_F2UINT, TRAP_F2UFIX,
        TRAP_INT2F, TRAP_FIX2F, TRAP_UINT2F, TRAP_UFIX2F,
        TRAP_FCOS, TRAP_FSIN, TRAP_FTAN, TRAP_NOOP_OK, TRAP_FEXP, TRAP_FLN,
        TRAP_FCMP, TRAP_FATAN2, TRAP_F2INT64, TRAP_F2FIX64,
        TRAP_F2UINT64, TRAP_F2UFIX64, TRAP_INT642F, TRAP_FIX642F,
        TRAP_UINT642F, TRAP_UFIX642F, TRAP_F2D
    };
    for (size_t i = 0; i < sizeof(sf_traps); i++) {
        put32(SF_TABLE_ADDR + static_cast<uint32_t>(i * 4u), emit_stub(sf_traps[i]));
    }

    // Soft-double table ('S','D') — 32 function pointers (RP2040 BootROM v2 order)
    const uint8_t sd_traps[] = {
        TRAP_DADD, TRAP_DSUB, TRAP_DMUL, TRAP_DDIV,
        TRAP_NOOP_OK, TRAP_NOOP_OK, TRAP_DSQRT,
        TRAP_D2INT, TRAP_D2FIX, TRAP_D2UINT, TRAP_D2UFIX,
        TRAP_INT2D, TRAP_FIX2D, TRAP_UINT2D, TRAP_UFIX2D,
        TRAP_DCOS, TRAP_DSIN, TRAP_DTAN, TRAP_NOOP_OK, TRAP_DEXP, TRAP_DLN,
        TRAP_DCMP, TRAP_DATAN2, TRAP_D2INT64, TRAP_D2FIX64,
        TRAP_D2UINT64, TRAP_D2UFIX64, TRAP_INT642D, TRAP_FIX642D,
        TRAP_UINT642D, TRAP_UFIX642D, TRAP_D2F
    };
    for (size_t i = 0; i < sizeof(sd_traps); i++) {
        put32(SD_TABLE_ADDR + static_cast<uint32_t>(i * 4u), emit_stub(sd_traps[i]));
    }

    // Build data table
    uint32_t dt = DATA_TABLE_ADDR;
    put16(dt, rom_code('S', 'F')); put16(dt + 2, SF_TABLE_ADDR); dt += 4;
    put16(dt, rom_code('S', 'D')); put16(dt + 2, SD_TABLE_ADDR); dt += 4;
    put16(dt, 0);
}

bool Bus::handle_bootrom_trap(CortexM0Plus &cpu, uint8_t trap_id) {
    uint32_t r0 = cpu.reg(0);
    uint32_t r1 = cpu.reg(1);
    uint32_t r2 = cpu.reg(2);
    uint32_t r3 = cpu.reg(3);

    switch (trap_id) {
        case TRAP_TABLE_LOOKUP: {
            uint32_t table = r0;
            uint16_t code = static_cast<uint16_t>(r1 & 0xFFFFu);
            uint32_t found = 0;
            for (uint32_t i = 0; i < 64u; i++) {
                uint16_t entry_code = read16(table + i * 4u);
                if (entry_code == 0u) break;
                if (entry_code == code) {
                    found = read16(table + i * 4u + 2u);
                    break;
                }
            }
            cpu.set_reg(0, found);
            return true;
        }
        case TRAP_POPCOUNT32:
            cpu.set_reg(0, static_cast<uint32_t>(__builtin_popcount(r0)));
            return true;
        case TRAP_REVERSE32: {
            uint32_t v = r0, rev = 0;
            for (int i = 0; i < 32; i++) rev = (rev << 1) | ((v >> i) & 1u);
            cpu.set_reg(0, rev);
            return true;
        }
        case TRAP_CLZ32:
            cpu.set_reg(0, r0 ? static_cast<uint32_t>(__builtin_clz(r0)) : 32u);
            return true;
        case TRAP_CTZ32:
            cpu.set_reg(0, r0 ? static_cast<uint32_t>(__builtin_ctz(r0)) : 32u);
            return true;
        case TRAP_MEMSET:
            for (uint32_t i = 0; i < r2; i++) write8(r0 + i, static_cast<uint8_t>(r1));
            cpu.set_reg(0, r0);
            return true;
        case TRAP_MEMSET4: {
            uint32_t b = r1 & 0xFFu;
            uint32_t w = b | (b << 8) | (b << 16) | (b << 24);
            for (uint32_t i = 0; i + 4u <= r2; i += 4u) write32(r0 + i, w);
            cpu.set_reg(0, r0);
            return true;
        }
        case TRAP_MEMCPY:
            for (uint32_t i = 0; i < r2; i++) write8(r0 + i, read8(r1 + i));
            cpu.set_reg(0, r0);
            return true;
        case TRAP_MEMCPY44:
            for (uint32_t i = 0; i + 4u <= r2; i += 4u) write32(r0 + i, read32(r1 + i));
            cpu.set_reg(0, r0);
            return true;
        case TRAP_NOOP_OK:
            return true;
        case TRAP_USB_BOOT:
            std::fprintf(stderr, "[RP2040] Firmware requested reset_usb_boot -> halting.\n");
            return false;

        // Float operations
        case TRAP_FADD:  cpu.set_reg(0, f_to_bits(bits_to_f(r0) + bits_to_f(r1))); return true;
        case TRAP_FSUB:  cpu.set_reg(0, f_to_bits(bits_to_f(r0) - bits_to_f(r1))); return true;
        case TRAP_FMUL:  cpu.set_reg(0, f_to_bits(bits_to_f(r0) * bits_to_f(r1))); return true;
        case TRAP_FDIV:  cpu.set_reg(0, f_to_bits(bits_to_f(r0) / bits_to_f(r1))); return true;
        case TRAP_FSQRT: cpu.set_reg(0, f_to_bits(std::sqrt(bits_to_f(r0)))); return true;
        case TRAP_F2INT: cpu.set_reg(0, static_cast<uint32_t>(static_cast<int32_t>(bits_to_f(r0)))); return true;
        case TRAP_F2UINT:cpu.set_reg(0, static_cast<uint32_t>(bits_to_f(r0))); return true;
        case TRAP_INT2F: cpu.set_reg(0, f_to_bits(static_cast<float>(static_cast<int32_t>(r0)))); return true;
        case TRAP_UINT2F:cpu.set_reg(0, f_to_bits(static_cast<float>(r0))); return true;
        case TRAP_F2D:   d_to_regs(static_cast<double>(bits_to_f(r0)), cpu); return true;
        case TRAP_FCMP: {
            float a = bits_to_f(r0), b = bits_to_f(r1);
            cpu.set_reg(0, (a < b) ? 0xFFFFFFFFu : ((a > b) ? 1u : 0u));
            return true;
        }

        // Double operations
        case TRAP_DADD:  d_to_regs(bits_to_d(r0, r1) + bits_to_d(r2, r3), cpu); return true;
        case TRAP_DSUB:  d_to_regs(bits_to_d(r0, r1) - bits_to_d(r2, r3), cpu); return true;
        case TRAP_DMUL:  d_to_regs(bits_to_d(r0, r1) * bits_to_d(r2, r3), cpu); return true;
        case TRAP_DDIV:  d_to_regs(bits_to_d(r0, r1) / bits_to_d(r2, r3), cpu); return true;
        case TRAP_DSQRT: d_to_regs(std::sqrt(bits_to_d(r0, r1)), cpu); return true;
        case TRAP_D2INT: cpu.set_reg(0, static_cast<uint32_t>(static_cast<int32_t>(bits_to_d(r0, r1)))); return true;
        case TRAP_D2UINT:cpu.set_reg(0, static_cast<uint32_t>(bits_to_d(r0, r1))); return true;
        case TRAP_INT2D: d_to_regs(static_cast<double>(static_cast<int32_t>(r0)), cpu); return true;
        case TRAP_UINT2D:d_to_regs(static_cast<double>(r0), cpu); return true;
        case TRAP_D2F:   cpu.set_reg(0, f_to_bits(static_cast<float>(bits_to_d(r0, r1)))); return true;
        case TRAP_DCMP: {
            double a = bits_to_d(r0, r1), b = bits_to_d(r2, r3);
            cpu.set_reg(0, (a < b) ? 0xFFFFFFFFu : ((a > b) ? 1u : 0u));
            return true;
        }
        default:
            return true;
    }
}

void Bus::set_gpio_in_pin(uint32_t pin, bool high) {
    if (pin >= 30u) return;
    if (high) gpio_in_ext_ |= (1u << pin);
    else      gpio_in_ext_ &= ~(1u << pin);
}

uint32_t Bus::sio_read32(uint32_t off) {
    if (off >= 0x100u && off < 0x180u) { // Hardware spinlocks 0..31
        uint32_t idx = (off - 0x100u) >> 2;
        uint32_t bit = 1u << idx;
        if ((spinlocks_ & bit) == 0u) {
            spinlocks_ |= bit;
            return bit;
        }
        return 0u;
    }
    switch (off) {
        case 0x000u: return 0u; // CPUID = Core 0
        case 0x004u: return gpio_in();
        case 0x008u: return 0x3Fu; // GPIO_HI_IN (QSPI)
        case 0x010u: return gpio_out_;
        case 0x020u: return gpio_oe_;
        case 0x050u: return 0x02u; // FIFO_ST (RDY=1, VLD=0)
        case 0x058u: return 0u;    // FIFO_RD
        case 0x060u: return div_udividend_;
        case 0x064u: return div_udivisor_;
        case 0x068u: return static_cast<uint32_t>(div_sdividend_);
        case 0x06Cu: return static_cast<uint32_t>(div_sdivisor_);
        case 0x070u: div_csr_ &= ~2u; return div_quotient_;
        case 0x074u: return div_remainder_;
        case 0x078u: return div_csr_;
        default: return 0u;
    }
}

void Bus::sio_write32(uint32_t off, uint32_t val) {
    if (off >= 0x100u && off < 0x180u) {
        uint32_t idx = (off - 0x100u) >> 2;
        spinlocks_ &= ~(1u << idx);
        return;
    }
    bool gpio_changed = false;
    switch (off) {
        case 0x010u: gpio_out_ = val; gpio_changed = true; break;
        case 0x014u: gpio_out_ |= val; gpio_changed = true; break;
        case 0x018u: gpio_out_ &= ~val; gpio_changed = true; break;
        case 0x01Cu: gpio_out_ ^= val; gpio_changed = true; break;
        case 0x020u: gpio_oe_ = val; gpio_changed = true; break;
        case 0x024u: gpio_oe_ |= val; gpio_changed = true; break;
        case 0x028u: gpio_oe_ &= ~val; gpio_changed = true; break;
        case 0x02Cu: gpio_oe_ ^= val; gpio_changed = true; break;
        case 0x060u: // DIV_UDIVIDEND
            div_udividend_ = val;
            if (div_udivisor_ == 0u) { div_quotient_ = 0xFFFFFFFFu; div_remainder_ = div_udividend_; }
            else { div_quotient_ = div_udividend_ / div_udivisor_; div_remainder_ = div_udividend_ % div_udivisor_; }
            div_csr_ = 3u;
            break;
        case 0x064u: // DIV_UDIVISOR
            div_udivisor_ = val;
            if (div_udivisor_ == 0u) { div_quotient_ = 0xFFFFFFFFu; div_remainder_ = div_udividend_; }
            else { div_quotient_ = div_udividend_ / div_udivisor_; div_remainder_ = div_udividend_ % div_udivisor_; }
            div_csr_ = 3u;
            break;
        case 0x068u: // DIV_SDIVIDEND
            div_sdividend_ = static_cast<int32_t>(val);
            if (div_sdivisor_ == 0) {
                div_quotient_ = (div_sdividend_ < 0) ? 1u : 0xFFFFFFFFu;
                div_remainder_ = static_cast<uint32_t>(div_sdividend_);
            } else if (div_sdividend_ == INT32_MIN && div_sdivisor_ == -1) {
                div_quotient_ = static_cast<uint32_t>(INT32_MIN);
                div_remainder_ = 0;
            } else {
                div_quotient_ = static_cast<uint32_t>(div_sdividend_ / div_sdivisor_);
                div_remainder_ = static_cast<uint32_t>(div_sdividend_ % div_sdivisor_);
            }
            div_csr_ = 3u;
            break;
        case 0x06Cu: // DIV_SDIVISOR
            div_sdivisor_ = static_cast<int32_t>(val);
            if (div_sdivisor_ == 0) {
                div_quotient_ = (div_sdividend_ < 0) ? 1u : 0xFFFFFFFFu;
                div_remainder_ = static_cast<uint32_t>(div_sdividend_);
            } else if (div_sdividend_ == INT32_MIN && div_sdivisor_ == -1) {
                div_quotient_ = static_cast<uint32_t>(INT32_MIN);
                div_remainder_ = 0;
            } else {
                div_quotient_ = static_cast<uint32_t>(div_sdividend_ / div_sdivisor_);
                div_remainder_ = static_cast<uint32_t>(div_sdividend_ % div_sdivisor_);
            }
            div_csr_ = 3u;
            break;
        case 0x070u: div_quotient_ = val; div_csr_ = 3u; break;
        case 0x074u: div_remainder_ = val; div_csr_ = 3u; break;
        default: break;
    }
    if (gpio_changed && gpio_cb_) {
        gpio_cb_(gpio_cb_ctx_, gpio_out_, gpio_oe_);
    }
}

void Bus::ssi_handle_tx(uint8_t tx_byte) {
    uint8_t rx = 0xFFu;
    if (ssi_tx_count_ == 0u) {
        ssi_cmd_ = tx_byte;
    }
    uint32_t cmd_len = 1u;
    if (ssi_cmd_ == 0x05u) {
        // Read Status Register 1: WIP=0 (ready)
        cmd_len = 2u;
        if (ssi_tx_count_ == 1u) rx = 0x00u;
    } else if (ssi_cmd_ == 0x35u) {
        // Read Status Register 2: QE=1 (0x02)
        cmd_len = 2u;
        if (ssi_tx_count_ == 1u) rx = 0x02u;
    } else if (ssi_cmd_ == 0x4Bu) {
        // Flash Read Unique ID (0x4B): 1 cmd + 4 dummy bytes + 8 UID bytes
        cmd_len = 13u;
        if (ssi_tx_count_ >= 5u && ssi_tx_count_ < 13u) {
            uint32_t idx = ssi_tx_count_ - 5u;
            rx = static_cast<uint8_t>((flash_uid_ >> ((7u - idx) * 8u)) & 0xFFu);
        }
    } else if (ssi_cmd_ == 0x9Fu) {
        // JEDEC ID: Winbond W25Q128JV (16 MB)
        cmd_len = 4u;
        static const uint8_t jedec[3] = { 0xEF, 0x40, 0x18 };
        if (ssi_tx_count_ >= 1u && ssi_tx_count_ <= 3u) rx = jedec[ssi_tx_count_ - 1u];
    } else if (ssi_cmd_ == 0x01u) {
        cmd_len = 3u;
    } else if (ssi_cmd_ == 0xEBu) {
        cmd_len = 2u;
    }
    ssi_tx_count_++;
    if (ssi_tx_count_ >= cmd_len) {
        ssi_tx_count_ = 0u;
    }
    ssi_rx_fifo_[ssi_rx_tail_ & 31u] = rx;
    ssi_rx_tail_++;
}

uint32_t Bus::ssi_read32(uint32_t off) {
    if (off == 0x28u) { // SR: TFNF (bit1) | TFE (bit2) | RFNE (bit3 if rx available)
        uint32_t sr = 0x06u;
        if (ssi_rx_head_ != ssi_rx_tail_) sr |= 0x08u;
        return sr;
    }
    if (off == 0x60u) { // DR0
        if (ssi_rx_head_ != ssi_rx_tail_) {
            uint8_t v = ssi_rx_fifo_[ssi_rx_head_ & 31u];
            ssi_rx_head_++;
            return v;
        }
        return 0xFFu;
    }
    if (off < sizeof(ssi_regs_)) return ssi_regs_[off >> 2];
    return 0u;
}

void Bus::ssi_write32(uint32_t off, uint32_t val) {
    if (off == 0x60u) { // DR0
        ssi_handle_tx(static_cast<uint8_t>(val & 0xFFu));
        return;
    }
    if (off == 0x08u) { // SSIENR — re-enabling resets command state
        if ((val & 1u) == 0u) {
            ssi_tx_count_ = 0;
            ssi_rx_head_ = ssi_rx_tail_ = 0;
        }
    }
    if (off < sizeof(ssi_regs_)) ssi_regs_[off >> 2] = val;
}

uint8_t Bus::read8(uint32_t addr) {
    if (addr < ROM_SIZE) return rom_[addr];
    if (addr >= 0x10000000u && addr < 0x14000000u) {
        uint32_t off = addr & 0x00FFFFFFu;
        return flash_[off];
    }
    if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
        return xip_sram_[addr - XIP_SRAM_BASE];
    }
    if (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM_SIZE) {
        return sram_[addr - SRAM_BASE];
    }
    if (usb_ && addr >= UsbController::DPRAM_BASE && addr < UsbController::DPRAM_BASE + UsbController::DPRAM_SIZE) {
        return usb_->dpram_read8(addr - UsbController::DPRAM_BASE);
    }
    uint32_t w = read32(addr & ~3u);
    return static_cast<uint8_t>((w >> ((addr & 3u) * 8u)) & 0xFFu);
}

uint16_t Bus::read16(uint32_t addr) {
    if (addr < ROM_SIZE - 1u) {
        return static_cast<uint16_t>(rom_[addr]) | (static_cast<uint16_t>(rom_[addr + 1u]) << 8);
    }
    if (addr >= 0x10000000u && addr < 0x14000000u) {
        uint32_t off = addr & 0x00FFFFFFu;
        return static_cast<uint16_t>(flash_[off]) | (static_cast<uint16_t>(flash_[(off + 1u) & 0x00FFFFFFu]) << 8);
    }
    if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE - 1u) {
        uint32_t off = addr - XIP_SRAM_BASE;
        return static_cast<uint16_t>(xip_sram_[off]) | (static_cast<uint16_t>(xip_sram_[off + 1u]) << 8);
    }
    if (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM_SIZE - 1u) {
        uint32_t off = addr - SRAM_BASE;
        return static_cast<uint16_t>(sram_[off]) | (static_cast<uint16_t>(sram_[off + 1u]) << 8);
    }
    if (usb_ && addr >= UsbController::DPRAM_BASE && addr < UsbController::DPRAM_BASE + UsbController::DPRAM_SIZE) {
        return usb_->dpram_read16(addr - UsbController::DPRAM_BASE);
    }
    uint32_t w = read32(addr & ~3u);
    return static_cast<uint16_t>((w >> ((addr & 2u) * 8u)) & 0xFFFFu);
}

uint32_t Bus::read32(uint32_t addr) {
    addr &= ~3u;
    if (addr < ROM_SIZE) {
        uint32_t v; std::memcpy(&v, &rom_[addr], 4); return v;
    }
    if (addr >= 0x10000000u && addr < 0x14000000u) {
        uint32_t off = addr & 0x00FFFFFFu;
        uint32_t v; std::memcpy(&v, &flash_[off], 4); return v;
    }
    if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
        uint32_t v; std::memcpy(&v, &xip_sram_[addr - XIP_SRAM_BASE], 4); return v;
    }
    if (addr >= 0x18000000u && addr < 0x18000100u) {
        return ssi_read32(addr - 0x18000000u);
    }
    if (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM_SIZE) {
        uint32_t v; std::memcpy(&v, &sram_[addr - SRAM_BASE], 4); return v;
    }
    if (addr >= 0x40000000u && addr < 0x40074000u) {
        return periph_ ? periph_->apb_read32(addr) : 0u;
    }
    if (addr >= 0x50000000u && addr < 0x50010000u) {
        return periph_ ? periph_->dma_read32(addr) : 0u;
    }
    if (addr >= UsbController::DPRAM_BASE && addr < UsbController::DPRAM_BASE + UsbController::DPRAM_SIZE) {
        return usb_ ? usb_->dpram_read32(addr - UsbController::DPRAM_BASE) : 0u;
    }
    if (addr >= 0x50110000u && addr < 0x50114000u) {
        return usb_ ? usb_->reg_read32(addr) : 0u;
    }
    if (addr >= 0x50200000u && addr < 0x50204000u) {
        return pio0_ ? pio0_->reg_read32(addr) : 0u;
    }
    if (addr >= 0x50300000u && addr < 0x50304000u) {
        return pio1_ ? pio1_->reg_read32(addr) : 0u;
    }
    if (addr >= 0xD0000000u && addr < 0xD0000200u) {
        return sio_read32(addr - 0xD0000000u);
    }
    if (addr >= 0xE0000000u && addr < 0xE0100000u) {
        return cpu_ ? cpu_->ppb_read32(addr) : 0u;
    }
    return 0u;
}

void Bus::write8(uint32_t addr, uint8_t val) {
    if (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM_SIZE) {
        sram_[addr - SRAM_BASE] = val;
        return;
    }
    if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
        xip_sram_[addr - XIP_SRAM_BASE] = val;
        return;
    }
    if (usb_ && addr >= UsbController::DPRAM_BASE && addr < UsbController::DPRAM_BASE + UsbController::DPRAM_SIZE) {
        usb_->dpram_write8(addr - UsbController::DPRAM_BASE, val);
        return;
    }
    if (addr >= 0x40000000u) {
        // Replicate byte across word (RP2040 peripheral bus convention)
        uint32_t w = val | (static_cast<uint32_t>(val) << 8) |
                     (static_cast<uint32_t>(val) << 16) | (static_cast<uint32_t>(val) << 24);
        write32(addr & ~3u, w);
    }
}

void Bus::write16(uint32_t addr, uint16_t val) {
    if (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM_SIZE - 1u) {
        uint32_t off = addr - SRAM_BASE;
        sram_[off] = static_cast<uint8_t>(val & 0xFFu);
        sram_[off + 1u] = static_cast<uint8_t>(val >> 8);
        return;
    }
    if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE - 1u) {
        uint32_t off = addr - XIP_SRAM_BASE;
        xip_sram_[off] = static_cast<uint8_t>(val & 0xFFu);
        xip_sram_[off + 1u] = static_cast<uint8_t>(val >> 8);
        return;
    }
    if (usb_ && addr >= UsbController::DPRAM_BASE && addr < UsbController::DPRAM_BASE + UsbController::DPRAM_SIZE) {
        usb_->dpram_write16(addr - UsbController::DPRAM_BASE, val);
        return;
    }
    if (addr >= 0x40000000u) {
        write32(addr & ~3u, val);
    }
}

void Bus::write32(uint32_t addr, uint32_t val) {
    addr &= ~3u;
    if (addr >= SRAM_BASE && addr < SRAM_BASE + SRAM_SIZE) {
        std::memcpy(&sram_[addr - SRAM_BASE], &val, 4);
        return;
    }
    if (addr >= XIP_SRAM_BASE && addr < XIP_SRAM_BASE + XIP_SRAM_SIZE) {
        std::memcpy(&xip_sram_[addr - XIP_SRAM_BASE], &val, 4);
        return;
    }
    if (addr >= 0x18000000u && addr < 0x18000100u) {
        ssi_write32(addr - 0x18000000u, val);
        return;
    }
    if (addr >= 0x40000000u && addr < 0x40074000u) {
        if (periph_) periph_->apb_write32(addr, val);
        return;
    }
    if (addr >= 0x50000000u && addr < 0x50010000u) {
        if (periph_) periph_->dma_write32(addr, val);
        return;
    }
    if (addr >= UsbController::DPRAM_BASE && addr < UsbController::DPRAM_BASE + UsbController::DPRAM_SIZE) {
        if (usb_) usb_->dpram_write32(addr - UsbController::DPRAM_BASE, val);
        return;
    }
    if (addr >= 0x50110000u && addr < 0x50114000u) {
        if (usb_) usb_->reg_write32(addr, val);
        return;
    }
    if (addr >= 0x50200000u && addr < 0x50204000u) {
        if (pio0_) pio0_->reg_write32(addr, val);
        return;
    }
    if (addr >= 0x50300000u && addr < 0x50304000u) {
        if (pio1_) pio1_->reg_write32(addr, val);
        return;
    }
    if (addr >= 0xD0000000u && addr < 0xD0000200u) {
        sio_write32(addr - 0xD0000000u, val);
        return;
    }
    if (addr >= 0xE0000000u && addr < 0xE0100000u) {
        if (cpu_) cpu_->ppb_write32(addr, val);
        return;
    }
}

} // namespace rp2040
