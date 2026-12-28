#pragma once

#include <cstdint>
#include <cstddef>
#include <vector>

namespace rp2040 {

class CortexM0Plus;
class Peripherals;
class UsbController;
class PioBlock;

// RP2040 Address Space & Bus Fabric:
//   0x00000000 .. 0x00003FFF : Synthetic RP2040 BootROM (16 KB)
//   0x10000000 .. 0x10FFFFFF : XIP Flash (16 MB) + uncached aliases 0x11..0x13
//   0x15000000 .. 0x15003FFF : XIP SRAM cache (16 KB)
//   0x18000000 .. 0x180000FF : XIP SSI (QSPI flash command interface)
//   0x20000000 .. 0x20041FFF : Internal SRAM (264 KB: 256K + Scratch X/Y)
//   0x40000000 .. 0x4006FFFF : APB Peripherals (+ atomic XOR/SET/CLR aliases)
//   0x50000000 .. 0x503FFFFF : AHB Peripherals (DMA, USB, PIO0, PIO1)
//   0xD0000000 .. 0xD00001FF : SIO (CPUID, GPIO, HW Divider, Spinlocks, Interp)
//   0xE0000000 .. 0xE00FFFFF : Cortex-M0+ PPB (SysTick, NVIC, SCB)
class Bus {
public:
    static constexpr uint32_t ROM_BASE        = 0x00000000u;
    static constexpr uint32_t ROM_SIZE        = 16u * 1024u;
    static constexpr uint32_t FLASH_BASE      = 0x10000000u;
    static constexpr uint32_t FLASH_SIZE      = 16u * 1024u * 1024u;
    static constexpr uint32_t XIP_SRAM_BASE   = 0x15000000u;
    static constexpr uint32_t XIP_SRAM_SIZE   = 16u * 1024u;
    static constexpr uint32_t SRAM_BASE       = 0x20000000u;
    static constexpr uint32_t SRAM_SIZE       = 264u * 1024u;

    Bus();

    void attach(CortexM0Plus *cpu, Peripherals *periph, UsbController *usb,
                PioBlock *pio0, PioBlock *pio1);
    void reset();

    uint8_t  read8(uint32_t addr);
    uint16_t read16(uint32_t addr);
    uint32_t read32(uint32_t addr);

    void write8(uint32_t addr, uint8_t val);
    void write16(uint32_t addr, uint16_t val);
    void write32(uint32_t addr, uint32_t val);

    // Direct memory access for loaders / DMA / BootROM traps
    uint8_t *flash_data() { return flash_.data(); }
    const uint8_t *flash_data() const { return flash_.data(); }
    uint8_t *sram_data() { return sram_.data(); }
    const uint8_t *sram_data() const { return sram_.data(); }

    // Intercept synthetic BootROM trap (BKPT #imm when PC is inside ROM)
    bool handle_bootrom_trap(CortexM0Plus &cpu, uint8_t trap_id);

    // GPIO state (owned by SIO, observable by SPI/SD/RGB/PIO)
    uint32_t gpio_out() const { return gpio_out_; }
    uint32_t gpio_oe() const { return gpio_oe_; }
    uint32_t gpio_in() const { return (gpio_out_ & gpio_oe_) | (gpio_in_ext_ & ~gpio_oe_); }
    void set_gpio_in_pin(uint32_t pin, bool high);

    // Callback when GPIO output changes (e.g., SD CS pin)
    using GpioChangeCb = void (*)(void *ctx, uint32_t gpio_out, uint32_t gpio_oe);
    void set_gpio_cb(GpioChangeCb cb, void *ctx) { gpio_cb_ = cb; gpio_cb_ctx_ = ctx; }

    // Unique 64-bit QSPI flash ID (used by TinyUSB serial number)
    void set_flash_unique_id(uint64_t uid) { flash_uid_ = uid; }

private:
    CortexM0Plus  *cpu_    = nullptr;
    Peripherals   *periph_ = nullptr;
    UsbController *usb_    = nullptr;
    PioBlock      *pio0_   = nullptr;
    PioBlock      *pio1_   = nullptr;

    std::vector<uint8_t> rom_;
    std::vector<uint8_t> flash_;
    std::vector<uint8_t> xip_sram_;
    std::vector<uint8_t> sram_;

    // SIO state
    uint32_t gpio_out_ = 0;
    uint32_t gpio_oe_  = 0;
    uint32_t gpio_in_ext_ = 0xFFFFFFFFu; // pulled high by default
    uint32_t spinlocks_ = 0;
    GpioChangeCb gpio_cb_ = nullptr;
    void *gpio_cb_ctx_ = nullptr;

    // SIO hardware divider
    uint32_t div_udividend_ = 0;
    uint32_t div_udivisor_  = 1;
    int32_t  div_sdividend_ = 0;
    int32_t  div_sdivisor_  = 1;
    uint32_t div_quotient_  = 0;
    uint32_t div_remainder_ = 0;
    uint32_t div_csr_       = 1; // READY=1

    // XIP SSI minimal QSPI flash command state (for flash_get_unique_id cmd 0x4B)
    uint32_t ssi_regs_[64] = {};
    uint8_t  ssi_rx_fifo_[32] = {};
    uint32_t ssi_rx_head_ = 0;
    uint32_t ssi_rx_tail_ = 0;
    uint32_t ssi_tx_count_ = 0;
    uint8_t  ssi_cmd_ = 0;
    uint64_t flash_uid_ = 0xE66099002040010AuLL;

    void init_synthetic_bootrom();
    uint32_t sio_read32(uint32_t offset);
    void sio_write32(uint32_t offset, uint32_t val);
    uint32_t ssi_read32(uint32_t offset);
    void ssi_write32(uint32_t offset, uint32_t val);
    void ssi_handle_tx(uint8_t tx_byte);
};

} // namespace rp2040
