#include "rp2040_cpu.h"
#include "rp2040_bus.h"
#include "rp2040_periph.h"
#include "rp2040_usb.h"
#include "rp2040_pio.h"
#include "rp2040_sd.h"
#include "rp2040_ds1307.h"
#include "rp2040_console.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#define CHECK(cond) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "FAIL: %s at %s:%d\n", #cond, __FILE__, __LINE__); \
        std::exit(1); \
    } \
} while (0)

static void test_cpu_alu_and_irq() {
    rp2040::CortexM0Plus cpu;
    rp2040::Bus bus;
    rp2040::Peripherals periph;
    rp2040::UsbController usb;
    rp2040::PioBlock pio0(0), pio1(1);

    bus.attach(&cpu, &periph, &usb, &pio0, &pio1);
    cpu.attach_bus(&bus);
    periph.attach(&cpu, &bus, nullptr, nullptr, nullptr);

    // Put a tiny vector table + program in Flash @ 0x10000100
    auto put32 = [&](uint32_t addr, uint32_t v) {
        std::memcpy(bus.flash_data() + (addr - rp2040::Bus::FLASH_BASE), &v, 4);
    };
    auto put16 = [&](uint32_t addr, uint16_t v) {
        std::memcpy(bus.flash_data() + (addr - rp2040::Bus::FLASH_BASE), &v, 2);
    };

    put32(0x10000100u, 0x20004000u); // Initial SP
    put32(0x10000104u, 0x10000201u); // Reset handler
    put32(0x10000140u, 0x10000241u); // IRQ0 handler (vector 16 = offset 0x40)

    // Main @ 0x10000200:
    //   MOVS R0, #10       (0x200A)
    //   MOVS R1, #32       (0x2120)
    //   ADDS R2, R0, R1    (0x1842) -> 42
    //   WFI                (0xBF30)
    //   BKPT #0            (0xBE00)
    put16(0x10000200u, 0x200Au);
    put16(0x10000202u, 0x2120u);
    put16(0x10000204u, 0x1842u);
    put16(0x10000206u, 0xBF30u);
    put16(0x10000208u, 0xBE00u);

    // IRQ0 handler @ 0x10000240:
    //   MOVS R0, #99       (0x2063) -> modifies stacked R0? No, R0 is restored on EXC_RETURN,
    //                                  so set R4 = 0x55 (callee-saved survives EXC_RETURN!)
    //   MOVS R4, #0x55     (0x2455)
    //   BX LR              (0x4770)
    put16(0x10000240u, 0x2455u);
    put16(0x10000242u, 0x4770u);

    cpu.reset(0x10000100u);
    cpu.ppb_write32(0xE000E100u, 1u); // Enable IRQ0 in NVIC

    cpu.step(); // MOVS R0, #10
    cpu.step(); // MOVS R1, #32
    cpu.step(); // ADDS R2, R0, R1
    CHECK(cpu.reg(2) == 42u);

    cpu.step(); // WFI -> sleeping
    CHECK(cpu.sleeping());

    cpu.pulse_irq(0);
    CHECK(!cpu.sleeping());
    cpu.run_steps(10);
    CHECK(cpu.halted());
    CHECK(cpu.reg(4) == 0x55u);
    CHECK(cpu.reg(2) == 42u);
    std::printf("[PASS] Cortex-M0+ ALU, WFI, and NVIC IRQ preemption/return\n");
}

static void test_sio_divider_and_bootrom() {
    rp2040::CortexM0Plus cpu;
    rp2040::Bus bus;
    bus.attach(&cpu, nullptr, nullptr, nullptr, nullptr);
    cpu.attach_bus(&bus);

    // SIO unsigned divider: 1000 / 7 = 142 rem 6
    bus.write32(0xD0000060u, 1000u);
    bus.write32(0xD0000064u, 7u);
    CHECK(bus.read32(0xD0000074u) == 6u);
    CHECK(bus.read32(0xD0000070u) == 142u);

    // Spinlock 0 claim/release
    CHECK(bus.read32(0xD0000100u) != 0u);
    CHECK(bus.read32(0xD0000100u) == 0u);
    bus.write32(0xD0000100u, 1u);
    CHECK(bus.read32(0xD0000100u) != 0u);

    // BootROM header check ('M','u',1,2)
    CHECK(bus.read8(0x10) == 'M' && bus.read8(0x11) == 'u');
    std::printf("[PASS] SIO hardware divider, spinlocks, and synthetic BootROM\n");
}

static void test_pio_state_machine() {
    rp2040::CortexM0Plus cpu;
    rp2040::Bus bus;
    rp2040::PioBlock pio0(0);
    bus.attach(&cpu, nullptr, nullptr, &pio0, nullptr);
    pio0.attach(&cpu, &bus);

    // Load a 3-instruction PIO program into SM0:
    //   0: PULL block       (0x80A0)
    //   1: MOV X, OSR       (0xA027)
    //   2: MOV ISR, X       (0xA0C1)
    //   3: PUSH block       (0x8020)
    pio0.reg_write32(0x50200048u, 0x80A0u);
    pio0.reg_write32(0x5020004Cu, 0xA027u);
    pio0.reg_write32(0x50200050u, 0xA0C1u);
    pio0.reg_write32(0x50200054u, 0x8020u);
    // Set wrap_top = 3, wrap_bottom = 0
    pio0.reg_write32(0x502000CCu, (3u << 12));
    // Push word to TXF0 and enable SM0
    pio0.reg_write32(0x50200010u, 0xDEADBEEFu);
    pio0.reg_write32(0x50200000u, 1u);

    for (int i = 0; i < 6; i++) pio0.step_cycle();
    uint32_t out = pio0.reg_read32(0x50200020u);
    CHECK(out == 0xDEADBEEFu);
    std::printf("[PASS] PIO0 SM0 PULL/MOV/PUSH/wrap FIFO loopback\n");
}

static void test_virtual_sd_spi_crc() {
    const char *tmp = "/tmp/rp2040_sd_unit_test.img";
    int fd = ::open(tmp, O_CREAT | O_RDWR | O_TRUNC, 0644);
    CHECK(fd >= 0);
    CHECK(::ftruncate(fd, 32 * 1024 * 1024) == 0);
    ::close(fd);

    rp2040::VirtualSdCard sd;
    CHECK(sd.attach_image(tmp, false));

    auto send_cmd = [&](uint8_t cmd, uint32_t arg, uint8_t crc) -> uint8_t {
        sd.on_cs_change(false);
        sd.transfer_byte(0xFF);
        sd.on_cs_change(true);
        sd.transfer_byte(static_cast<uint8_t>(0x40u | cmd));
        sd.transfer_byte(static_cast<uint8_t>(arg >> 24));
        sd.transfer_byte(static_cast<uint8_t>(arg >> 16));
        sd.transfer_byte(static_cast<uint8_t>(arg >> 8));
        sd.transfer_byte(static_cast<uint8_t>(arg));
        sd.transfer_byte(crc);
        uint8_t r = 0xFF;
        for (int i = 0; i < 16; i++) {
            r = sd.transfer_byte(0xFF);
            if ((r & 0x80u) == 0u) break;
        }
        return r;
    };

    CHECK(send_cmd(0, 0, 0x95) == 0x01);
    CHECK(send_cmd(8, 0x1AA, 0x87) == 0x01);
    for (int i = 0; i < 4; i++) sd.transfer_byte(0xFF);
    CHECK(send_cmd(55, 0, 0x01) == 0x01);
    CHECK(send_cmd(41, 0x40000000u, 0x01) == 0x00);
    CHECK(send_cmd(58, 0, 0x01) == 0x00);
    uint8_t ocr0 = sd.transfer_byte(0xFF);
    for (int i = 0; i < 3; i++) sd.transfer_byte(0xFF);
    CHECK((ocr0 & 0x40u) != 0u); // SDHC

    // Write block 42
    uint8_t wbuf[512];
    for (int i = 0; i < 512; i++) wbuf[i] = static_cast<uint8_t>((i * 7) ^ 0x5A);
    CHECK(send_cmd(24, 42, 0x01) == 0x00);
    sd.transfer_byte(0xFF);
    sd.transfer_byte(0xFE);
    for (int i = 0; i < 512; i++) sd.transfer_byte(wbuf[i]);
    sd.transfer_byte(0xFF);
    sd.transfer_byte(0xFF);
    CHECK((sd.transfer_byte(0xFF) & 0x1Fu) == 0x05u);
    sd.on_cs_change(false);

    // Read block 42 back & verify CRC-16-CCITT
    uint8_t rbuf[512];
    CHECK(send_cmd(17, 42, 0x01) == 0x00);
    uint8_t tok = 0xFF;
    for (int i = 0; i < 16; i++) { tok = sd.transfer_byte(0xFF); if (tok != 0xFF) break; }
    CHECK(tok == 0xFE);
    for (int i = 0; i < 512; i++) rbuf[i] = sd.transfer_byte(0xFF);
    uint16_t got_crc = (static_cast<uint16_t>(sd.transfer_byte(0xFF)) << 8) | sd.transfer_byte(0xFF);
    sd.on_cs_change(false);

    CHECK(std::memcmp(wbuf, rbuf, 512) == 0);
    CHECK(got_crc == rp2040::VirtualSdCard::crc16_ccitt(rbuf, 512));

    sd.detach();
    ::unlink(tmp);
    std::printf("[PASS] Virtual SDHC SPI protocol + CRC-16-CCITT read/write\n");
}

int main() {
    test_cpu_alu_and_irq();
    test_sio_divider_and_bootrom();
    test_pio_state_machine();
    test_virtual_sd_spi_crc();
    std::printf("ALL RP2040 SIMULATOR UNIT TESTS PASSED!\n");
    return 0;
}
