#pragma once

#include <cstdint>
#include <deque>

namespace rp2040 {

class CortexM0Plus;
class Bus;

// RP2040 PIO Block (PIO0 @ 0x50200000, PIO1 @ 0x50300000)
// Implements the 4 state machines, 32-word instruction memory, TX/RX FIFOs,
// IRQ flags, side-set, delay, wrap, and full 9-instruction PIO ISA
// (JMP, WAIT, IN, OUT, PUSH, PULL, MOV, IRQ, SET) inspired by rp2040pio-docs.
class PioBlock {
public:
    static constexpr uint32_t NUM_SM = 4;
    static constexpr uint32_t INSTR_MEM_SIZE = 32;
    static constexpr uint32_t FIFO_DEPTH = 4;

    explicit PioBlock(uint32_t index);

    void attach(CortexM0Plus *cpu, Bus *bus);
    void reset();

    uint32_t reg_read32(uint32_t addr);
    void reg_write32(uint32_t addr, uint32_t val);

    // Step all enabled state machines by one PIO clock cycle
    void step_cycle();

    // Direct inspection helpers (for unit tests / PIO monitor)
    struct SmState {
        uint32_t clkdiv = 0x00010000u;
        uint32_t execctrl = 0x0001F000u; // wrap_top=31, wrap_bottom=0
        uint32_t shiftctrl = 0x000C0000u;
        uint32_t pinctrl = 0x14000000u;
        uint32_t pc = 0;
        uint32_t x = 0;
        uint32_t y = 0;
        uint32_t isr = 0;
        uint32_t osr = 0;
        uint8_t  isr_shift_count = 0;
        uint8_t  osr_shift_count = 32;
        uint8_t  delay_cycles = 0;
        bool     stalled = false;
        uint32_t clk_frac_acc = 0;
        std::deque<uint32_t> tx_fifo;
        std::deque<uint32_t> rx_fifo;
    };

    const SmState &sm(uint32_t i) const { return sm_[i & 3u]; }
    uint32_t ctrl() const { return ctrl_; }
    uint32_t irq_flags() const { return irq_flags_; }

private:
    uint32_t index_ = 0;
    CortexM0Plus *cpu_ = nullptr;
    Bus *bus_ = nullptr;

    uint32_t ctrl_ = 0;
    uint32_t fdebug_ = 0;
    uint32_t irq_flags_ = 0;
    uint32_t irq0_inte_ = 0;
    uint32_t irq0_intf_ = 0;
    uint32_t irq1_inte_ = 0;
    uint32_t irq1_intf_ = 0;
    uint16_t instr_mem_[INSTR_MEM_SIZE] = {};
    SmState  sm_[NUM_SM];

    void step_sm(uint32_t i);
    bool exec_instr(uint32_t i, uint16_t instr, bool forced);
    void apply_sideset(uint32_t i, uint16_t instr);
    void update_irqs();
};

} // namespace rp2040
