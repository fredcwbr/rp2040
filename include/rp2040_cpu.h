#pragma once

#include <cstdint>
#include <cstddef>

namespace rp2040 {

class Bus;

// ARMv6-M (Cortex-M0+) CPU core with NVIC, SysTick, and SCB.
class CortexM0Plus {
public:
    static constexpr uint32_t NUM_EXTERNAL_IRQS = 32;

    CortexM0Plus();

    void attach_bus(Bus *bus) { bus_ = bus; }
    void reset(uint32_t vtor = 0x10000100u);

    // Execute one instruction (or take pending exception). Returns cycles consumed.
    uint32_t step();

    // Execute up to max_steps instructions (or stop early if halted/faulted).
    uint64_t run_steps(uint64_t max_steps);

    // Trigger/clear external NVIC IRQ (0..31)
    void set_irq_level(uint32_t irq, bool high);
    void pulse_irq(uint32_t irq);

    // PPB register access (0xE0000000 .. 0xE00FFFFF)
    uint32_t ppb_read32(uint32_t addr);
    void ppb_write32(uint32_t addr, uint32_t val);

    // Advance SysTick by elapsed CPU cycles
    void tick_systick(uint32_t cycles);

    // Inspection / status
    uint32_t reg(uint32_t i) const { return r_[i & 15u]; }
    void set_reg(uint32_t i, uint32_t v) { r_[i & 15u] = v; }
    uint32_t pc() const { return r_[15]; }
    uint32_t sp() const { return r_[13]; }
    uint32_t xpsr() const { return xpsr_; }
    uint32_t vtor() const { return vtor_; }
    bool halted() const { return halted_; }
    bool sleeping() const { return sleeping_; }
    bool faulted() const { return faulted_; }
    uint64_t total_cycles() const { return total_cycles_; }
    uint64_t total_insns() const { return total_insns_; }
    void wake() { sleeping_ = false; }

    void set_trace(bool on) { trace_ = on; }
    void dump_regs() const;

private:
    Bus *bus_ = nullptr;

    uint32_t r_[16] = {};
    uint32_t msp_ = 0;
    uint32_t psp_ = 0;
    uint32_t xpsr_ = 0x01000000u; // EPSR.T = 1
    uint32_t primask_ = 0;
    uint32_t control_ = 0;

    // SCB
    uint32_t vtor_ = 0;
    uint32_t shpr2_ = 0; // SVCall priority
    uint32_t shpr3_ = 0; // PendSV, SysTick priority
    uint32_t scr_ = 0;
    bool pendsv_pending_ = false;
    bool systick_pending_ = false;
    bool svcall_pending_ = false;

    // SysTick
    uint32_t syst_csr_ = 0;
    uint32_t syst_rvr_ = 0;
    uint32_t syst_cvr_ = 0;

    // NVIC (32 IRQs)
    uint32_t nvic_iser_ = 0;
    uint32_t nvic_ispr_ = 0;
    uint32_t nvic_line_ = 0; // level-sensitive hardware lines
    uint8_t  nvic_ipr_[NUM_EXTERNAL_IRQS] = {};
    int32_t  active_exc_ = 0; // 0 = Thread mode, 1..47 = Handler mode exception number
    int32_t  exc_stack_prio_[16] = {};
    int32_t  exc_stack_num_[16] = {};
    uint32_t exc_depth_ = 0;

    bool sleeping_ = false;
    bool halted_ = false;
    bool faulted_ = false;
    bool trace_ = false;
    uint64_t total_cycles_ = 0;
    uint64_t total_insns_ = 0;

    // Flag helpers
    static constexpr uint32_t FLAG_N = 1u << 31;
    static constexpr uint32_t FLAG_Z = 1u << 30;
    static constexpr uint32_t FLAG_C = 1u << 29;
    static constexpr uint32_t FLAG_V = 1u << 28;
    static constexpr uint32_t FLAG_T = 1u << 24;

    void set_nz(uint32_t val);
    void set_c(bool c);
    void set_v(bool v);
    bool cond_passed(uint32_t cond) const;
    uint32_t add_with_carry(uint32_t x, uint32_t y, bool carry_in, bool update_flags);

    uint32_t current_sp() const;
    void set_current_sp(uint32_t val);
    int32_t current_exec_priority() const;
    int32_t exception_priority(uint32_t exc_num) const;

    bool check_and_take_exceptions();
    void enter_exception(uint32_t exc_num, uint32_t return_pc);
    void exit_exception(uint32_t exc_return);

    uint32_t exec_thumb16(uint16_t op);
    uint32_t exec_thumb32(uint16_t hw1, uint16_t hw2);
    void branch_write_pc(uint32_t addr);
    void bx_write_pc(uint32_t addr);
};

} // namespace rp2040
