#include "rp2040_cpu.h"
#include "rp2040_bus.h"
#include <cstdio>
#include <cstring>

namespace rp2040 {

CortexM0Plus::CortexM0Plus() = default;

void CortexM0Plus::reset(uint32_t vtor) {
    std::memset(r_, 0, sizeof(r_));
    msp_ = 0;
    psp_ = 0;
    xpsr_ = FLAG_T;
    primask_ = 0;
    control_ = 0;

    vtor_ = vtor & ~0xFFu;
    shpr2_ = 0;
    shpr3_ = 0;
    scr_ = 0;
    pendsv_pending_ = false;
    systick_pending_ = false;
    svcall_pending_ = false;

    syst_csr_ = 0;
    syst_rvr_ = 0;
    syst_cvr_ = 0;

    nvic_iser_ = 0;
    nvic_ispr_ = 0;
    nvic_line_ = 0;
    std::memset(nvic_ipr_, 0, sizeof(nvic_ipr_));
    active_exc_ = 0;
    exc_depth_ = 0;

    sleeping_ = false;
    halted_ = false;
    faulted_ = false;
    total_cycles_ = 0;
    total_insns_ = 0;

    if (bus_) {
        uint32_t init_sp = bus_->read32(vtor_) & ~3u;
        uint32_t init_pc = bus_->read32(vtor_ + 4u);
        msp_ = init_sp;
        r_[13] = init_sp;
        r_[14] = 0xFFFFFFFFu;
        r_[15] = init_pc & ~1u;
    }
}

uint32_t CortexM0Plus::current_sp() const {
    if (active_exc_ == 0 && (control_ & 2u)) {
        return psp_;
    }
    return msp_;
}

void CortexM0Plus::set_current_sp(uint32_t val) {
    val &= ~3u;
    r_[13] = val;
    if (active_exc_ == 0 && (control_ & 2u)) {
        psp_ = val;
    } else {
        msp_ = val;
    }
}

void CortexM0Plus::set_nz(uint32_t val) {
    xpsr_ &= ~(FLAG_N | FLAG_Z);
    if (val & 0x80000000u) xpsr_ |= FLAG_N;
    if (val == 0u)         xpsr_ |= FLAG_Z;
}

void CortexM0Plus::set_c(bool c) {
    if (c) xpsr_ |= FLAG_C;
    else   xpsr_ &= ~FLAG_C;
}

void CortexM0Plus::set_v(bool v) {
    if (v) xpsr_ |= FLAG_V;
    else   xpsr_ &= ~FLAG_V;
}

bool CortexM0Plus::cond_passed(uint32_t cond) const {
    bool n = (xpsr_ & FLAG_N) != 0;
    bool z = (xpsr_ & FLAG_Z) != 0;
    bool c = (xpsr_ & FLAG_C) != 0;
    bool v = (xpsr_ & FLAG_V) != 0;
    switch (cond & 0xFu) {
        case 0x0: return z;
        case 0x1: return !z;
        case 0x2: return c;
        case 0x3: return !c;
        case 0x4: return n;
        case 0x5: return !n;
        case 0x6: return v;
        case 0x7: return !v;
        case 0x8: return c && !z;
        case 0x9: return !c || z;
        case 0xA: return n == v;
        case 0xB: return n != v;
        case 0xC: return !z && (n == v);
        case 0xD: return z || (n != v);
        default:  return true;
    }
}

uint32_t CortexM0Plus::add_with_carry(uint32_t x, uint32_t y, bool carry_in, bool update_flags) {
    uint64_t u_sum = static_cast<uint64_t>(x) + static_cast<uint64_t>(y) + (carry_in ? 1u : 0u);
    int64_t  s_sum = static_cast<int64_t>(static_cast<int32_t>(x)) +
                     static_cast<int64_t>(static_cast<int32_t>(y)) + (carry_in ? 1 : 0);
    uint32_t res = static_cast<uint32_t>(u_sum);
    if (update_flags) {
        set_nz(res);
        set_c(u_sum > 0xFFFFFFFFULL);
        set_v(static_cast<int64_t>(static_cast<int32_t>(res)) != s_sum);
    }
    return res;
}

void CortexM0Plus::set_irq_level(uint32_t irq, bool high) {
    if (irq >= NUM_EXTERNAL_IRQS) return;
    uint32_t bit = 1u << irq;
    if (high) {
        nvic_line_ |= bit;
        nvic_ispr_ |= bit;
        sleeping_ = false;
    } else {
        nvic_line_ &= ~bit;
    }
}

void CortexM0Plus::pulse_irq(uint32_t irq) {
    if (irq >= NUM_EXTERNAL_IRQS) return;
    nvic_ispr_ |= (1u << irq);
    sleeping_ = false;
}

int32_t CortexM0Plus::exception_priority(uint32_t exc_num) const {
    if (exc_num == 2) return -2; // NMI
    if (exc_num == 3) return -1; // HardFault
    if (exc_num == 11) return static_cast<int32_t>((shpr2_ >> 24) & 0xC0u); // SVCall
    if (exc_num == 14) return static_cast<int32_t>((shpr3_ >> 16) & 0xC0u); // PendSV
    if (exc_num == 15) return static_cast<int32_t>((shpr3_ >> 24) & 0xC0u); // SysTick
    if (exc_num >= 16 && exc_num < 16 + NUM_EXTERNAL_IRQS) {
        return static_cast<int32_t>(nvic_ipr_[exc_num - 16] & 0xC0u);
    }
    return 256;
}

int32_t CortexM0Plus::current_exec_priority() const {
    int32_t prio = 256; // Thread mode base priority
    if (active_exc_ > 0) {
        prio = exception_priority(static_cast<uint32_t>(active_exc_));
    }
    if (primask_ & 1u) {
        if (0 < prio) prio = 0;
    }
    return prio;
}

bool CortexM0Plus::check_and_take_exceptions() {
    int32_t cur_prio = current_exec_priority();
    uint32_t best_exc = 0;
    int32_t  best_prio = cur_prio;

    auto consider = [&](uint32_t exc) {
        int32_t p = exception_priority(exc);
        if (p < best_prio || (p == best_prio && best_exc != 0 && exc < best_exc)) {
            if (p < cur_prio) {
                best_prio = p;
                best_exc = exc;
            }
        }
    };

    if (svcall_pending_)  consider(11);
    if (pendsv_pending_)  consider(14);
    if (systick_pending_) consider(15);

    uint32_t pending_irqs = (nvic_ispr_ | nvic_line_) & nvic_iser_;
    if (pending_irqs) {
        // WFI wakes on any enabled pending IRQ even if PRIMASK=1
        sleeping_ = false;
        if (cur_prio > 0) {
            for (uint32_t i = 0; i < NUM_EXTERNAL_IRQS; i++) {
                if (pending_irqs & (1u << i)) {
                    consider(16u + i);
                }
            }
        }
    }

    if (best_exc == 0) return false;

    if (best_exc == 11)      svcall_pending_ = false;
    else if (best_exc == 14) pendsv_pending_ = false;
    else if (best_exc == 15) systick_pending_ = false;
    else if (best_exc >= 16) nvic_ispr_ &= ~(1u << (best_exc - 16u));

    enter_exception(best_exc, r_[15]);
    return true;
}

void CortexM0Plus::enter_exception(uint32_t exc_num, uint32_t return_pc) {
    sleeping_ = false;
    bool from_handler = (active_exc_ != 0);
    bool use_psp = (!from_handler) && ((control_ & 2u) != 0);

    uint32_t sp_val = use_psp ? psp_ : msp_;
    uint32_t align_bit = (sp_val & 4u) ? (1u << 9) : 0u;
    sp_val = (sp_val - 32u) & ~7u;

    uint32_t saved_xpsr = (xpsr_ & ~0x3FFu) | (static_cast<uint32_t>(active_exc_) & 0x3Fu) | align_bit | FLAG_T;

    bus_->write32(sp_val + 0u,  r_[0]);
    bus_->write32(sp_val + 4u,  r_[1]);
    bus_->write32(sp_val + 8u,  r_[2]);
    bus_->write32(sp_val + 12u, r_[3]);
    bus_->write32(sp_val + 16u, r_[12]);
    bus_->write32(sp_val + 20u, r_[14]);
    bus_->write32(sp_val + 24u, return_pc & ~1u);
    bus_->write32(sp_val + 28u, saved_xpsr);

    if (use_psp) psp_ = sp_val;
    else         msp_ = sp_val;

    if (exc_depth_ < 16) {
        exc_stack_num_[exc_depth_]  = active_exc_;
        exc_stack_prio_[exc_depth_] = current_exec_priority();
        exc_depth_++;
    }

    r_[14] = from_handler ? 0xFFFFFFF1u : (use_psp ? 0xFFFFFFFDu : 0xFFFFFFF9u);
    active_exc_ = static_cast<int32_t>(exc_num);
    xpsr_ = (xpsr_ & ~0x3Fu) | (exc_num & 0x3Fu) | FLAG_T;
    r_[13] = msp_;

    uint32_t handler = bus_->read32(vtor_ + exc_num * 4u);
    r_[15] = handler & ~1u;
    total_cycles_ += 15;
}

void CortexM0Plus::exit_exception(uint32_t exc_return) {
    bool to_handler = ((exc_return & 0xFu) == 0x1u);
    bool use_psp    = ((exc_return & 0xFu) == 0xDu);

    uint32_t sp_val = use_psp ? psp_ : msp_;

    r_[0]  = bus_->read32(sp_val + 0u);
    r_[1]  = bus_->read32(sp_val + 4u);
    r_[2]  = bus_->read32(sp_val + 8u);
    r_[3]  = bus_->read32(sp_val + 12u);
    r_[12] = bus_->read32(sp_val + 16u);
    r_[14] = bus_->read32(sp_val + 20u);
    uint32_t ret_pc   = bus_->read32(sp_val + 24u);
    uint32_t ret_xpsr = bus_->read32(sp_val + 28u);

    uint32_t align_pad = (ret_xpsr & (1u << 9)) ? 4u : 0u;
    sp_val += 32u + align_pad;

    if (use_psp) psp_ = sp_val;
    else         msp_ = sp_val;

    if (exc_depth_ > 0) {
        exc_depth_--;
        active_exc_ = exc_stack_num_[exc_depth_];
    } else {
        active_exc_ = to_handler ? static_cast<int32_t>(ret_xpsr & 0x3Fu) : 0;
    }

    xpsr_ = (ret_xpsr & 0xF0000000u) | FLAG_T | (static_cast<uint32_t>(active_exc_) & 0x3Fu);
    r_[13] = current_sp();
    r_[15] = ret_pc & ~1u;
    total_cycles_ += 12;
}

void CortexM0Plus::branch_write_pc(uint32_t addr) {
    r_[15] = addr & ~1u;
}

void CortexM0Plus::bx_write_pc(uint32_t addr) {
    if ((addr & 0xF0000000u) == 0xF0000000u && active_exc_ != 0) {
        exit_exception(addr);
        return;
    }
    r_[15] = addr & ~1u;
}

void CortexM0Plus::tick_systick(uint32_t cycles) {
    if ((syst_csr_ & 1u) == 0 || syst_rvr_ == 0) return;
    if (cycles >= syst_cvr_) {
        syst_csr_ |= (1u << 16); // COUNTFLAG
        if (syst_csr_ & 2u) {    // TICKINT
            systick_pending_ = true;
            sleeping_ = false;
        }
        uint32_t rem = cycles - syst_cvr_;
        uint32_t period = syst_rvr_ + 1u;
        syst_cvr_ = syst_rvr_ - (rem % period);
    } else {
        syst_cvr_ -= cycles;
    }
}

uint32_t CortexM0Plus::step() {
    if (halted_ || faulted_) return 0;

    if (check_and_take_exceptions()) {
        return 15;
    }

    if (sleeping_) {
        total_cycles_ += 8;
        tick_systick(8);
        return 8;
    }

    uint32_t pc0 = r_[15];
    uint16_t hw1 = bus_->read16(pc0);
    uint32_t cycles = 1;

    if (trace_) {
        std::fprintf(stderr, "[CPU] PC=%08X OP=%04X R0=%08X R1=%08X R2=%08X R3=%08X SP=%08X LR=%08X XPSR=%08X\n",
                     pc0, hw1, r_[0], r_[1], r_[2], r_[3], r_[13], r_[14], xpsr_);
    }

    // Detect 32-bit Thumb-2 prefix (0xE800..0xFFFF except 0xE800..0xEFFF is unused on M0+)
    uint32_t top5 = hw1 >> 11;
    if (top5 == 0x1Du || top5 == 0x1Eu || top5 == 0x1Fu) {
        uint16_t hw2 = bus_->read16(pc0 + 2u);
        r_[15] = pc0 + 4u;
        cycles = exec_thumb32(hw1, hw2);
    } else {
        r_[15] = pc0 + 2u;
        cycles = exec_thumb16(hw1);
    }

    // Keep MSP/PSP mirrored with R13
    if (active_exc_ == 0 && (control_ & 2u)) psp_ = r_[13];
    else msp_ = r_[13];

    total_insns_++;
    total_cycles_ += cycles;
    tick_systick(cycles);
    return cycles;
}

uint64_t CortexM0Plus::run_steps(uint64_t max_steps) {
    uint64_t done = 0;
    while (done < max_steps && !halted_ && !faulted_) {
        step();
        done++;
        if (sleeping_) break;
    }
    return done;
}

uint32_t CortexM0Plus::exec_thumb16(uint16_t op) {
    uint32_t pc0 = r_[15] - 2u;
    uint32_t pc_read = pc0 + 4u;

    // 1. Shift (immediate), add, subtract, move, compare: 00xxxx
    if ((op >> 14) == 0u) {
        uint32_t op1 = (op >> 11) & 7u;
        uint32_t rd  = op & 7u;
        uint32_t rm  = (op >> 3) & 7u;
        uint32_t imm5 = (op >> 6) & 0x1Fu;

        if (op1 == 0u) { // LSLS Rd, Rm, #imm5
            uint32_t val = r_[rm];
            uint32_t res = val;
            if (imm5 != 0u) {
                set_c(((val >> (32u - imm5)) & 1u) != 0u);
                res = val << imm5;
            }
            r_[rd] = res;
            set_nz(res);
            return 1;
        } else if (op1 == 1u) { // LSRS Rd, Rm, #imm5
            uint32_t val = r_[rm];
            uint32_t sh = (imm5 == 0u) ? 32u : imm5;
            set_c(((val >> (sh - 1u)) & 1u) != 0u);
            uint32_t res = (sh == 32u) ? 0u : (val >> sh);
            r_[rd] = res;
            set_nz(res);
            return 1;
        } else if (op1 == 2u) { // ASRS Rd, Rm, #imm5
            int32_t sval = static_cast<int32_t>(r_[rm]);
            uint32_t sh = (imm5 == 0u) ? 32u : imm5;
            set_c(((static_cast<uint32_t>(sval) >> (sh - 1u)) & 1u) != 0u);
            uint32_t res = (sh == 32u) ? (sval < 0 ? 0xFFFFFFFFu : 0u) : static_cast<uint32_t>(sval >> sh);
            r_[rd] = res;
            set_nz(res);
            return 1;
        } else if (op1 == 3u) { // ADD/SUB reg & 3-bit imm
            uint32_t subop = (op >> 9) & 3u;
            uint32_t rn = (op >> 3) & 7u;
            uint32_t rm_or_imm = (op >> 6) & 7u;
            if (subop == 0u)      r_[rd] = add_with_carry(r_[rn], r_[rm_or_imm], false, true);
            else if (subop == 1u) r_[rd] = add_with_carry(r_[rn], ~r_[rm_or_imm], true, true);
            else if (subop == 2u) r_[rd] = add_with_carry(r_[rn], rm_or_imm, false, true);
            else                  r_[rd] = add_with_carry(r_[rn], ~rm_or_imm, true, true);
            return 1;
        } else { // MOVS / CMP / ADDS / SUBS imm8
            uint32_t rdn = (op >> 8) & 7u;
            uint32_t imm8 = op & 0xFFu;
            if (op1 == 4u) { // MOVS
                r_[rdn] = imm8;
                set_nz(imm8);
            } else if (op1 == 5u) { // CMP
                add_with_carry(r_[rdn], ~imm8, true, true);
            } else if (op1 == 6u) { // ADDS
                r_[rdn] = add_with_carry(r_[rdn], imm8, false, true);
            } else { // SUBS
                r_[rdn] = add_with_carry(r_[rdn], ~imm8, true, true);
            }
            return 1;
        }
    }

    // 2. Data processing (010000)
    if ((op >> 10) == 0x10u) {
        uint32_t alu = (op >> 6) & 0xFu;
        uint32_t rm  = (op >> 3) & 7u;
        uint32_t rdn = op & 7u;
        uint32_t a = r_[rdn];
        uint32_t b = r_[rm];
        uint32_t res = 0;

        switch (alu) {
            case 0x0: res = a & b; r_[rdn] = res; set_nz(res); break; // ANDS
            case 0x1: res = a ^ b; r_[rdn] = res; set_nz(res); break; // EORS
            case 0x2: { // LSLS
                uint32_t sh = b & 0xFFu;
                if (sh == 0u)      res = a;
                else if (sh < 32u) { set_c(((a >> (32u - sh)) & 1u) != 0u); res = a << sh; }
                else if (sh == 32u){ set_c((a & 1u) != 0u); res = 0u; }
                else               { set_c(false); res = 0u; }
                r_[rdn] = res; set_nz(res);
                break;
            }
            case 0x3: { // LSRS
                uint32_t sh = b & 0xFFu;
                if (sh == 0u)      res = a;
                else if (sh < 32u) { set_c(((a >> (sh - 1u)) & 1u) != 0u); res = a >> sh; }
                else if (sh == 32u){ set_c(((a >> 31) & 1u) != 0u); res = 0u; }
                else               { set_c(false); res = 0u; }
                r_[rdn] = res; set_nz(res);
                break;
            }
            case 0x4: { // ASRS
                uint32_t sh = b & 0xFFu;
                int32_t sa = static_cast<int32_t>(a);
                if (sh == 0u)      res = a;
                else if (sh < 32u) { set_c(((a >> (sh - 1u)) & 1u) != 0u); res = static_cast<uint32_t>(sa >> sh); }
                else               { bool neg = sa < 0; set_c(neg); res = neg ? 0xFFFFFFFFu : 0u; }
                r_[rdn] = res; set_nz(res);
                break;
            }
            case 0x5: res = add_with_carry(a, b, (xpsr_ & FLAG_C) != 0u, true); r_[rdn] = res; break; // ADCS
            case 0x6: res = add_with_carry(a, ~b, (xpsr_ & FLAG_C) != 0u, true); r_[rdn] = res; break; // SBCS
            case 0x7: { // RORS
                uint32_t sh = b & 0xFFu;
                if (sh == 0u) {
                    res = a;
                } else {
                    uint32_t m = sh & 31u;
                    res = (m == 0u) ? a : ((a >> m) | (a << (32u - m)));
                    set_c(((res >> 31) & 1u) != 0u);
                }
                r_[rdn] = res; set_nz(res);
                break;
            }
            case 0x8: set_nz(a & b); break; // TST
            case 0x9: res = add_with_carry(~b, 0u, true, true); r_[rdn] = res; break; // RSBS #0
            case 0xA: add_with_carry(a, ~b, true, true); break; // CMP
            case 0xB: add_with_carry(a, b, false, true); break; // CMN
            case 0xC: res = a | b; r_[rdn] = res; set_nz(res); break; // ORRS
            case 0xD: res = a * b; r_[rdn] = res; set_nz(res); break; // MULS
            case 0xE: res = a & ~b; r_[rdn] = res; set_nz(res); break; // BICS
            case 0xF: res = ~b; r_[rdn] = res; set_nz(res); break; // MVNS
        }
        return 1;
    }

    // 3. Special data & branch exchange (010001)
    if ((op >> 10) == 0x11u) {
        uint32_t sub = (op >> 8) & 3u;
        uint32_t rm  = (op >> 3) & 0xFu;
        uint32_t rdn = ((op >> 4) & 8u) | (op & 7u);
        uint32_t vm  = (rm == 15u) ? pc_read : r_[rm];
        uint32_t vn  = (rdn == 15u) ? pc_read : r_[rdn];

        if (sub == 0u) { // ADD (no flags)
            uint32_t res = vn + vm;
            if (rdn == 15u) branch_write_pc(res);
            else r_[rdn] = res;
            return (rdn == 15u) ? 2u : 1u;
        } else if (sub == 1u) { // CMP
            add_with_carry(vn, ~vm, true, true);
            return 1;
        } else if (sub == 2u) { // MOV (no flags)
            if (rdn == 15u) branch_write_pc(vm);
            else r_[rdn] = vm;
            return (rdn == 15u) ? 2u : 1u;
        } else { // BX / BLX
            if (op & 0x80u) { // BLX Rm
                r_[14] = (pc0 + 2u) | 1u;
            }
            bx_write_pc(vm);
            return 2;
        }
    }

    // 4. LDR Rt, [PC, #imm8*4] (01001)
    if ((op >> 11) == 0x09u) {
        uint32_t rt = (op >> 8) & 7u;
        uint32_t imm = (op & 0xFFu) << 2;
        uint32_t addr = (pc_read & ~3u) + imm;
        r_[rt] = bus_->read32(addr);
        return 2;
    }

    // 5. Load/Store register offset (0101)
    if ((op >> 12) == 0x05u) {
        uint32_t sub = (op >> 9) & 7u;
        uint32_t rm = (op >> 6) & 7u;
        uint32_t rn = (op >> 3) & 7u;
        uint32_t rt = op & 7u;
        uint32_t addr = r_[rn] + r_[rm];
        switch (sub) {
            case 0: bus_->write32(addr, r_[rt]); break;
            case 1: bus_->write16(addr, static_cast<uint16_t>(r_[rt])); break;
            case 2: bus_->write8(addr, static_cast<uint8_t>(r_[rt])); break;
            case 3: r_[rt] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(bus_->read8(addr)))); break;
            case 4: r_[rt] = bus_->read32(addr); break;
            case 5: r_[rt] = bus_->read16(addr); break;
            case 6: r_[rt] = bus_->read8(addr); break;
            case 7: r_[rt] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(bus_->read16(addr)))); break;
        }
        return 2;
    }

    // 6. Load/Store word/byte immediate offset (011x)
    if ((op >> 13) == 0x03u) {
        uint32_t b_flag = (op >> 12) & 1u;
        uint32_t l_flag = (op >> 11) & 1u;
        uint32_t imm5 = (op >> 6) & 0x1Fu;
        uint32_t rn = (op >> 3) & 7u;
        uint32_t rt = op & 7u;
        uint32_t addr = r_[rn] + (b_flag ? imm5 : (imm5 << 2));
        if (b_flag) {
            if (l_flag) r_[rt] = bus_->read8(addr);
            else        bus_->write8(addr, static_cast<uint8_t>(r_[rt]));
        } else {
            if (l_flag) r_[rt] = bus_->read32(addr);
            else        bus_->write32(addr, r_[rt]);
        }
        return 2;
    }

    // 7. Load/Store halfword immediate offset (1000)
    if ((op >> 12) == 0x08u) {
        uint32_t l_flag = (op >> 11) & 1u;
        uint32_t imm5 = (op >> 6) & 0x1Fu;
        uint32_t rn = (op >> 3) & 7u;
        uint32_t rt = op & 7u;
        uint32_t addr = r_[rn] + (imm5 << 1);
        if (l_flag) r_[rt] = bus_->read16(addr);
        else        bus_->write16(addr, static_cast<uint16_t>(r_[rt]));
        return 2;
    }

    // 8. Load/Store SP-relative (1001)
    if ((op >> 12) == 0x09u) {
        uint32_t l_flag = (op >> 11) & 1u;
        uint32_t rt = (op >> 8) & 7u;
        uint32_t addr = r_[13] + ((op & 0xFFu) << 2);
        if (l_flag) r_[rt] = bus_->read32(addr);
        else        bus_->write32(addr, r_[rt]);
        return 2;
    }

    // 9. ADR / ADD Rd, SP, #imm8*4 (1010)
    if ((op >> 12) == 0x0Au) {
        uint32_t sp_flag = (op >> 11) & 1u;
        uint32_t rd = (op >> 8) & 7u;
        uint32_t imm = (op & 0xFFu) << 2;
        r_[rd] = sp_flag ? (r_[13] + imm) : ((pc_read & ~3u) + imm);
        return 1;
    }

    // 10. Miscellaneous 16-bit instructions (1011)
    if ((op >> 12) == 0x0Bu) {
        uint32_t sub = (op >> 8) & 0xFu;
        if (sub == 0x0u) { // ADD/SUB SP, #imm7*4
            uint32_t imm = (op & 0x7Fu) << 2;
            if (op & 0x80u) r_[13] -= imm;
            else            r_[13] += imm;
            return 1;
        }
        if (sub == 0x2u) { // SXTH, SXTB, UXTH, UXTB
            uint32_t rm = (op >> 3) & 7u;
            uint32_t rd = op & 7u;
            uint32_t ext = (op >> 6) & 3u;
            if (ext == 0u)      r_[rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(r_[rm])));
            else if (ext == 1u) r_[rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(r_[rm])));
            else if (ext == 2u) r_[rd] = r_[rm] & 0xFFFFu;
            else                r_[rd] = r_[rm] & 0xFFu;
            return 1;
        }
        if (sub == 0x4u || sub == 0x5u) { // PUSH {reglist, LR}
            uint32_t regs = op & 0xFFu;
            bool push_lr = (op & 0x100u) != 0u;
            uint32_t cnt = __builtin_popcount(regs) + (push_lr ? 1u : 0u);
            uint32_t addr = r_[13] - cnt * 4u;
            r_[13] = addr;
            for (uint32_t i = 0; i < 8u; i++) {
                if (regs & (1u << i)) { bus_->write32(addr, r_[i]); addr += 4u; }
            }
            if (push_lr) bus_->write32(addr, r_[14]);
            return 1u + cnt;
        }
        if (sub == 0x6u && (op & 0xE8u) == 0x60u) { // CPSID / CPSIE
            if (op & 0x10u) primask_ |= 1u;  // CPSID i
            else            primask_ &= ~1u; // CPSIE i
            return 1;
        }
        if (sub == 0xAu) { // REV, REV16, REVSH
            uint32_t rm = (op >> 3) & 7u;
            uint32_t rd = op & 7u;
            uint32_t v = r_[rm];
            uint32_t rev_op = (op >> 6) & 3u;
            if (rev_op == 0u) { // REV
                r_[rd] = __builtin_bswap32(v);
            } else if (rev_op == 1u) { // REV16
                r_[rd] = ((v & 0x00FF00FFu) << 8) | ((v & 0xFF00FF00u) >> 8);
            } else if (rev_op == 3u) { // REVSH
                uint16_t lo = static_cast<uint16_t>(((v & 0xFFu) << 8) | ((v >> 8) & 0xFFu));
                r_[rd] = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(lo)));
            }
            return 1;
        }
        if (sub == 0xCu || sub == 0xDu) { // POP {reglist, PC}
            uint32_t regs = op & 0xFFu;
            bool pop_pc = (op & 0x100u) != 0u;
            uint32_t cnt = __builtin_popcount(regs) + (pop_pc ? 1u : 0u);
            uint32_t addr = r_[13];
            for (uint32_t i = 0; i < 8u; i++) {
                if (regs & (1u << i)) { r_[i] = bus_->read32(addr); addr += 4u; }
            }
            uint32_t new_pc = 0;
            if (pop_pc) { new_pc = bus_->read32(addr); addr += 4u; }
            r_[13] = addr;
            if (active_exc_ == 0 && (control_ & 2u)) psp_ = r_[13];
            else msp_ = r_[13];
            if (pop_pc) bx_write_pc(new_pc);
            return 1u + cnt;
        }
        if (sub == 0xEu) { // BKPT #imm8
            uint8_t imm8 = static_cast<uint8_t>(op & 0xFFu);
            if (pc0 < Bus::ROM_SIZE && bus_->handle_bootrom_trap(*this, imm8)) {
                return 4;
            }
            std::fprintf(stderr, "[RP2040] BKPT #%u at PC=0x%08X -> halting\n", imm8, pc0);
            halted_ = true;
            return 1;
        }
        if (sub == 0xFu && (op & 0x0Fu) == 0u) { // Hints: NOP/YIELD/WFE/WFI/SEV
            uint32_t hint = (op >> 4) & 0xFu;
            if (hint == 2u || hint == 3u) { // WFE / WFI
                // Only sleep if no interrupt is immediately pending
                if (((nvic_ispr_ | nvic_line_) & nvic_iser_) == 0u &&
                    !pendsv_pending_ && !systick_pending_ && !svcall_pending_) {
                    sleeping_ = true;
                }
            }
            return 1;
        }
    }

    // 11. STM / LDM (1100)
    if ((op >> 12) == 0x0Cu) {
        uint32_t l_flag = (op >> 11) & 1u;
        uint32_t rn = (op >> 8) & 7u;
        uint32_t regs = op & 0xFFu;
        uint32_t addr = r_[rn];
        uint32_t cnt = __builtin_popcount(regs);
        if (l_flag) { // LDM
            for (uint32_t i = 0; i < 8u; i++) {
                if (regs & (1u << i)) { r_[i] = bus_->read32(addr); addr += 4u; }
            }
            if ((regs & (1u << rn)) == 0u) r_[rn] = addr;
        } else { // STM
            for (uint32_t i = 0; i < 8u; i++) {
                if (regs & (1u << i)) { bus_->write32(addr, r_[i]); addr += 4u; }
            }
            r_[rn] = addr;
        }
        return 1u + cnt;
    }

    // 12. Conditional branch & SVC (1101)
    if ((op >> 12) == 0x0Du) {
        uint32_t cond = (op >> 8) & 0xFu;
        if (cond == 0xFu) { // SVC #imm8
            svcall_pending_ = true;
            return 1;
        }
        if (cond == 0xEu) { // UDF
            std::fprintf(stderr, "[RP2040] UDF 0x%04X at PC=0x%08X\n", op, pc0);
            faulted_ = true;
            return 1;
        }
        if (cond_passed(cond)) {
            int32_t off = static_cast<int32_t>(static_cast<int8_t>(op & 0xFFu)) << 1;
            branch_write_pc(pc_read + static_cast<uint32_t>(off));
            return 2;
        }
        return 1;
    }

    // 13. Unconditional branch (11100)
    if ((op >> 11) == 0x1Cu) {
        int32_t imm11 = static_cast<int32_t>(op & 0x7FFu);
        if (imm11 & 0x400) imm11 |= ~0x7FF;
        branch_write_pc(pc_read + static_cast<uint32_t>(imm11 << 1));
        return 2;
    }

    std::fprintf(stderr, "[RP2040] Unknown Thumb16 opcode 0x%04X at PC=0x%08X\n", op, pc0);
    faulted_ = true;
    return 1;
}

uint32_t CortexM0Plus::exec_thumb32(uint16_t hw1, uint16_t hw2) {
    uint32_t pc0 = r_[15] - 4u;

    // BL: hw1 = 11110 S imm10, hw2 = 11 J1 1 J2 imm11
    if ((hw1 & 0xF800u) == 0xF000u && (hw2 & 0xD000u) == 0xD000u) {
        uint32_t s = (hw1 >> 10) & 1u;
        uint32_t imm10 = hw1 & 0x3FFu;
        uint32_t j1 = (hw2 >> 13) & 1u;
        uint32_t j2 = (hw2 >> 11) & 1u;
        uint32_t imm11 = hw2 & 0x7FFu;
        uint32_t i1 = (~(j1 ^ s)) & 1u;
        uint32_t i2 = (~(j2 ^ s)) & 1u;
        int32_t off = static_cast<int32_t>((s << 24) | (i1 << 23) | (i2 << 22) | (imm10 << 12) | (imm11 << 1));
        if (s) off |= static_cast<int32_t>(0xFE000000u);
        r_[14] = (pc0 + 4u) | 1u;
        branch_write_pc((pc0 + 4u) + static_cast<uint32_t>(off));
        return 3;
    }

    // MSR: hw1 = 11110 011100 0 Rn, hw2 = 1000 1000 SYSm
    if ((hw1 & 0xFFE0u) == 0xF380u && (hw2 & 0xD000u) == 0x8000u) {
        uint32_t rn = hw1 & 0xFu;
        uint32_t sysm = hw2 & 0xFFu;
        uint32_t val = r_[rn];
        switch (sysm) {
            case 0: case 1: case 2: case 3: // APSR/IAPSR/EAPSR/XPSR
                xpsr_ = (xpsr_ & 0x0FFFFFFFu) | (val & 0xF0000000u);
                break;
            case 8: // MSP
                msp_ = val & ~3u;
                if (active_exc_ != 0 || (control_ & 2u) == 0u) r_[13] = msp_;
                break;
            case 9: // PSP
                psp_ = val & ~3u;
                if (active_exc_ == 0 && (control_ & 2u) != 0u) r_[13] = psp_;
                break;
            case 16: // PRIMASK
                primask_ = val & 1u;
                break;
            case 20: // CONTROL
                if (active_exc_ == 0) {
                    control_ = val & 3u;
                    r_[13] = (control_ & 2u) ? psp_ : msp_;
                }
                break;
            default: break;
        }
        return 2;
    }

    // MRS: hw1 = 11110 011111 01111, hw2 = 1000 Rd SYSm
    if (hw1 == 0xF3EFu && (hw2 & 0xD000u) == 0x8000u) {
        uint32_t rd = (hw2 >> 8) & 0xFu;
        uint32_t sysm = hw2 & 0xFFu;
        uint32_t res = 0;
        switch (sysm) {
            case 0: res = xpsr_ & 0xF0000000u; break;
            case 1: res = xpsr_ & 0xF000003Fu; break;
            case 2: res = xpsr_ & 0xF0000000u; break;
            case 3: res = xpsr_ & 0xF000003Fu; break;
            case 5: res = xpsr_ & 0x3Fu; break; // IPSR
            case 6: res = 0; break;             // EPSR reads 0
            case 7: res = xpsr_ & 0x3Fu; break;
            case 8: res = msp_; break;
            case 9: res = psp_; break;
            case 16: res = primask_ & 1u; break;
            case 20: res = control_ & 3u; break;
            default: res = 0; break;
        }
        if (rd != 15u) r_[rd] = res;
        return 2;
    }

    // DSB / DMB / ISB: hw1 = 0xF3BF, hw2 = 0x8F4x / 0x8F5x / 0x8F6x
    if (hw1 == 0xF3BFu && (hw2 & 0xFF00u) == 0x8F00u) {
        return 1;
    }

    std::fprintf(stderr, "[RP2040] Unknown Thumb32 opcode %04X %04X at PC=0x%08X\n", hw1, hw2, pc0);
    faulted_ = true;
    return 1;
}

uint32_t CortexM0Plus::ppb_read32(uint32_t addr) {
    uint32_t off = addr & 0xFFFFFu;
    switch (off) {
        // SysTick
        case 0x0E010u: {
            uint32_t v = syst_csr_;
            syst_csr_ &= ~(1u << 16); // reading clears COUNTFLAG
            return v;
        }
        case 0x0E014u: return syst_rvr_;
        case 0x0E018u: return syst_cvr_;
        case 0x0E01Cu: return 10000u; // CALIB

        // NVIC
        case 0x0E100u: return nvic_iser_;
        case 0x0E180u: return nvic_iser_;
        case 0x0E200u: return nvic_ispr_ | nvic_line_;
        case 0x0E280u: return nvic_ispr_ | nvic_line_;

        // SCB
        case 0x0ED00u: return 0x410CC601u; // Cortex-M0+ CPUID
        case 0x0ED04u: { // ICSR
            uint32_t v = static_cast<uint32_t>(active_exc_) & 0x3Fu;
            if (pendsv_pending_)  v |= (1u << 28);
            if (systick_pending_) v |= (1u << 26);
            return v;
        }
        case 0x0ED08u: return vtor_;
        case 0x0ED0Cu: return 0xFA050000u; // AIRCR
        case 0x0ED10u: return scr_;
        case 0x0ED14u: return 0x00000208u; // CCR (STKALIGN | UNALIGN_TRP)
        case 0x0ED1Cu: return shpr2_;
        case 0x0ED20u: return shpr3_;
        default: break;
    }

    if (off >= 0x0E400u && off < 0x0E420u) {
        uint32_t base = (off - 0x0E400u);
        return static_cast<uint32_t>(nvic_ipr_[base]) |
               (static_cast<uint32_t>(nvic_ipr_[base + 1u]) << 8) |
               (static_cast<uint32_t>(nvic_ipr_[base + 2u]) << 16) |
               (static_cast<uint32_t>(nvic_ipr_[base + 3u]) << 24);
    }
    return 0;
}

void CortexM0Plus::ppb_write32(uint32_t addr, uint32_t val) {
    uint32_t off = addr & 0xFFFFFu;
    switch (off) {
        // SysTick
        case 0x0E010u:
            syst_csr_ = (syst_csr_ & (1u << 16)) | (val & 7u);
            break;
        case 0x0E014u:
            syst_rvr_ = val & 0x00FFFFFFu;
            break;
        case 0x0E018u:
            syst_cvr_ = 0;
            syst_csr_ &= ~(1u << 16);
            break;

        // NVIC
        case 0x0E100u: // ISER
            nvic_iser_ |= val;
            break;
        case 0x0E180u: // ICER
            nvic_iser_ &= ~val;
            break;
        case 0x0E200u: // ISPR
            nvic_ispr_ |= val;
            if (val & nvic_iser_) sleeping_ = false;
            break;
        case 0x0E280u: // ICPR
            nvic_ispr_ &= ~val;
            break;

        // SCB
        case 0x0ED04u: // ICSR
            if (val & (1u << 28)) { pendsv_pending_ = true; sleeping_ = false; }
            if (val & (1u << 27)) pendsv_pending_ = false;
            if (val & (1u << 26)) { systick_pending_ = true; sleeping_ = false; }
            if (val & (1u << 25)) systick_pending_ = false;
            break;
        case 0x0ED08u: // VTOR
            vtor_ = val & ~0xFFu;
            break;
        case 0x0ED0Cu: // AIRCR
            if ((val >> 16) == 0x05FAu && (val & 4u)) {
                reset(0x10000100u);
            }
            break;
        case 0x0ED10u: scr_ = val; break;
        case 0x0ED1Cu: shpr2_ = val; break;
        case 0x0ED20u: shpr3_ = val; break;
        default: break;
    }

    if (off >= 0x0E400u && off < 0x0E420u) {
        uint32_t base = (off - 0x0E400u);
        nvic_ipr_[base + 0u] = static_cast<uint8_t>((val >> 0) & 0xC0u);
        nvic_ipr_[base + 1u] = static_cast<uint8_t>((val >> 8) & 0xC0u);
        nvic_ipr_[base + 2u] = static_cast<uint8_t>((val >> 16) & 0xC0u);
        nvic_ipr_[base + 3u] = static_cast<uint8_t>((val >> 24) & 0xC0u);
    }
}

void CortexM0Plus::dump_regs() const {
    std::fprintf(stderr, "=== RP2040 Cortex-M0+ State (insns=%llu cycles=%llu) ===\n",
                 static_cast<unsigned long long>(total_insns_),
                 static_cast<unsigned long long>(total_cycles_));
    for (int i = 0; i < 16; i += 4) {
        std::fprintf(stderr, "  R%-2d=%08X  R%-2d=%08X  R%-2d=%08X  R%-2d=%08X\n",
                     i, r_[i], i + 1, r_[i + 1], i + 2, r_[i + 2], i + 3, r_[i + 3]);
    }
    std::fprintf(stderr, "  XPSR=%08X PRIMASK=%u CONTROL=%u VTOR=%08X EXC=%d\n",
                 xpsr_, primask_, control_, vtor_, active_exc_);
}

} // namespace rp2040
