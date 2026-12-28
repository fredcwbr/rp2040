#include "rp2040_pio.h"
#include "rp2040_cpu.h"
#include "rp2040_bus.h"
#include <cstring>

namespace rp2040 {

PioBlock::PioBlock(uint32_t index) : index_(index) {
    reset();
}

void PioBlock::attach(CortexM0Plus *cpu, Bus *bus) {
    cpu_ = cpu;
    bus_ = bus;
}

void PioBlock::reset() {
    ctrl_ = 0;
    fdebug_ = 0;
    irq_flags_ = 0;
    irq0_inte_ = irq0_intf_ = 0;
    irq1_inte_ = irq1_intf_ = 0;
    std::memset(instr_mem_, 0, sizeof(instr_mem_));
    for (auto &s : sm_) s = SmState{};
}

void PioBlock::update_irqs() {
    if (!cpu_) return;
    uint32_t raw_int = (irq_flags_ & 0xFu) << 8;
    for (uint32_t i = 0; i < NUM_SM; i++) {
        if (!sm_[i].rx_fifo.empty()) raw_int |= (1u << i);
        if (sm_[i].tx_fifo.size() < FIFO_DEPTH) raw_int |= (1u << (i + 4u));
    }
    uint32_t base_irq = (index_ == 0u) ? 7u : 9u;
    cpu_->set_irq_level(base_irq + 0u, ((raw_int | irq0_intf_) & irq0_inte_) != 0u);
    cpu_->set_irq_level(base_irq + 1u, ((raw_int | irq1_intf_) & irq1_inte_) != 0u);
}

void PioBlock::apply_sideset(uint32_t i, uint16_t instr) {
    auto &s = sm_[i];
    uint32_t sideset_count = (s.pinctrl >> 29) & 7u;
    if (sideset_count == 0u || !bus_) return;
    bool side_en = (s.execctrl & (1u << 30)) != 0u;
    uint32_t raw = (instr >> 8) & 0x1Fu;
    if (side_en) {
        if ((raw & 0x10u) == 0u) return; // optional side-set not enabled on this instruction
        sideset_count -= 1u;
        raw &= 0x0Fu;
    }
    if (sideset_count == 0u) return;
    uint32_t val = raw >> (5u - sideset_count - (side_en ? 1u : 0u));
    uint32_t base = (s.pinctrl >> 10) & 0x1Fu;
    bool side_pindir = (s.execctrl & (1u << 29)) != 0u;
    uint32_t mask = ((1u << sideset_count) - 1u) << base;
    uint32_t shifted = (val << base) & mask;
    uint32_t cur = side_pindir ? bus_->gpio_oe() : bus_->gpio_out();
    uint32_t next = (cur & ~mask) | shifted;
    // Update SIO GPIO out/oe directly
    bus_->write32(side_pindir ? 0xD0000020u : 0xD0000010u, next);
}

bool PioBlock::exec_instr(uint32_t i, uint16_t instr, bool forced) {
    auto &s = sm_[i];
    uint32_t op = (instr >> 13) & 7u;
    uint32_t sideset_count = (s.pinctrl >> 29) & 7u;
    uint32_t delay_bits = 5u - sideset_count;
    uint32_t delay_mask = (delay_bits > 0u) ? ((1u << delay_bits) - 1u) : 0u;
    uint8_t delay = static_cast<uint8_t>((instr >> 8) & delay_mask);

    bool stalled = false;
    bool branched = false;
    uint32_t next_pc = s.pc;

    apply_sideset(i, instr);

    switch (op) {
        case 0u: { // JMP
            uint32_t cond = (instr >> 5) & 7u;
            uint32_t addr = instr & 0x1Fu;
            bool take = false;
            switch (cond) {
                case 0u: take = true; break;
                case 1u: take = (s.x == 0u); break;
                case 2u: take = (s.x != 0u); s.x--; break;
                case 3u: take = (s.y == 0u); break;
                case 4u: take = (s.y != 0u); s.y--; break;
                case 5u: take = (s.x != s.y); break;
                case 6u: {
                    uint32_t pin = (s.execctrl >> 24) & 0x1Fu;
                    take = bus_ && (((bus_->gpio_in() >> pin) & 1u) != 0u);
                    break;
                }
                case 7u: {
                    uint32_t thresh = (s.shiftctrl >> 25) & 0x1Fu;
                    if (thresh == 0u) thresh = 32u;
                    take = (s.osr_shift_count < thresh);
                    break;
                }
            }
            if (take) { next_pc = addr; branched = true; }
            break;
        }

        case 1u: { // WAIT
            bool pol = ((instr >> 7) & 1u) != 0u;
            uint32_t src = (instr >> 5) & 3u;
            uint32_t idx = instr & 0x1Fu;
            bool met = true;
            if (src == 0u && bus_) { // GPIO
                met = (((bus_->gpio_in() >> idx) & 1u) != 0u) == pol;
            } else if (src == 1u && bus_) { // PIN (relative to IN_BASE)
                uint32_t pin = ((s.pinctrl >> 15) + idx) & 0x1Fu;
                met = (((bus_->gpio_in() >> pin) & 1u) != 0u) == pol;
            } else if (src == 2u) { // IRQ
                uint32_t flag = (idx & 0x10u) ? ((idx + i) & 3u) | (idx & 4u) : (idx & 7u);
                bool set = ((irq_flags_ >> flag) & 1u) != 0u;
                met = (set == pol);
                if (met && pol) irq_flags_ &= ~(1u << flag);
            }
            if (!met) stalled = true;
            break;
        }

        case 2u: { // IN
            uint32_t src = (instr >> 5) & 7u;
            uint32_t cnt = instr & 0x1Fu;
            if (cnt == 0u) cnt = 32u;
            uint32_t data = 0u;
            switch (src) {
                case 0u: { // PINS
                    uint32_t base = (s.pinctrl >> 15) & 0x1Fu;
                    uint32_t pins = bus_ ? bus_->gpio_in() : 0u;
                    data = (pins >> base) | (pins << (32u - base));
                    break;
                }
                case 1u: data = s.x; break;
                case 2u: data = s.y; break;
                case 3u: data = 0u; break;
                case 6u: data = s.isr; break;
                case 7u: data = s.osr; break;
                default: data = 0u; break;
            }
            uint32_t mask = (cnt == 32u) ? 0xFFFFFFFFu : ((1u << cnt) - 1u);
            data &= mask;
            bool shift_right = (s.shiftctrl & (1u << 18)) != 0u;
            if (shift_right) {
                s.isr = (cnt == 32u) ? data : ((s.isr >> cnt) | (data << (32u - cnt)));
            } else {
                s.isr = (cnt == 32u) ? data : ((s.isr << cnt) | data);
            }
            s.isr_shift_count = static_cast<uint8_t>(std::min<uint32_t>(32u, s.isr_shift_count + cnt));
            bool autopush = (s.shiftctrl & (1u << 16)) != 0u;
            uint32_t push_th = (s.shiftctrl >> 20) & 0x1Fu;
            if (push_th == 0u) push_th = 32u;
            if (autopush && s.isr_shift_count >= push_th) {
                if (s.rx_fifo.size() < FIFO_DEPTH) {
                    s.rx_fifo.push_back(s.isr);
                    s.isr = 0;
                    s.isr_shift_count = 0;
                } else {
                    stalled = true;
                }
            }
            break;
        }

        case 3u: { // OUT
            uint32_t dst = (instr >> 5) & 7u;
            uint32_t cnt = instr & 0x1Fu;
            if (cnt == 0u) cnt = 32u;
            bool autopull = (s.shiftctrl & (1u << 17)) != 0u;
            uint32_t pull_th = (s.shiftctrl >> 25) & 0x1Fu;
            if (pull_th == 0u) pull_th = 32u;
            if (autopull && s.osr_shift_count >= pull_th) {
                if (!s.tx_fifo.empty()) {
                    s.osr = s.tx_fifo.front();
                    s.tx_fifo.pop_front();
                    s.osr_shift_count = 0;
                } else {
                    stalled = true;
                    break;
                }
            }
            bool shift_right = (s.shiftctrl & (1u << 19)) != 0u;
            uint32_t mask = (cnt == 32u) ? 0xFFFFFFFFu : ((1u << cnt) - 1u);
            uint32_t data = 0u;
            if (shift_right) {
                data = s.osr & mask;
                s.osr = (cnt == 32u) ? 0u : (s.osr >> cnt);
            } else {
                data = (cnt == 32u) ? s.osr : (s.osr >> (32u - cnt));
                s.osr = (cnt == 32u) ? 0u : (s.osr << cnt);
            }
            s.osr_shift_count = static_cast<uint8_t>(std::min<uint32_t>(32u, s.osr_shift_count + cnt));
            switch (dst) {
                case 0u: if (bus_) { // PINS
                    uint32_t base = s.pinctrl & 0x1Fu;
                    uint32_t ocnt = (s.pinctrl >> 20) & 0x3Fu;
                    uint32_t omask = (ocnt >= 32u) ? 0xFFFFFFFFu : (((1u << ocnt) - 1u) << base);
                    bus_->write32(0xD0000010u, (bus_->gpio_out() & ~omask) | ((data << base) & omask));
                } break;
                case 1u: s.x = data; break;
                case 2u: s.y = data; break;
                case 4u: if (bus_) { // PINDIRS
                    uint32_t base = s.pinctrl & 0x1Fu;
                    uint32_t ocnt = (s.pinctrl >> 20) & 0x3Fu;
                    uint32_t omask = (ocnt >= 32u) ? 0xFFFFFFFFu : (((1u << ocnt) - 1u) << base);
                    bus_->write32(0xD0000020u, (bus_->gpio_oe() & ~omask) | ((data << base) & omask));
                } break;
                case 5u: next_pc = data & 0x1Fu; branched = true; break;
                case 6u: s.isr = data; s.isr_shift_count = static_cast<uint8_t>(cnt); break;
                case 7u: exec_instr(i, static_cast<uint16_t>(data), true); break;
                default: break;
            }
            break;
        }

        case 4u: { // PUSH / PULL
            bool is_pull = ((instr >> 7) & 1u) != 0u;
            bool if_cond = ((instr >> 6) & 1u) != 0u;
            bool block   = ((instr >> 5) & 1u) != 0u;
            if (!is_pull) { // PUSH
                uint32_t push_th = (s.shiftctrl >> 20) & 0x1Fu;
                if (push_th == 0u) push_th = 32u;
                if (!if_cond || s.isr_shift_count >= push_th) {
                    if (s.rx_fifo.size() < FIFO_DEPTH) {
                        s.rx_fifo.push_back(s.isr);
                        s.isr = 0;
                        s.isr_shift_count = 0;
                    } else if (block) {
                        stalled = true;
                    } else {
                        fdebug_ |= (1u << i); // RXSTALL
                        s.isr = 0;
                        s.isr_shift_count = 0;
                    }
                }
            } else { // PULL
                uint32_t pull_th = (s.shiftctrl >> 25) & 0x1Fu;
                if (pull_th == 0u) pull_th = 32u;
                if (!if_cond || s.osr_shift_count >= pull_th) {
                    if (!s.tx_fifo.empty()) {
                        s.osr = s.tx_fifo.front();
                        s.tx_fifo.pop_front();
                        s.osr_shift_count = 0;
                    } else if (block) {
                        stalled = true;
                    } else {
                        s.osr = s.x;
                        s.osr_shift_count = 0;
                    }
                }
            }
            break;
        }

        case 5u: { // MOV
            uint32_t dst = (instr >> 5) & 7u;
            uint32_t mop = (instr >> 3) & 3u;
            uint32_t src = instr & 7u;
            uint32_t val = 0u;
            switch (src) {
                case 0u: {
                    uint32_t base = (s.pinctrl >> 15) & 0x1Fu;
                    uint32_t pins = bus_ ? bus_->gpio_in() : 0u;
                    val = (pins >> base) | (pins << (32u - base));
                    break;
                }
                case 1u: val = s.x; break;
                case 2u: val = s.y; break;
                case 3u: val = 0u; break;
                case 5u: val = 0u; break; // STATUS
                case 6u: val = s.isr; break;
                case 7u: val = s.osr; break;
                default: val = 0u; break;
            }
            if (mop == 1u) val = ~val;
            else if (mop == 2u) {
                uint32_t rev = 0;
                for (int b = 0; b < 32; b++) rev = (rev << 1) | ((val >> b) & 1u);
                val = rev;
            }
            switch (dst) {
                case 0u: if (bus_) bus_->write32(0xD0000010u, val); break;
                case 1u: s.x = val; break;
                case 2u: s.y = val; break;
                case 4u: exec_instr(i, static_cast<uint16_t>(val), true); break;
                case 5u: next_pc = val & 0x1Fu; branched = true; break;
                case 6u: s.isr = val; s.isr_shift_count = 0; break;
                case 7u: s.osr = val; s.osr_shift_count = 0; break;
                default: break;
            }
            break;
        }

        case 6u: { // IRQ
            bool clr  = ((instr >> 6) & 1u) != 0u;
            bool wait = ((instr >> 5) & 1u) != 0u;
            uint32_t idx = instr & 0x1Fu;
            uint32_t flag = (idx & 0x10u) ? (((idx + i) & 3u) | (idx & 4u)) : (idx & 7u);
            if (clr) {
                irq_flags_ &= ~(1u << flag);
            } else {
                irq_flags_ |= (1u << flag);
                if (wait && ((irq_flags_ >> flag) & 1u)) stalled = true;
            }
            break;
        }

        case 7u: { // SET
            uint32_t dst = (instr >> 5) & 7u;
            uint32_t data = instr & 0x1Fu;
            switch (dst) {
                case 0u: if (bus_) { // PINS
                    uint32_t base = (s.pinctrl >> 5) & 0x1Fu;
                    uint32_t scnt = (s.pinctrl >> 26) & 7u;
                    uint32_t smask = ((1u << scnt) - 1u) << base;
                    bus_->write32(0xD0000010u, (bus_->gpio_out() & ~smask) | ((data << base) & smask));
                } break;
                case 1u: s.x = data; break;
                case 2u: s.y = data; break;
                case 4u: if (bus_) { // PINDIRS
                    uint32_t base = (s.pinctrl >> 5) & 0x1Fu;
                    uint32_t scnt = (s.pinctrl >> 26) & 7u;
                    uint32_t smask = ((1u << scnt) - 1u) << base;
                    bus_->write32(0xD0000020u, (bus_->gpio_oe() & ~smask) | ((data << base) & smask));
                } break;
                default: break;
            }
            break;
        }
    }

    s.stalled = stalled;
    if (!stalled) {
        if (!forced) {
            if (branched) {
                s.pc = next_pc;
            } else {
                uint32_t wrap_top = (s.execctrl >> 12) & 0x1Fu;
                uint32_t wrap_bot = (s.execctrl >> 7) & 0x1Fu;
                s.pc = (s.pc == wrap_top) ? wrap_bot : ((s.pc + 1u) & 0x1Fu);
            }
            s.delay_cycles = delay;
        }
    }
    update_irqs();
    return !stalled;
}

void PioBlock::step_sm(uint32_t i) {
    auto &s = sm_[i];
    if (s.delay_cycles > 0u) {
        s.delay_cycles--;
        return;
    }
    exec_instr(i, instr_mem_[s.pc & 0x1Fu], false);
}

void PioBlock::step_cycle() {
    if ((ctrl_ & 0xFu) == 0u) return;
    for (uint32_t i = 0; i < NUM_SM; i++) {
        if (ctrl_ & (1u << i)) {
            step_sm(i);
        }
    }
}

uint32_t PioBlock::reg_read32(uint32_t addr) {
    uint32_t off = addr & 0xFFCu;
    switch (off) {
        case 0x000u: return ctrl_;
        case 0x004u: { // FSTAT
            uint32_t fstat = 0u;
            for (uint32_t i = 0; i < NUM_SM; i++) {
                if (sm_[i].rx_fifo.size() >= FIFO_DEPTH) fstat |= (1u << i);
                if (sm_[i].rx_fifo.empty())              fstat |= (1u << (i + 8u));
                if (sm_[i].tx_fifo.size() >= FIFO_DEPTH) fstat |= (1u << (i + 16u));
                if (sm_[i].tx_fifo.empty())              fstat |= (1u << (i + 24u));
            }
            return fstat;
        }
        case 0x008u: return fdebug_;
        case 0x00Cu: { // FLEVEL
            uint32_t fl = 0u;
            for (uint32_t i = 0; i < NUM_SM; i++) {
                fl |= (static_cast<uint32_t>(sm_[i].tx_fifo.size()) & 0xFu) << (i * 8u);
                fl |= (static_cast<uint32_t>(sm_[i].rx_fifo.size()) & 0xFu) << (i * 8u + 4u);
            }
            return fl;
        }
        case 0x020u: case 0x024u: case 0x028u: case 0x02Cu: { // RXF0..3
            uint32_t i = (off - 0x020u) >> 2;
            if (sm_[i].rx_fifo.empty()) return 0u;
            uint32_t v = sm_[i].rx_fifo.front();
            sm_[i].rx_fifo.pop_front();
            update_irqs();
            return v;
        }
        case 0x030u: return irq_flags_;
        case 0x12Cu: return irq0_inte_;
        case 0x130u: return irq0_intf_;
        case 0x138u: return irq1_inte_;
        case 0x13Cu: return irq1_intf_;
        default: break;
    }

    if (off >= 0x0C8u && off < 0x128u) {
        uint32_t i = (off - 0x0C8u) / 0x18u;
        uint32_t sub = (off - 0x0C8u) % 0x18u;
        if (i < NUM_SM) {
            auto &s = sm_[i];
            switch (sub) {
                case 0x00u: return s.clkdiv;
                case 0x04u: return s.execctrl;
                case 0x08u: return s.shiftctrl;
                case 0x0Cu: return s.pc;
                case 0x10u: return instr_mem_[s.pc & 0x1Fu];
                case 0x14u: return s.pinctrl;
            }
        }
    }
    return 0u;
}

void PioBlock::reg_write32(uint32_t addr, uint32_t val) {
    uint32_t alias = (addr >> 12) & 0x3u;
    uint32_t off = addr & 0xFFCu;

    auto apply = [&](uint32_t cur) -> uint32_t {
        if (alias == 0u) return val;
        if (alias == 1u) return cur ^ val;
        if (alias == 2u) return cur | val;
        return cur & ~val;
    };

    if (off == 0x000u) { // CTRL
        uint32_t next = apply(ctrl_);
        ctrl_ = next & 0xFu;
        uint32_t restart = (next >> 4) & 0xFu;
        for (uint32_t i = 0; i < NUM_SM; i++) {
            if (restart & (1u << i)) {
                sm_[i].isr_shift_count = 0;
                sm_[i].osr_shift_count = 32;
                sm_[i].delay_cycles = 0;
            }
        }
        return;
    }
    if (off == 0x008u) { fdebug_ &= ~val; return; }
    if (off >= 0x010u && off < 0x020u) { // TXF0..3
        uint32_t i = (off - 0x010u) >> 2;
        if (sm_[i].tx_fifo.size() < FIFO_DEPTH) sm_[i].tx_fifo.push_back(val);
        update_irqs();
        return;
    }
    if (off == 0x030u) { irq_flags_ &= ~val; update_irqs(); return; }
    if (off == 0x034u) { irq_flags_ |= (val & 0xFFu); update_irqs(); return; }
    if (off >= 0x048u && off < 0x0C8u) { // INSTR_MEM0..31
        uint32_t slot = (off - 0x048u) >> 2;
        instr_mem_[slot] = static_cast<uint16_t>(val & 0xFFFFu);
        return;
    }
    if (off >= 0x0C8u && off < 0x128u) {
        uint32_t i = (off - 0x0C8u) / 0x18u;
        uint32_t sub = (off - 0x0C8u) % 0x18u;
        if (i < NUM_SM) {
            auto &s = sm_[i];
            switch (sub) {
                case 0x00u: s.clkdiv = apply(s.clkdiv); break;
                case 0x04u: s.execctrl = apply(s.execctrl); break;
                case 0x08u: s.shiftctrl = apply(s.shiftctrl); break;
                case 0x10u: exec_instr(i, static_cast<uint16_t>(val & 0xFFFFu), true); break;
                case 0x14u: s.pinctrl = apply(s.pinctrl); break;
                default: break;
            }
        }
        return;
    }
    if (off == 0x12Cu) { irq0_inte_ = apply(irq0_inte_); update_irqs(); }
    else if (off == 0x130u) { irq0_intf_ = apply(irq0_intf_); update_irqs(); }
    else if (off == 0x138u) { irq1_inte_ = apply(irq1_inte_); update_irqs(); }
    else if (off == 0x13Cu) { irq1_intf_ = apply(irq1_intf_); update_irqs(); }
}

} // namespace rp2040
