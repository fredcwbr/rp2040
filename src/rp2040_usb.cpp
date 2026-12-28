#include "rp2040_usb.h"
#include "rp2040_cpu.h"
#include "rp2040_console.h"
#include <algorithm>
#include <cstring>

namespace rp2040 {

namespace {

constexpr uint32_t IRQ_USBCTRL = 5u;

// USBCTRL_REGS offsets
constexpr uint32_t REG_ADDR_ENDP         = 0x00u;
constexpr uint32_t REG_MAIN_CTRL         = 0x40u;
constexpr uint32_t REG_SOF_WR            = 0x44u;
constexpr uint32_t REG_SOF_RD            = 0x48u;
constexpr uint32_t REG_SIE_CTRL          = 0x4Cu;
constexpr uint32_t REG_SIE_STATUS        = 0x50u;
constexpr uint32_t REG_BUFF_STATUS       = 0x58u;
constexpr uint32_t REG_BUFF_CPU_HANDLE   = 0x5Cu;
constexpr uint32_t REG_EP_ABORT          = 0x60u;
constexpr uint32_t REG_EP_ABORT_DONE     = 0x64u;
constexpr uint32_t REG_EP_STALL_ARM      = 0x68u;
constexpr uint32_t REG_EP_STALL_NAK      = 0x70u;
constexpr uint32_t REG_USB_MUXING        = 0x74u;
constexpr uint32_t REG_USB_PWR           = 0x78u;
constexpr uint32_t REG_INTR              = 0x8Cu;
constexpr uint32_t REG_INTE              = 0x90u;
constexpr uint32_t REG_INTF              = 0x94u;
constexpr uint32_t REG_INTS              = 0x98u;

// SIE_CTRL bits
constexpr uint32_t SIE_CTRL_PULLUP_EN    = 1u << 16;

// SIE_STATUS bits
constexpr uint32_t SIE_STAT_VBUS         = 1u << 0;
constexpr uint32_t SIE_STAT_SPEED_FS     = 1u << 8; // Full-speed (12 Mbps)
constexpr uint32_t SIE_STAT_CONNECTED    = 1u << 16;
constexpr uint32_t SIE_STAT_SETUP_REC    = 1u << 17;
constexpr uint32_t SIE_STAT_TRANS_COMP   = 1u << 18;
constexpr uint32_t SIE_STAT_BUS_RESET    = 1u << 19;

// INTR / INTE bits
constexpr uint32_t INT_BUFF_STATUS       = 1u << 4;
constexpr uint32_t INT_BUS_RESET         = 1u << 12;
constexpr uint32_t INT_SETUP_REQ         = 1u << 16;
constexpr uint32_t INT_DEV_SOF           = 1u << 17;

// DPRAM offsets
constexpr uint32_t DPRAM_SETUP_OFF       = 0x000u;
constexpr uint32_t DPRAM_EP_CTRL_BASE    = 0x008u; // EP1..15 (8 bytes each: IN, OUT)
constexpr uint32_t DPRAM_BUF_CTRL_BASE   = 0x080u; // EP0..15 (8 bytes each: IN, OUT)
constexpr uint32_t DPRAM_EP0_DATA_OFF    = 0x100u;

// BUF_CTRL halfword bits
constexpr uint16_t BUF_LEN_MASK          = 0x03FFu;
constexpr uint16_t BUF_AVAIL             = 1u << 10;
constexpr uint16_t BUF_STALL             = 1u << 11;
constexpr uint16_t BUF_PID_DATA1         = 1u << 13;
constexpr uint16_t BUF_LAST              = 1u << 14;
constexpr uint16_t BUF_FULL              = 1u << 15;

} // namespace

UsbController::UsbController() {
    reset();
}

void UsbController::attach(CortexM0Plus *cpu, ConsoleBridge *console) {
    cpu_ = cpu;
    console_ = console;
}

void UsbController::reset() {
    std::memset(dpram_, 0, sizeof(dpram_));
    std::memset(regs_, 0, sizeof(regs_));
    addr_endp_ = 0;
    main_ctrl_ = 0;
    sof_rd_ = 0;
    sie_ctrl_ = 0;
    sie_status_ = SIE_STAT_VBUS | SIE_STAT_SPEED_FS;
    buff_status_ = 0;
    buff_cpu_should_handle_ = 0;
    ep_abort_ = 0;
    ep_abort_done_ = 0;
    ep_stall_arm_ = 0;
    ep_status_stall_nak_ = 0;
    usb_muxing_ = 0;
    usb_pwr_ = 0;
    inte_ = 0;
    intf_ = 0;
    intr_sof_ = 0;

    host_state_ = HostState::DETACHED;
    last_sof_us_ = 0;
    state_wait_until_us_ = 0;
    cfg_total_len_ = 0;
    ctrl_rx_buf_.clear();
    ctrl_expected_len_ = 0;
    cdc_ctrl_iface_ = 0;
    cdc_in_ep_ = 2;
    cdc_out_ep_ = 2;
    update_irq();
}

uint32_t UsbController::dpram_get32(uint32_t off) const {
    uint32_t v = 0;
    if (off + 4u <= DPRAM_SIZE) std::memcpy(&v, &dpram_[off], 4);
    return v;
}

void UsbController::dpram_set32(uint32_t off, uint32_t v) {
    if (off + 4u <= DPRAM_SIZE) std::memcpy(&dpram_[off], &v, 4);
}

uint8_t UsbController::dpram_read8(uint32_t off) {
    return (off < DPRAM_SIZE) ? dpram_[off] : 0u;
}

uint16_t UsbController::dpram_read16(uint32_t off) {
    if (off + 2u > DPRAM_SIZE) return 0u;
    return static_cast<uint16_t>(dpram_[off]) | (static_cast<uint16_t>(dpram_[off + 1u]) << 8);
}

uint32_t UsbController::dpram_read32(uint32_t off) {
    return dpram_get32(off & ~3u);
}

void UsbController::dpram_write8(uint32_t off, uint8_t val) {
    if (off < DPRAM_SIZE) dpram_[off] = val;
}

void UsbController::dpram_write16(uint32_t off, uint16_t val) {
    if (off + 2u <= DPRAM_SIZE) {
        dpram_[off] = static_cast<uint8_t>(val & 0xFFu);
        dpram_[off + 1u] = static_cast<uint8_t>(val >> 8);
    }
}

void UsbController::dpram_write32(uint32_t off, uint32_t val) {
    dpram_set32(off & ~3u, val);
}

uint32_t UsbController::compute_intr() const {
    uint32_t intr = 0u;
    if (buff_status_ != 0u)              intr |= INT_BUFF_STATUS;
    if (sie_status_ & SIE_STAT_BUS_RESET) intr |= INT_BUS_RESET;
    if (sie_status_ & SIE_STAT_SETUP_REC) intr |= INT_SETUP_REQ;
    if (intr_sof_)                       intr |= INT_DEV_SOF;
    return intr;
}

void UsbController::update_irq() {
    if (!cpu_) return;
    uint32_t ints = (compute_intr() | intf_) & inte_;
    cpu_->set_irq_level(IRQ_USBCTRL, ints != 0u);
}

uint32_t UsbController::reg_read32(uint32_t addr) {
    uint32_t off = addr & 0xFFCu;
    switch (off) {
        case REG_ADDR_ENDP:       return addr_endp_;
        case REG_MAIN_CTRL:       return main_ctrl_;
        case REG_SOF_RD:
            intr_sof_ = 0; // Reading SOF_RD clears DEV_SOF interrupt
            update_irq();
            return sof_rd_ & 0x7FFu;
        case REG_SIE_CTRL:        return sie_ctrl_;
        case REG_SIE_STATUS:      return sie_status_;
        case REG_BUFF_STATUS:     return buff_status_;
        case REG_BUFF_CPU_HANDLE: return buff_cpu_should_handle_;
        case REG_EP_ABORT:        return ep_abort_;
        case REG_EP_ABORT_DONE:   return ep_abort_done_;
        case REG_EP_STALL_ARM:    return ep_stall_arm_;
        case REG_EP_STALL_NAK:    return ep_status_stall_nak_;
        case REG_USB_MUXING:      return usb_muxing_;
        case REG_USB_PWR:         return usb_pwr_;
        case REG_INTR:            return compute_intr();
        case REG_INTE:            return inte_;
        case REG_INTF:            return intf_;
        case REG_INTS:            return (compute_intr() | intf_) & inte_;
        default:
            return ((off >> 2) < 64u) ? regs_[off >> 2] : 0u;
    }
}

void UsbController::reg_write32(uint32_t addr, uint32_t val) {
    uint32_t alias = (addr >> 12) & 0x3u;
    uint32_t off = addr & 0xFFCu;

    auto apply = [&](uint32_t cur) -> uint32_t {
        if (alias == 0u) return val;
        if (alias == 1u) return cur ^ val;
        if (alias == 2u) return cur | val;
        return cur & ~val;
    };

    // W1C registers: SIE_STATUS sticky bits, BUFF_STATUS, EP_ABORT_DONE, EP_STALL_NAK
    if (off == REG_SIE_STATUS) {
        if (alias == 0u || alias == 3u) {
            uint32_t w1c_mask = SIE_STAT_SETUP_REC | SIE_STAT_TRANS_COMP | SIE_STAT_BUS_RESET;
            sie_status_ &= ~(val & w1c_mask);
            update_irq();
        }
        return;
    }
    if (off == REG_BUFF_STATUS) {
        if (alias == 0u || alias == 3u) {
            buff_status_ &= ~val;
            update_irq();
        }
        return;
    }
    if (off == REG_EP_ABORT_DONE) {
        if (alias == 0u || alias == 3u) ep_abort_done_ &= ~val;
        return;
    }
    if (off == REG_EP_STALL_NAK) {
        if (alias == 0u || alias == 3u) ep_status_stall_nak_ &= ~val;
        return;
    }

    switch (off) {
        case REG_ADDR_ENDP:  addr_endp_ = apply(addr_endp_); break;
        case REG_MAIN_CTRL:  main_ctrl_ = apply(main_ctrl_); break;
        case REG_SIE_CTRL: {
            uint32_t prev = sie_ctrl_;
            sie_ctrl_ = apply(sie_ctrl_);
            if (!(prev & SIE_CTRL_PULLUP_EN) && (sie_ctrl_ & SIE_CTRL_PULLUP_EN)) {
                sie_status_ |= SIE_STAT_CONNECTED | SIE_STAT_VBUS | SIE_STAT_SPEED_FS;
                host_state_ = HostState::SEND_BUS_RESET;
            } else if ((prev & SIE_CTRL_PULLUP_EN) && !(sie_ctrl_ & SIE_CTRL_PULLUP_EN)) {
                sie_status_ &= ~SIE_STAT_CONNECTED;
                host_state_ = HostState::DETACHED;
            }
            break;
        }
        case REG_EP_ABORT:
            ep_abort_ = apply(ep_abort_);
            ep_abort_done_ |= ep_abort_;
            break;
        case REG_EP_STALL_ARM: ep_stall_arm_ = apply(ep_stall_arm_); break;
        case REG_USB_MUXING:   usb_muxing_ = apply(usb_muxing_); break;
        case REG_USB_PWR:      usb_pwr_ = apply(usb_pwr_); break;
        case REG_INTE:         inte_ = apply(inte_); update_irq(); break;
        case REG_INTF:         intf_ = apply(intf_); update_irq(); break;
        default:
            if ((off >> 2) < 64u) regs_[off >> 2] = apply(regs_[off >> 2]);
            break;
    }
}

void UsbController::send_setup_packet(const uint8_t pkt[8]) {
    std::memcpy(&dpram_[DPRAM_SETUP_OFF], pkt, 8);
    // Clear EP0 IN & OUT buffer control before setup
    dpram_set32(DPRAM_BUF_CTRL_BASE + 0u, 0u);
    dpram_set32(DPRAM_BUF_CTRL_BASE + 4u, 0u);
    sie_status_ |= SIE_STAT_SETUP_REC;
    update_irq();
}

bool UsbController::try_complete_ep0_in(std::vector<uint8_t> *out_data) {
    if (buff_status_ & (1u << 0)) return false; // Wait for CPU to ack previous EP0 IN
    uint32_t bc = dpram_get32(DPRAM_BUF_CTRL_BASE + 0u);
    uint16_t b0 = static_cast<uint16_t>(bc & 0xFFFFu);
    if ((b0 & BUF_AVAIL) == 0u) return false;

    uint16_t len = b0 & BUF_LEN_MASK;
    if (out_data && len > 0u) {
        out_data->insert(out_data->end(), &dpram_[DPRAM_EP0_DATA_OFF], &dpram_[DPRAM_EP0_DATA_OFF + len]);
    }
    b0 &= static_cast<uint16_t>(~(BUF_AVAIL | BUF_FULL));
    dpram_set32(DPRAM_BUF_CTRL_BASE + 0u, (bc & 0xFFFF0000u) | b0);
    buff_status_ |= (1u << 0); // EP0 IN done
    update_irq();
    return true;
}

bool UsbController::try_complete_ep0_out(const uint8_t *data, uint16_t len) {
    if (buff_status_ & (1u << 1)) return false; // Wait for CPU to ack previous EP0 OUT
    uint32_t bc = dpram_get32(DPRAM_BUF_CTRL_BASE + 4u);
    uint16_t b0 = static_cast<uint16_t>(bc & 0xFFFFu);
    if ((b0 & BUF_AVAIL) == 0u) return false;

    uint16_t max_len = b0 & BUF_LEN_MASK;
    uint16_t actual = std::min(len, max_len);
    if (data && actual > 0u) {
        std::memcpy(&dpram_[DPRAM_EP0_DATA_OFF], data, actual);
    }
    b0 = static_cast<uint16_t>((b0 & ~(BUF_AVAIL | BUF_LEN_MASK)) | BUF_FULL | actual);
    dpram_set32(DPRAM_BUF_CTRL_BASE + 4u, (bc & 0xFFFF0000u) | b0);
    buff_status_ |= (1u << 1); // EP0 OUT done
    update_irq();
    return true;
}

void UsbController::parse_config_descriptor(const std::vector<uint8_t> &desc) {
    size_t pos = 0;
    uint8_t cur_iface = 0;
    uint8_t cur_class = 0;
    while (pos + 2u <= desc.size()) {
        uint8_t bLen = desc[pos];
        uint8_t bType = desc[pos + 1u];
        if (bLen < 2u || pos + bLen > desc.size()) break;

        if (bType == 0x04u && bLen >= 9u) { // Interface descriptor
            cur_iface = desc[pos + 2u];
            cur_class = desc[pos + 5u];
            if (cur_class == 0x02u) { // CDC Control Interface
                cdc_ctrl_iface_ = cur_iface;
            }
        } else if (bType == 0x05u && bLen >= 7u) { // Endpoint descriptor
            uint8_t ep_addr = desc[pos + 2u];
            uint8_t attrs   = desc[pos + 3u] & 0x03u;
            if (cur_class == 0x0Au && attrs == 0x02u) { // CDC Data Interface Bulk EP
                uint8_t ep_num = ep_addr & 0x0Fu;
                if (ep_addr & 0x80u) cdc_in_ep_ = ep_num;
                else                 cdc_out_ep_ = ep_num;
            }
        }
        pos += bLen;
    }
}

void UsbController::service_host_enum(uint64_t now_us) {
    if (now_us < state_wait_until_us_) return;

    switch (host_state_) {
        case HostState::DETACHED:
            break;

        case HostState::SEND_BUS_RESET:
            sie_status_ |= SIE_STAT_BUS_RESET;
            update_irq();
            host_state_ = HostState::WAIT_RESET_CLEAR;
            state_wait_until_us_ = now_us + 200u;
            break;

        case HostState::WAIT_RESET_CLEAR:
            if ((sie_status_ & SIE_STAT_BUS_RESET) == 0u) {
                host_state_ = HostState::SEND_GET_DEV_DESC;
            }
            break;

        case HostState::SEND_GET_DEV_DESC: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            static const uint8_t req[8] = { 0x80, 0x06, 0x00, 0x01, 0x00, 0x00, 0x12, 0x00 };
            ctrl_rx_buf_.clear();
            ctrl_expected_len_ = 18;
            send_setup_packet(req);
            host_state_ = HostState::WAIT_GET_DEV_DESC_DATA;
            break;
        }

        case HostState::WAIT_GET_DEV_DESC_DATA:
            if (try_complete_ep0_in(&ctrl_rx_buf_)) {
                if (ctrl_rx_buf_.size() >= ctrl_expected_len_) {
                    host_state_ = HostState::WAIT_GET_DEV_DESC_STATUS;
                }
            }
            break;

        case HostState::WAIT_GET_DEV_DESC_STATUS:
            if (try_complete_ep0_out(nullptr, 0)) {
                host_state_ = HostState::SEND_SET_ADDR;
            }
            break;

        case HostState::SEND_SET_ADDR: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            static const uint8_t req[8] = { 0x00, 0x05, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
            send_setup_packet(req);
            host_state_ = HostState::WAIT_SET_ADDR_STATUS;
            break;
        }

        case HostState::WAIT_SET_ADDR_STATUS:
            if (try_complete_ep0_in(nullptr)) {
                host_state_ = HostState::SEND_GET_CFG_HDR;
            }
            break;

        case HostState::SEND_GET_CFG_HDR: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            static const uint8_t req[8] = { 0x80, 0x06, 0x00, 0x02, 0x00, 0x00, 0x09, 0x00 };
            ctrl_rx_buf_.clear();
            ctrl_expected_len_ = 9;
            send_setup_packet(req);
            host_state_ = HostState::WAIT_GET_CFG_HDR_DATA;
            break;
        }

        case HostState::WAIT_GET_CFG_HDR_DATA:
            if (try_complete_ep0_in(&ctrl_rx_buf_)) {
                if (ctrl_rx_buf_.size() >= 9u) {
                    cfg_total_len_ = static_cast<uint16_t>(ctrl_rx_buf_[2]) |
                                     (static_cast<uint16_t>(ctrl_rx_buf_[3]) << 8);
                    host_state_ = HostState::WAIT_GET_CFG_HDR_STATUS;
                }
            }
            break;

        case HostState::WAIT_GET_CFG_HDR_STATUS:
            if (try_complete_ep0_out(nullptr, 0)) {
                host_state_ = HostState::SEND_GET_CFG_FULL;
            }
            break;

        case HostState::SEND_GET_CFG_FULL: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            uint8_t req[8] = {
                0x80, 0x06, 0x00, 0x02, 0x00, 0x00,
                static_cast<uint8_t>(cfg_total_len_ & 0xFFu),
                static_cast<uint8_t>(cfg_total_len_ >> 8)
            };
            ctrl_rx_buf_.clear();
            ctrl_expected_len_ = cfg_total_len_;
            send_setup_packet(req);
            host_state_ = HostState::WAIT_GET_CFG_FULL_DATA;
            break;
        }

        case HostState::WAIT_GET_CFG_FULL_DATA: {
            size_t before = ctrl_rx_buf_.size();
            if (try_complete_ep0_in(&ctrl_rx_buf_)) {
                size_t got = ctrl_rx_buf_.size() - before;
                if (ctrl_rx_buf_.size() >= ctrl_expected_len_ || got < 64u) {
                    parse_config_descriptor(ctrl_rx_buf_);
                    host_state_ = HostState::WAIT_GET_CFG_FULL_STATUS;
                }
            }
            break;
        }

        case HostState::WAIT_GET_CFG_FULL_STATUS:
            if (try_complete_ep0_out(nullptr, 0)) {
                host_state_ = HostState::SEND_SET_CFG;
            }
            break;

        case HostState::SEND_SET_CFG: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            static const uint8_t req[8] = { 0x00, 0x09, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 };
            send_setup_packet(req);
            host_state_ = HostState::WAIT_SET_CFG_STATUS;
            break;
        }

        case HostState::WAIT_SET_CFG_STATUS:
            if (try_complete_ep0_in(nullptr)) {
                host_state_ = HostState::SEND_SET_LINE_CODING;
            }
            break;

        case HostState::SEND_SET_LINE_CODING: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            // CDC SET_LINE_CODING (0x20), 7 bytes, wIndex = cdc_ctrl_iface_
            uint8_t req[8] = { 0x21, 0x20, 0x00, 0x00, cdc_ctrl_iface_, 0x00, 0x07, 0x00 };
            send_setup_packet(req);
            host_state_ = HostState::WAIT_SET_LINE_CODING_DATA;
            break;
        }

        case HostState::WAIT_SET_LINE_CODING_DATA: {
            // 115200 8N1
            static const uint8_t coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 };
            if (try_complete_ep0_out(coding, 7)) {
                host_state_ = HostState::WAIT_SET_LINE_CODING_STATUS;
            }
            break;
        }

        case HostState::WAIT_SET_LINE_CODING_STATUS:
            if (try_complete_ep0_in(nullptr)) {
                host_state_ = HostState::SEND_SET_LINE_STATE;
            }
            break;

        case HostState::SEND_SET_LINE_STATE: {
            if (sie_status_ & SIE_STAT_SETUP_REC) break;
            // CDC SET_CONTROL_LINE_STATE (0x22), wValue = 0x0003 (DTR=1 | RTS=1)
            uint8_t req[8] = { 0x21, 0x22, 0x03, 0x00, cdc_ctrl_iface_, 0x00, 0x00, 0x00 };
            send_setup_packet(req);
            host_state_ = HostState::WAIT_SET_LINE_STATE_STATUS;
            break;
        }

        case HostState::WAIT_SET_LINE_STATE_STATUS:
            if (try_complete_ep0_in(nullptr)) {
                host_state_ = HostState::READY;
            }
            break;

        case HostState::READY:
            break;
    }
}

void UsbController::service_cdc_bulk() {
    if (host_state_ != HostState::READY || !console_) return;

    // 1. CDC Bulk IN (Device -> Host console)
    if (cdc_in_ep_ >= 1u && cdc_in_ep_ < 16u) {
        uint32_t bit = 1u << (cdc_in_ep_ * 2u);
        if ((buff_status_ & bit) == 0u) {
            uint32_t ep_ctrl = dpram_get32(DPRAM_EP_CTRL_BASE + (cdc_in_ep_ - 1u) * 8u + 0u);
            if (ep_ctrl & (1u << 31)) { // ENABLE
                uint32_t buf_base = ep_ctrl & 0xFFC0u;
                bool dbl = (ep_ctrl & (1u << 30)) != 0u;
                uint32_t bc_off = DPRAM_BUF_CTRL_BASE + cdc_in_ep_ * 8u + 0u;
                uint32_t bc = dpram_get32(bc_off);
                uint16_t b0 = static_cast<uint16_t>(bc & 0xFFFFu);
                uint16_t b1 = static_cast<uint16_t>(bc >> 16);

                if (b0 & BUF_AVAIL) {
                    uint16_t len = b0 & BUF_LEN_MASK;
                    if (len > 0u && buf_base + len <= DPRAM_SIZE) {
                        console_->tx_bytes(&dpram_[buf_base], len);
                    }
                    b0 &= static_cast<uint16_t>(~(BUF_AVAIL | BUF_FULL));
                    dpram_set32(bc_off, (static_cast<uint32_t>(b1) << 16) | b0);
                    buff_cpu_should_handle_ &= ~bit; // buf0
                    buff_status_ |= bit;
                    update_irq();
                } else if (dbl && (b1 & BUF_AVAIL)) {
                    uint16_t len = b1 & BUF_LEN_MASK;
                    if (len > 0u && buf_base + 64u + len <= DPRAM_SIZE) {
                        console_->tx_bytes(&dpram_[buf_base + 64u], len);
                    }
                    b1 &= static_cast<uint16_t>(~(BUF_AVAIL | BUF_FULL));
                    dpram_set32(bc_off, (static_cast<uint32_t>(b1) << 16) | b0);
                    buff_cpu_should_handle_ |= bit; // buf1
                    buff_status_ |= bit;
                    update_irq();
                }
            }
        }
    }

    // 2. CDC Bulk OUT (Host console -> Device)
    if (cdc_out_ep_ >= 1u && cdc_out_ep_ < 16u && console_->has_rx()) {
        uint32_t bit = 1u << (cdc_out_ep_ * 2u + 1u);
        if ((buff_status_ & bit) == 0u) {
            uint32_t ep_ctrl = dpram_get32(DPRAM_EP_CTRL_BASE + (cdc_out_ep_ - 1u) * 8u + 4u);
            if (ep_ctrl & (1u << 31)) { // ENABLE
                uint32_t buf_base = ep_ctrl & 0xFFC0u;
                bool dbl = (ep_ctrl & (1u << 30)) != 0u;
                uint32_t bc_off = DPRAM_BUF_CTRL_BASE + cdc_out_ep_ * 8u + 4u;
                uint32_t bc = dpram_get32(bc_off);
                uint16_t b0 = static_cast<uint16_t>(bc & 0xFFFFu);
                uint16_t b1 = static_cast<uint16_t>(bc >> 16);

                if (b0 & BUF_AVAIL) {
                    uint16_t cap = std::min<uint16_t>(b0 & BUF_LEN_MASK, 64u);
                    if (cap == 0u) cap = 64u;
                    if (buf_base + cap <= DPRAM_SIZE) {
                        size_t got = console_->pop_rx(&dpram_[buf_base], cap);
                        if (got > 0u) {
                            b0 = static_cast<uint16_t>((b0 & ~(BUF_AVAIL | BUF_LEN_MASK)) | BUF_FULL | static_cast<uint16_t>(got));
                            dpram_set32(bc_off, (static_cast<uint32_t>(b1) << 16) | b0);
                            buff_cpu_should_handle_ &= ~bit;
                            buff_status_ |= bit;
                            update_irq();
                        }
                    }
                } else if (dbl && (b1 & BUF_AVAIL)) {
                    uint16_t cap = std::min<uint16_t>(b1 & BUF_LEN_MASK, 64u);
                    if (cap == 0u) cap = 64u;
                    if (buf_base + 64u + cap <= DPRAM_SIZE) {
                        size_t got = console_->pop_rx(&dpram_[buf_base + 64u], cap);
                        if (got > 0u) {
                            b1 = static_cast<uint16_t>((b1 & ~(BUF_AVAIL | BUF_LEN_MASK)) | BUF_FULL | static_cast<uint16_t>(got));
                            dpram_set32(bc_off, (static_cast<uint32_t>(b1) << 16) | b0);
                            buff_cpu_should_handle_ |= bit;
                            buff_status_ |= bit;
                            update_irq();
                        }
                    }
                }
            }
        }
    }
}

void UsbController::tick(uint64_t now_us) {
    if ((main_ctrl_ & 1u) == 0u) return;

    // 1 ms USB SOF frame counter (keeps RP2040 E15 errata / SOF timer synced)
    if (host_state_ != HostState::DETACHED && (now_us - last_sof_us_ >= 1000u)) {
        last_sof_us_ = now_us;
        sof_rd_ = (sof_rd_ + 1u) & 0x7FFu;
        intr_sof_ = 1u;
        update_irq();
    }

    service_host_enum(now_us);
    service_cdc_bulk();
}

} // namespace rp2040
