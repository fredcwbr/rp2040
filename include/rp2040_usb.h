#pragma once

#include <cstdint>
#include <deque>
#include <vector>

namespace rp2040 {

class CortexM0Plus;
class ConsoleBridge;

// RP2040 USB Device Controller (0x50100000 DPRAM + 0x50110000 REGS)
// coupled with an integrated Virtual USB Host that enumerates TinyUSB CDC-ACM
// and bridges CDC Bulk IN/OUT traffic to the host console/PTY.
class UsbController {
public:
    static constexpr uint32_t DPRAM_BASE = 0x50100000u;
    static constexpr uint32_t DPRAM_SIZE = 4096u;
    static constexpr uint32_t REGS_BASE  = 0x50110000u;

    UsbController();

    void attach(CortexM0Plus *cpu, ConsoleBridge *console);
    void reset();

    uint8_t  dpram_read8(uint32_t offset);
    uint16_t dpram_read16(uint32_t offset);
    uint32_t dpram_read32(uint32_t offset);
    void dpram_write8(uint32_t offset, uint8_t val);
    void dpram_write16(uint32_t offset, uint16_t val);
    void dpram_write32(uint32_t offset, uint32_t val);

    uint32_t reg_read32(uint32_t addr);
    void reg_write32(uint32_t addr, uint32_t val);

    // Periodic service (ticks SOF every 1 ms, advances host enumeration & Bulk CDC I/O)
    void tick(uint64_t now_us);

    bool enumerated() const { return host_state_ == HostState::READY; }
    uint8_t cdc_in_ep() const { return cdc_in_ep_; }
    uint8_t cdc_out_ep() const { return cdc_out_ep_; }

private:
    enum class HostState {
        DETACHED,
        SEND_BUS_RESET,
        WAIT_RESET_CLEAR,
        SEND_GET_DEV_DESC,
        WAIT_GET_DEV_DESC_DATA,
        WAIT_GET_DEV_DESC_STATUS,
        SEND_SET_ADDR,
        WAIT_SET_ADDR_STATUS,
        SEND_GET_CFG_HDR,
        WAIT_GET_CFG_HDR_DATA,
        WAIT_GET_CFG_HDR_STATUS,
        SEND_GET_CFG_FULL,
        WAIT_GET_CFG_FULL_DATA,
        WAIT_GET_CFG_FULL_STATUS,
        SEND_SET_CFG,
        WAIT_SET_CFG_STATUS,
        SEND_SET_LINE_CODING,
        WAIT_SET_LINE_CODING_DATA,
        WAIT_SET_LINE_CODING_STATUS,
        SEND_SET_LINE_STATE,
        WAIT_SET_LINE_STATE_STATUS,
        READY
    };

    CortexM0Plus  *cpu_     = nullptr;
    ConsoleBridge *console_ = nullptr;

    uint8_t  dpram_[DPRAM_SIZE] = {};
    uint32_t regs_[64] = {}; // 0x00 .. 0xFC

    // Register mirrors (USBCTRL_REGS offsets)
    uint32_t addr_endp_ = 0;
    uint32_t main_ctrl_ = 0;
    uint32_t sof_rd_ = 0;
    uint32_t sie_ctrl_ = 0;
    uint32_t sie_status_ = 0;
    uint32_t buff_status_ = 0;
    uint32_t buff_cpu_should_handle_ = 0;
    uint32_t ep_abort_ = 0;
    uint32_t ep_abort_done_ = 0;
    uint32_t ep_stall_arm_ = 0;
    uint32_t ep_status_stall_nak_ = 0;
    uint32_t usb_muxing_ = 0;
    uint32_t usb_pwr_ = 0;
    uint32_t inte_ = 0;
    uint32_t intf_ = 0;
    uint32_t intr_sof_ = 0;

    // Virtual USB Host state machine
    HostState host_state_ = HostState::DETACHED;
    uint64_t  last_sof_us_ = 0;
    uint64_t  state_wait_until_us_ = 0;
    uint16_t  cfg_total_len_ = 0;
    std::vector<uint8_t> ctrl_rx_buf_;
    uint16_t  ctrl_expected_len_ = 0;
    uint8_t   cdc_ctrl_iface_ = 0;
    uint8_t   cdc_in_ep_ = 2;   // discovered from config descriptor (fallback EP2)
    uint8_t   cdc_out_ep_ = 2;  // discovered from config descriptor (fallback EP2)

    void update_irq();
    uint32_t compute_intr() const;
    uint32_t dpram_get32(uint32_t off) const;
    void dpram_set32(uint32_t off, uint32_t v);

    void send_setup_packet(const uint8_t pkt[8]);
    bool try_complete_ep0_in(std::vector<uint8_t> *out_data);
    bool try_complete_ep0_out(const uint8_t *data, uint16_t len);
    void parse_config_descriptor(const std::vector<uint8_t> &desc);

    void service_host_enum(uint64_t now_us);
    void service_cdc_bulk();
};

} // namespace rp2040
