#include "rp2040_ds1307.h"
#include <ctime>

namespace rp2040 {

uint8_t VirtualDs1307::bin_to_bcd(uint8_t v) {
    return static_cast<uint8_t>(((v / 10u) << 4) | (v % 10u));
}

void VirtualDs1307::snapshot_host_time() {
    std::time_t now = std::time(nullptr);
    std::tm tm_now{};
    localtime_r(&now, &tm_now);

    nvram_[0] = static_cast<uint8_t>(bin_to_bcd(static_cast<uint8_t>(tm_now.tm_sec % 60)) & 0x7Fu); // CH=0
    nvram_[1] = bin_to_bcd(static_cast<uint8_t>(tm_now.tm_min % 60));
    nvram_[2] = bin_to_bcd(static_cast<uint8_t>(tm_now.tm_hour % 24)); // 24-hour mode
    nvram_[3] = bin_to_bcd(static_cast<uint8_t>((tm_now.tm_wday % 7) + 1));
    nvram_[4] = bin_to_bcd(static_cast<uint8_t>(tm_now.tm_mday));
    nvram_[5] = bin_to_bcd(static_cast<uint8_t>(tm_now.tm_mon + 1));
    int year = (tm_now.tm_year + 1900) - 2000;
    if (year < 0) year = 0;
    nvram_[6] = bin_to_bcd(static_cast<uint8_t>(year % 100));
}

void VirtualDs1307::start_transaction() {
    got_reg_addr_ = false;
}

bool VirtualDs1307::write_byte(uint8_t b) {
    if (!enabled_) return false;
    if (!got_reg_addr_) {
        reg_ptr_ = b & 0x3Fu;
        got_reg_addr_ = true;
    } else {
        nvram_[reg_ptr_ & 0x3Fu] = b;
        reg_ptr_ = static_cast<uint8_t>((reg_ptr_ + 1u) & 0x3Fu);
    }
    return true;
}

uint8_t VirtualDs1307::read_byte() {
    if (!enabled_) return 0xFFu;
    if (reg_ptr_ == 0u) {
        snapshot_host_time();
    }
    uint8_t val = nvram_[reg_ptr_ & 0x3Fu];
    reg_ptr_ = static_cast<uint8_t>((reg_ptr_ + 1u) & 0x3Fu);
    return val;
}

} // namespace rp2040
