#pragma once

#include <cstdint>

namespace rp2040 {

// Virtual HW-111 DS1307 I2C Real-Time Clock (address 0x68 on I2C1 GP26/GP27).
// Supplies live host wall-clock time in BCD so myTI990's DS1307 probe succeeds.
class VirtualDs1307 {
public:
    static constexpr uint8_t I2C_ADDR = 0x68u;

    VirtualDs1307() = default;

    void set_enabled(bool en) { enabled_ = en; }
    bool enabled() const { return enabled_; }

    void start_transaction();
    bool write_byte(uint8_t b);
    uint8_t read_byte();

private:
    bool    enabled_ = true;
    bool    got_reg_addr_ = false;
    uint8_t reg_ptr_ = 0;
    uint8_t nvram_[64] = {};

    void snapshot_host_time();
    static uint8_t bin_to_bcd(uint8_t v);
};

} // namespace rp2040
