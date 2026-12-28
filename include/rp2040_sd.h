#pragma once

#include <cstdint>
#include <cstddef>
#include <string>
#include <vector>

namespace rp2040 {

// Virtual SDHC/SDXC MicroSD card over RP2040 hardware SPI0.
// Supports 2 GB (or arbitrary size) sparse image files on disk,
// CMD0/CMD8/CMD9/CMD10/CMD12/CMD13/CMD16/CMD17/CMD18/CMD24/CMD25/CMD55/CMD58/ACMD41,
// and computes exact CRC-16-CCITT (poly 0x1021, init 0x0000) required by ti990_sd.c.
class VirtualSdCard {
public:
    VirtualSdCard();
    ~VirtualSdCard();

    bool attach_image(const std::string &path, bool read_only = false);
    void detach();
    bool attached() const { return fd_ >= 0; }
    uint64_t size_bytes() const { return size_bytes_; }
    uint32_t block_count() const { return static_cast<uint32_t>(size_bytes_ / 512u); }

    void set_cs_pin(uint32_t pin) { cs_pin_ = pin; }
    uint32_t cs_pin() const { return cs_pin_; }

    // Called when SIO GPIO output changes
    void on_cs_change(bool selected);

    // Exchange one SPI byte (MOSI -> MISO)
    uint8_t transfer_byte(uint8_t tx);

    // CRC-16-CCITT (also exposed for unit tests)
    static uint16_t crc16_ccitt(const uint8_t *data, size_t len);

    // Stats
    uint64_t read_blocks() const { return read_blocks_; }
    uint64_t write_blocks() const { return write_blocks_; }

private:
    enum class State {
        IDLE,
        CMD_ARGS,
        SEND_RESP,
        WRITE_WAIT_TOKEN,
        WRITE_DATA,
        WRITE_CRC1,
        WRITE_CRC2,
        WRITE_RESP,
        MULTI_READ_NEXT
    };

    int      fd_ = -1;
    bool     read_only_ = false;
    uint64_t size_bytes_ = 0;
    uint32_t cs_pin_ = 17; // GP17 default in myTI990 (TI990_SD_PIN_CS)
    bool     cs_selected_ = false;
    bool     in_idle_ = true;
    bool     app_cmd_ = false;
    bool     sdhc_ = true;

    State    state_ = State::IDLE;
    uint8_t  cmd_buf_[6] = {};
    uint32_t cmd_pos_ = 0;

    std::vector<uint8_t> resp_buf_;
    size_t   resp_pos_ = 0;

    bool     multi_write_ = false;
    bool     multi_read_ = false;
    uint32_t active_block_ = 0;
    uint8_t  blk_buf_[512] = {};
    uint32_t blk_pos_ = 0;

    uint64_t read_blocks_ = 0;
    uint64_t write_blocks_ = 0;

    void process_command();
    void queue_read_block(uint32_t lba);
    bool host_read_block(uint32_t lba, uint8_t out[512]);
    bool host_write_block(uint32_t lba, const uint8_t in[512]);
};

} // namespace rp2040
