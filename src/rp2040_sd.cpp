#include "rp2040_sd.h"
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace rp2040 {

VirtualSdCard::VirtualSdCard() = default;

VirtualSdCard::~VirtualSdCard() {
    detach();
}

bool VirtualSdCard::attach_image(const std::string &path, bool read_only) {
    detach();
    int flags = read_only ? O_RDONLY : O_RDWR;
    fd_ = ::open(path.c_str(), flags);
    if (fd_ < 0) {
        return false;
    }
    struct stat st{};
    if (::fstat(fd_, &st) != 0 || st.st_size < 512) {
        ::close(fd_);
        fd_ = -1;
        return false;
    }
    read_only_ = read_only;
    size_bytes_ = static_cast<uint64_t>(st.st_size);
    sdhc_ = (size_bytes_ >= (16ULL * 1024ULL * 1024ULL)); // SDHC block addressing
    in_idle_ = true;
    app_cmd_ = false;
    state_ = State::IDLE;
    cmd_pos_ = 0;
    resp_buf_.clear();
    resp_pos_ = 0;
    multi_read_ = false;
    multi_write_ = false;
    read_blocks_ = 0;
    write_blocks_ = 0;
    return true;
}

void VirtualSdCard::detach() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
    size_bytes_ = 0;
}

uint16_t VirtualSdCard::crc16_ccitt(const uint8_t *data, size_t len) {
    uint16_t crc = 0x0000u;
    for (size_t i = 0; i < len; i++) {
        crc ^= static_cast<uint16_t>(data[i]) << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000u) crc = static_cast<uint16_t>((crc << 1) ^ 0x1021u);
            else               crc = static_cast<uint16_t>(crc << 1);
        }
    }
    return crc;
}

void VirtualSdCard::on_cs_change(bool selected) {
    cs_selected_ = selected;
    if (!selected) {
        if (state_ != State::IDLE) {
            state_ = State::IDLE;
            cmd_pos_ = 0;
            resp_buf_.clear();
            resp_pos_ = 0;
            multi_read_ = false;
            multi_write_ = false;
        }
    }
}

bool VirtualSdCard::host_read_block(uint32_t lba, uint8_t out[512]) {
    if (fd_ < 0) return false;
    uint64_t off = static_cast<uint64_t>(lba) * 512ULL;
    if (off + 512ULL > size_bytes_) {
        std::memset(out, 0, 512);
        return false;
    }
    std::memset(out, 0, 512);
    ssize_t n = ::pread(fd_, out, 512, static_cast<off_t>(off));
    if (n < 0) return false;
    read_blocks_++;
    return true;
}

bool VirtualSdCard::host_write_block(uint32_t lba, const uint8_t in[512]) {
    if (fd_ < 0 || read_only_) return false;
    uint64_t off = static_cast<uint64_t>(lba) * 512ULL;
    if (off + 512ULL > size_bytes_) return false;
    ssize_t n = ::pwrite(fd_, in, 512, static_cast<off_t>(off));
    if (n != 512) return false;
    write_blocks_++;
    return true;
}

void VirtualSdCard::queue_read_block(uint32_t lba) {
    uint8_t blk[512];
    if (!host_read_block(lba, blk)) {
        resp_buf_.push_back(0x01u); // data error token
        return;
    }
    resp_buf_.push_back(0xFFu); // 1-byte N_AC gap
    resp_buf_.push_back(0xFEu); // Start Block Token
    resp_buf_.insert(resp_buf_.end(), blk, blk + 512);
    uint16_t crc = crc16_ccitt(blk, 512);
    resp_buf_.push_back(static_cast<uint8_t>(crc >> 8));
    resp_buf_.push_back(static_cast<uint8_t>(crc & 0xFFu));
}

void VirtualSdCard::process_command() {
    uint8_t cmd = cmd_buf_[0] & 0x3Fu;
    uint32_t arg = (static_cast<uint32_t>(cmd_buf_[1]) << 24) |
                   (static_cast<uint32_t>(cmd_buf_[2]) << 16) |
                   (static_cast<uint32_t>(cmd_buf_[3]) << 8)  |
                   static_cast<uint32_t>(cmd_buf_[4]);

    resp_buf_.clear();
    resp_pos_ = 0;

    bool is_app = app_cmd_;
    app_cmd_ = false;
    uint8_t r1_idle = in_idle_ ? 0x01u : 0x00u;

    if (is_app && cmd == 41u) { // ACMD41: SD_SEND_OP_COND
        in_idle_ = false;
        resp_buf_.push_back(0x00u);
        state_ = State::SEND_RESP;
        return;
    }

    switch (cmd) {
        case 0u: // CMD0: GO_IDLE_STATE
            in_idle_ = true;
            multi_read_ = false;
            multi_write_ = false;
            resp_buf_.push_back(0x01u);
            state_ = State::SEND_RESP;
            break;

        case 8u: // CMD8: SEND_IF_COND (SD v2.0+)
            resp_buf_.push_back(r1_idle);
            resp_buf_.push_back(0x00u);
            resp_buf_.push_back(0x00u);
            resp_buf_.push_back(static_cast<uint8_t>((arg >> 8) & 0x0Fu));
            resp_buf_.push_back(static_cast<uint8_t>(arg & 0xFFu));
            state_ = State::SEND_RESP;
            break;

        case 9u: { // CMD9: SEND_CSD (CSD v2.0)
            uint32_t c_size = static_cast<uint32_t>((size_bytes_ / (512ULL * 1024ULL)) - 1ULL);
            uint8_t csd[16] = {};
            csd[0] = 0x40u; // CSD_STRUCTURE = 1 (v2.0)
            csd[1] = 0x0Eu;
            csd[2] = 0x00u;
            csd[3] = 0x32u;
            csd[4] = 0x5Bu;
            csd[5] = 0x59u;
            csd[6] = 0x00u;
            csd[7] = static_cast<uint8_t>((c_size >> 16) & 0x3Fu);
            csd[8] = static_cast<uint8_t>((c_size >> 8) & 0xFFu);
            csd[9] = static_cast<uint8_t>(c_size & 0xFFu);
            csd[10] = 0x7Fu;
            csd[11] = 0x80u;
            csd[12] = 0x0Au;
            csd[13] = 0x40u;
            csd[14] = 0x00u;
            csd[15] = 0x01u;
            resp_buf_.push_back(r1_idle);
            resp_buf_.push_back(0xFEu);
            resp_buf_.insert(resp_buf_.end(), csd, csd + 16);
            uint16_t crc = crc16_ccitt(csd, 16);
            resp_buf_.push_back(static_cast<uint8_t>(crc >> 8));
            resp_buf_.push_back(static_cast<uint8_t>(crc & 0xFFu));
            state_ = State::SEND_RESP;
            break;
        }

        case 10u: { // CMD10: SEND_CID
            uint8_t cid[16] = {
                0x03, 'R', 'P', 'S', 'D', '2', 'G', 'B',
                0x10, 0x99, 0x00, 0x20, 0x40, 0x01, 0xA6, 0x01
            };
            resp_buf_.push_back(r1_idle);
            resp_buf_.push_back(0xFEu);
            resp_buf_.insert(resp_buf_.end(), cid, cid + 16);
            uint16_t crc = crc16_ccitt(cid, 16);
            resp_buf_.push_back(static_cast<uint8_t>(crc >> 8));
            resp_buf_.push_back(static_cast<uint8_t>(crc & 0xFFu));
            state_ = State::SEND_RESP;
            break;
        }

        case 12u: // CMD12: STOP_TRANSMISSION
            multi_read_ = false;
            resp_buf_.push_back(0xFFu); // stuff byte
            resp_buf_.push_back(0x00u);
            state_ = State::SEND_RESP;
            break;

        case 13u: // CMD13: SEND_STATUS
            resp_buf_.push_back(r1_idle);
            resp_buf_.push_back(0x00u);
            state_ = State::SEND_RESP;
            break;

        case 16u: // CMD16: SET_BLOCKLEN
            resp_buf_.push_back(r1_idle);
            state_ = State::SEND_RESP;
            break;

        case 17u: { // CMD17: READ_SINGLE_BLOCK
            uint32_t lba = sdhc_ ? arg : (arg / 512u);
            resp_buf_.push_back(0x00u);
            queue_read_block(lba);
            state_ = State::SEND_RESP;
            break;
        }

        case 18u: { // CMD18: READ_MULTIPLE_BLOCK
            active_block_ = sdhc_ ? arg : (arg / 512u);
            multi_read_ = true;
            resp_buf_.push_back(0x00u);
            queue_read_block(active_block_++);
            state_ = State::SEND_RESP;
            break;
        }

        case 24u: // CMD24: WRITE_BLOCK
            active_block_ = sdhc_ ? arg : (arg / 512u);
            multi_write_ = false;
            resp_buf_.push_back(0x00u);
            state_ = State::SEND_RESP;
            break;

        case 25u: // CMD25: WRITE_MULTIPLE_BLOCK
            active_block_ = sdhc_ ? arg : (arg / 512u);
            multi_write_ = true;
            resp_buf_.push_back(0x00u);
            state_ = State::SEND_RESP;
            break;

        case 55u: // CMD55: APP_CMD
            app_cmd_ = true;
            resp_buf_.push_back(r1_idle);
            state_ = State::SEND_RESP;
            break;

        case 58u: // CMD58: READ_OCR
            resp_buf_.push_back(r1_idle);
            resp_buf_.push_back(sdhc_ ? 0xC0u : 0x80u); // Power-up complete + CCS=1 for SDHC
            resp_buf_.push_back(0xFFu);
            resp_buf_.push_back(0x80u);
            resp_buf_.push_back(0x00u);
            state_ = State::SEND_RESP;
            break;

        default:
            resp_buf_.push_back(static_cast<uint8_t>(r1_idle | 0x04u)); // Illegal command
            state_ = State::SEND_RESP;
            break;
    }
}

uint8_t VirtualSdCard::transfer_byte(uint8_t tx) {
    if (fd_ < 0 || !cs_selected_) {
        return 0xFFu;
    }

    switch (state_) {
        case State::IDLE:
            if ((tx & 0xC0u) == 0x40u) {
                cmd_buf_[0] = tx;
                cmd_pos_ = 1;
                state_ = State::CMD_ARGS;
            }
            return 0xFFu;

        case State::CMD_ARGS:
            cmd_buf_[cmd_pos_++] = tx;
            if (cmd_pos_ == 6u) {
                cmd_pos_ = 0;
                process_command();
            }
            return 0xFFu;

        case State::SEND_RESP: {
            uint8_t out = 0xFFu;
            if (resp_pos_ < resp_buf_.size()) {
                out = resp_buf_[resp_pos_++];
            }
            if (resp_pos_ >= resp_buf_.size()) {
                uint8_t last_cmd = cmd_buf_[0] & 0x3Fu;
                resp_buf_.clear();
                resp_pos_ = 0;
                if (last_cmd == 24u || last_cmd == 25u) {
                    state_ = State::WRITE_WAIT_TOKEN;
                } else if (multi_read_) {
                    state_ = State::MULTI_READ_NEXT;
                } else {
                    state_ = State::IDLE;
                }
            }
            return out;
        }

        case State::MULTI_READ_NEXT:
            if ((tx & 0xC0u) == 0x40u) {
                cmd_buf_[0] = tx;
                cmd_pos_ = 1;
                state_ = State::CMD_ARGS;
                return 0xFFu;
            }
            resp_buf_.clear();
            resp_pos_ = 0;
            queue_read_block(active_block_++);
            state_ = State::SEND_RESP;
            return resp_buf_[resp_pos_++];

        case State::WRITE_WAIT_TOKEN:
            if (!multi_write_ && tx == 0xFEu) {
                blk_pos_ = 0;
                state_ = State::WRITE_DATA;
            } else if (multi_write_ && tx == 0xFCu) {
                blk_pos_ = 0;
                state_ = State::WRITE_DATA;
            } else if (multi_write_ && tx == 0xFDu) {
                multi_write_ = false;
                state_ = State::IDLE;
            }
            return 0xFFu;

        case State::WRITE_DATA:
            blk_buf_[blk_pos_++] = tx;
            if (blk_pos_ == 512u) {
                state_ = State::WRITE_CRC1;
            }
            return 0xFFu;

        case State::WRITE_CRC1:
            state_ = State::WRITE_CRC2;
            return 0xFFu;

        case State::WRITE_CRC2: {
            bool ok = host_write_block(active_block_, blk_buf_);
            resp_buf_.clear();
            resp_buf_.push_back(ok ? 0x05u : 0x0Du); // Data accepted (0x05) on next SPI clock
            resp_pos_ = 0;
            state_ = State::WRITE_RESP;
            return 0xFFu;
        }

        case State::WRITE_RESP: {
            uint8_t out = resp_buf_.empty() ? 0x05u : resp_buf_[0];
            resp_buf_.clear();
            if (multi_write_) {
                active_block_++;
                state_ = State::WRITE_WAIT_TOKEN;
            } else {
                state_ = State::IDLE;
            }
            return out;
        }
    }
    return 0xFFu;
}

} // namespace rp2040
