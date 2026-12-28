#include "rp2040_loader.h"
#include "rp2040_bus.h"
#include <algorithm>
#include <cstring>
#include <fstream>
#include <vector>

namespace rp2040 {

namespace {

inline uint16_t rd16(const uint8_t *p) {
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}
inline uint32_t rd32(const uint8_t *p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

void write_to_bus_region(Bus &bus, uint32_t addr, const uint8_t *data, uint32_t len) {
    if (addr >= Bus::FLASH_BASE && addr < Bus::FLASH_BASE + Bus::FLASH_SIZE) {
        uint32_t off = addr - Bus::FLASH_BASE;
        uint32_t avail = Bus::FLASH_SIZE - off;
        uint32_t n = std::min(len, avail);
        std::memcpy(bus.flash_data() + off, data, n);
    } else if (addr >= Bus::SRAM_BASE && addr < Bus::SRAM_BASE + Bus::SRAM_SIZE) {
        uint32_t off = addr - Bus::SRAM_BASE;
        uint32_t avail = Bus::SRAM_SIZE - off;
        uint32_t n = std::min(len, avail);
        std::memcpy(bus.sram_data() + off, data, n);
    }
}

bool load_elf32(const std::vector<uint8_t> &buf, Bus &bus, LoadedImageInfo *info, std::string *err) {
    if (buf.size() < 52u || buf[0] != 0x7Fu || buf[1] != 'E' || buf[2] != 'L' || buf[3] != 'F') {
        if (err) *err = "Invalid ELF header";
        return false;
    }
    if (buf[4] != 1u || buf[5] != 1u) {
        if (err) *err = "Expected ELF32 little-endian";
        return false;
    }
    uint32_t phoff = rd32(&buf[28]);
    uint16_t phentsize = rd16(&buf[42]);
    uint16_t phnum = rd16(&buf[44]);

    uint32_t min_addr = 0xFFFFFFFFu;
    uint32_t max_addr = 0u;
    uint32_t total = 0u;
    bool has_flash = false;

    for (uint16_t i = 0; i < phnum; i++) {
        size_t off = static_cast<size_t>(phoff) + static_cast<size_t>(i) * phentsize;
        if (off + 32u > buf.size()) break;
        uint32_t p_type   = rd32(&buf[off + 0]);
        uint32_t p_offset = rd32(&buf[off + 4]);
        uint32_t p_vaddr  = rd32(&buf[off + 8]);
        uint32_t p_paddr  = rd32(&buf[off + 12]);
        uint32_t p_filesz = rd32(&buf[off + 16]);
        if (p_type != 1u || p_filesz == 0u) continue; // PT_LOAD only

        uint32_t load_addr = p_paddr ? p_paddr : p_vaddr;
        if (static_cast<size_t>(p_offset) + p_filesz > buf.size()) {
            if (err) *err = "ELF segment exceeds file size";
            return false;
        }
        write_to_bus_region(bus, load_addr, &buf[p_offset], p_filesz);
        if (load_addr >= Bus::FLASH_BASE && load_addr < Bus::FLASH_BASE + Bus::FLASH_SIZE) {
            has_flash = true;
        }
        if (load_addr < min_addr) min_addr = load_addr;
        if (load_addr + p_filesz > max_addr) max_addr = load_addr + p_filesz;
        total += p_filesz;
    }

    if (total == 0u) {
        if (err) *err = "ELF contained no loadable segments";
        return false;
    }
    if (info) {
        info->format = "ELF";
        info->min_addr = min_addr;
        info->max_addr = max_addr;
        info->bytes_loaded = total;
        info->entry_vtor = has_flash ? 0x10000100u : 0x20000000u;
    }
    return true;
}

bool load_uf2(const std::vector<uint8_t> &buf, Bus &bus, LoadedImageInfo *info, std::string *err) {
    if (buf.size() < 512u || (buf.size() % 512u) != 0u) {
        if (err) *err = "UF2 file size must be a non-zero multiple of 512 bytes";
        return false;
    }
    constexpr uint32_t UF2_MAGIC0 = 0x0A324655u;
    constexpr uint32_t UF2_MAGIC1 = 0x9E5D5157u;
    constexpr uint32_t UF2_MAGIC2 = 0x0AB16F30u;

    uint32_t min_addr = 0xFFFFFFFFu;
    uint32_t max_addr = 0u;
    uint32_t total = 0u;
    bool has_flash = false;

    for (size_t off = 0; off < buf.size(); off += 512u) {
        const uint8_t *blk = &buf[off];
        if (rd32(blk + 0) != UF2_MAGIC0 || rd32(blk + 4) != UF2_MAGIC1 || rd32(blk + 508) != UF2_MAGIC2) {
            if (err) *err = "Corrupt UF2 block magic";
            return false;
        }
        uint32_t flags = rd32(blk + 8);
        if (flags & 0x00000001u) continue; // NOT_MAIN_FLASH
        uint32_t target_addr = rd32(blk + 12);
        uint32_t payload_sz  = rd32(blk + 16);
        if (payload_sz > 476u) {
            if (err) *err = "UF2 payload exceeds 476 bytes";
            return false;
        }
        write_to_bus_region(bus, target_addr, blk + 32, payload_sz);
        if (target_addr >= Bus::FLASH_BASE && target_addr < Bus::FLASH_BASE + Bus::FLASH_SIZE) {
            has_flash = true;
        }
        if (target_addr < min_addr) min_addr = target_addr;
        if (target_addr + payload_sz > max_addr) max_addr = target_addr + payload_sz;
        total += payload_sz;
    }

    if (total == 0u) {
        if (err) *err = "UF2 contained no loadable blocks";
        return false;
    }
    if (info) {
        info->format = "UF2";
        info->min_addr = min_addr;
        info->max_addr = max_addr;
        info->bytes_loaded = total;
        info->entry_vtor = has_flash ? 0x10000100u : 0x20000000u;
    }
    return true;
}

} // namespace

bool load_firmware_file(const std::string &path, Bus &bus, LoadedImageInfo *info, std::string *err) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        if (err) *err = "Cannot open firmware file: " + path;
        return false;
    }
    std::streamsize sz = f.tellg();
    if (sz <= 0) {
        if (err) *err = "Firmware file is empty: " + path;
        return false;
    }
    f.seekg(0, std::ios::beg);
    std::vector<uint8_t> buf(static_cast<size_t>(sz));
    if (!f.read(reinterpret_cast<char *>(buf.data()), sz)) {
        if (err) *err = "Failed reading firmware file: " + path;
        return false;
    }

    if (buf.size() >= 4u && buf[0] == 0x7Fu && buf[1] == 'E' && buf[2] == 'L' && buf[3] == 'F') {
        return load_elf32(buf, bus, info, err);
    }
    if (buf.size() >= 512u && rd32(buf.data()) == 0x0A324655u) {
        return load_uf2(buf, bus, info, err);
    }
    if (err) *err = "Unsupported firmware format (expected RP2040 .elf or .uf2): " + path;
    return false;
}

bool load_flash_xip_payload(const std::string &path, uint32_t flash_addr, uint32_t max_size,
                            Bus &bus, std::string *err) {
    if (flash_addr < Bus::FLASH_BASE || flash_addr >= Bus::FLASH_BASE + Bus::FLASH_SIZE) {
        if (err) *err = "Flash address out of RP2040 XIP range";
        return false;
    }
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        if (err) *err = "Cannot open XIP payload file: " + path;
        return false;
    }
    std::streamsize sz = f.tellg();
    if (sz <= 0) return true;
    f.seekg(0, std::ios::beg);
    uint32_t off = flash_addr - Bus::FLASH_BASE;
    uint32_t to_read = static_cast<uint32_t>(std::min<uint64_t>(
        static_cast<uint64_t>(sz), std::min<uint64_t>(max_size, Bus::FLASH_SIZE - off)));
    if (!f.read(reinterpret_cast<char *>(bus.flash_data() + off), to_read)) {
        if (err) *err = "Failed reading XIP payload file: " + path;
        return false;
    }
    return true;
}

} // namespace rp2040
