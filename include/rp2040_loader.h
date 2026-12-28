#pragma once

#include <cstdint>
#include <string>

namespace rp2040 {

class Bus;

struct LoadedImageInfo {
    std::string format;        // "ELF" or "UF2"
    uint32_t    min_addr = 0;
    uint32_t    max_addr = 0;
    uint32_t    bytes_loaded = 0;
    uint32_t    entry_vtor = 0x10000100u;
};

// Loads an RP2040 .elf (ELF32 little-endian ARM) or .uf2 binary into Bus Flash/SRAM.
bool load_firmware_file(const std::string &path, Bus &bus, LoadedImageInfo *info = nullptr,
                        std::string *err = nullptr);

// Optionally loads a raw DS10 disk image into QSPI Flash XIP window (0x10100000, up to 15 MB).
bool load_flash_xip_payload(const std::string &path, uint32_t flash_addr, uint32_t max_size,
                            Bus &bus, std::string *err = nullptr);

} // namespace rp2040
