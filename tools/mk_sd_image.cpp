// mk_sd_image — Sparse 2 GB Virtual SD Card Builder for RP2040 / myTI990
//
// Supports:
//   --fs exfat : Native userspace spec-compliant MBR (type 0x07) + exFAT builder.
//                Guarantees contiguous (no_fat_chain) allocation for RAM1M.BIN / RAM512K.BIN
//                and DS10_0.DSK..DS10_7.DSK — mounted directly by myTI990's ti990_exfat.c!
//   --fs vfat  : Sparse 2 GB MBR (type 0x0C) + VFAT (FAT32) image using mkfs.vfat + mcopy
//                populated with the same .dsk and page files.

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <sys/stat.h>
#include <unistd.h>
#include <vector>

namespace {

struct FileSpec {
    std::string target_name;
    std::string source_path; // empty if zero-filled / synthetic
    uint64_t    synth_size = 0;
    bool        is_blank_ds10 = false;
};

inline void wr16le(uint8_t *p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>(v >> 8);
}
inline void wr32le(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v & 0xFFu);
    p[1] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[3] = static_cast<uint8_t>(v >> 24);
}
inline void wr64le(uint8_t *p, uint64_t v) {
    wr32le(p, static_cast<uint32_t>(v & 0xFFFFFFFFu));
    wr32le(p + 4, static_cast<uint32_t>(v >> 32));
}
inline void wr32be(uint8_t *p, uint32_t v) {
    p[0] = static_cast<uint8_t>(v >> 24);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFFu);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFFu);
    p[3] = static_cast<uint8_t>(v & 0xFFu);
}

bool pwrite_all(int fd, uint64_t offset, const void *buf, size_t len) {
    const uint8_t *p = static_cast<const uint8_t *>(buf);
    size_t done = 0;
    while (done < len) {
        ssize_t w = ::pwrite(fd, p + done, len - done, static_cast<off_t>(offset + done));
        if (w <= 0) return false;
        done += static_cast<size_t>(w);
    }
    return true;
}

uint32_t exfat_boot_checksum(const uint8_t *sectors11, size_t len) {
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        if (i == 106 || i == 107 || i == 112) continue;
        sum = ((sum & 1u) ? 0x80000000u : 0u) + (sum >> 1) + sectors11[i];
    }
    return sum;
}

uint16_t exfat_name_hash(const std::string &name) {
    uint16_t hash = 0;
    for (unsigned char ch : name) {
        uint16_t u = static_cast<uint16_t>(std::toupper(ch));
        uint8_t b0 = static_cast<uint8_t>(u & 0xFFu);
        uint8_t b1 = static_cast<uint8_t>(u >> 8);
        hash = static_cast<uint16_t>(((hash & 1u) ? 0x8000u : 0u) + (hash >> 1) + b0);
        hash = static_cast<uint16_t>(((hash & 1u) ? 0x8000u : 0u) + (hash >> 1) + b1);
    }
    return hash;
}

uint16_t exfat_entry_set_checksum(const uint8_t *entries, size_t num_entries) {
    uint16_t sum = 0;
    size_t total_bytes = num_entries * 32u;
    for (size_t i = 0; i < total_bytes; i++) {
        if (i == 2 || i == 3) continue; // skip SetChecksum field itself
        sum = static_cast<uint16_t>(((sum & 1u) ? 0x8000u : 0u) + (sum >> 1) + entries[i]);
    }
    return sum;
}

uint32_t exfat_table_checksum(const uint8_t *data, size_t len) {
    uint32_t sum = 0;
    for (size_t i = 0; i < len; i++) {
        sum = ((sum & 1u) ? 0x80000000u : 0u) + (sum >> 1) + data[i];
    }
    return sum;
}

uint64_t get_file_size(const std::string &path) {
    struct stat st{};
    if (::stat(path.c_str(), &st) != 0) return 0;
    return static_cast<uint64_t>(st.st_size);
}

bool build_exfat_image(const std::string &out_path, uint64_t size_bytes,
                       const std::vector<FileSpec> &files) {
    int fd = ::open(out_path.c_str(), O_CREAT | O_RDWR | O_TRUNC, 0644);
    if (fd < 0) {
        std::perror("open output image");
        return false;
    }
    if (::ftruncate(fd, static_cast<off_t>(size_bytes)) != 0) {
        std::perror("ftruncate");
        ::close(fd);
        return false;
    }

    const uint32_t total_sectors = static_cast<uint32_t>(size_bytes / 512ULL);
    const uint32_t part_lba = 2048u;
    const uint32_t part_sectors = total_sectors - part_lba;
    const uint8_t  bps_shift = 9u;  // 512 B
    const uint8_t  spc_shift = 6u;  // 64 sectors = 32 KiB per cluster
    const uint32_t spc = 1u << spc_shift;
    const uint32_t cluster_bytes = 512u * spc;
    const uint32_t fat_offset = 24u;
    const uint32_t fat_length = 1024u; // 131,072 FAT entries (up to 4 GiB)
    const uint32_t heap_offset = fat_offset + fat_length; // 1048
    const uint32_t cluster_count = (part_sectors - heap_offset) / spc;
    const uint32_t heap_lba = part_lba + heap_offset;

    auto cluster_byte_off = [&](uint32_t cl) -> uint64_t {
        return static_cast<uint64_t>(heap_lba + (cl - 2u) * spc) * 512ULL;
    };

    // 1. MBR at LBA 0 (partition 0 type 0x07 = exFAT/HPFS/NTFS)
    uint8_t mbr[512] = {};
    uint8_t *pe = mbr + 446;
    pe[0] = 0x00;
    pe[1] = 0xFE; pe[2] = 0xFF; pe[3] = 0xFF;
    pe[4] = 0x07; // exFAT
    pe[5] = 0xFE; pe[6] = 0xFF; pe[7] = 0xFF;
    wr32le(pe + 8, part_lba);
    wr32le(pe + 12, part_sectors);
    mbr[510] = 0x55;
    mbr[511] = 0xAA;
    if (!pwrite_all(fd, 0, mbr, 512)) { ::close(fd); return false; }

    // 2. exFAT Main Boot Region (12 sectors) + Backup Boot Region (12 sectors)
    std::vector<uint8_t> boot(12u * 512u, 0);
    boot[0] = 0xEB; boot[1] = 0x76; boot[2] = 0x90;
    std::memcpy(&boot[3], "EXFAT   ", 8);
    wr64le(&boot[64], part_lba);
    wr64le(&boot[72], part_sectors);
    wr32le(&boot[80], fat_offset);
    wr32le(&boot[84], fat_length);
    wr32le(&boot[88], heap_offset);
    wr32le(&boot[92], cluster_count);
    wr32le(&boot[96], 4u); // Root Directory = Cluster 4
    wr32le(&boot[100], 0x99002040u);
    wr16le(&boot[104], 0x0100u); // Revision 1.00
    wr16le(&boot[106], 0x0000u); // VolumeFlags (clean!)
    boot[108] = bps_shift;
    boot[109] = spc_shift;
    boot[110] = 1u;   // NumberOfFats
    boot[111] = 0x80u;
    boot[112] = 0x01u; // PercentInUse
    boot[510] = 0x55;
    boot[511] = 0xAA;
    for (uint32_t s = 1; s <= 8; s++) {
        boot[s * 512u + 510u] = 0x55;
        boot[s * 512u + 511u] = 0xAA;
    }
    uint32_t vbr_crc = exfat_boot_checksum(boot.data(), 11u * 512u);
    for (uint32_t i = 0; i < 128u; i++) {
        wr32le(&boot[11u * 512u + i * 4u], vbr_crc);
    }
    if (!pwrite_all(fd, static_cast<uint64_t>(part_lba) * 512ULL, boot.data(), boot.size()) ||
        !pwrite_all(fd, static_cast<uint64_t>(part_lba + 12u) * 512ULL, boot.data(), boot.size())) {
        ::close(fd);
        return false;
    }

    // 3. Up-Case Table at Cluster 3 (standard ASCII 0..127 uppercasing)
    std::vector<uint8_t> upcase(256u, 0);
    for (uint32_t c = 0; c < 128u; c++) {
        uint16_t u = static_cast<uint16_t>((c >= 'a' && c <= 'z') ? (c - 'a' + 'A') : c);
        wr16le(&upcase[c * 2u], u);
    }
    uint32_t upcase_crc = exfat_table_checksum(upcase.data(), upcase.size());
    if (!pwrite_all(fd, cluster_byte_off(3u), upcase.data(), upcase.size())) { ::close(fd); return false; }

    // 4. Allocation Bitmap (Cluster 2) & FAT (only media/root entries needed since files are contiguous)
    uint32_t bitmap_bytes = (cluster_count + 7u) / 8u;
    std::vector<uint8_t> bitmap(bitmap_bytes, 0);
    auto mark_clusters = [&](uint32_t first_cl, uint32_t count) {
        for (uint32_t k = 0; k < count; k++) {
            uint32_t bit = (first_cl - 2u) + k;
            bitmap[bit / 8u] |= static_cast<uint8_t>(1u << (bit % 8u));
        }
    };
    mark_clusters(2u, 1u); // Allocation Bitmap
    mark_clusters(3u, 1u); // Up-Case Table
    mark_clusters(4u, 1u); // Root Directory

    std::vector<uint8_t> fat0(512u, 0);
    wr32le(&fat0[0], 0xFFFFFFF8u);
    wr32le(&fat0[4], 0xFFFFFFFFu);
    wr32le(&fat0[8], 0xFFFFFFFFu);  // Cluster 2 (Bitmap)
    wr32le(&fat0[12], 0xFFFFFFFFu); // Cluster 3 (UpCase)
    wr32le(&fat0[16], 0xFFFFFFFFu); // Cluster 4 (Root Dir)
    if (!pwrite_all(fd, static_cast<uint64_t>(part_lba + fat_offset) * 512ULL, fat0.data(), fat0.size())) {
        ::close(fd);
        return false;
    }

    // 5. Build Root Directory (Cluster 4) and write all files contiguously starting at Cluster 5
    std::vector<uint8_t> root_dir(cluster_bytes, 0);
    size_t dir_off = 0;

    // 0x83 Volume Label: "MYTI990"
    {
        uint8_t *e = &root_dir[dir_off];
        const char *lbl = "MYTI990";
        e[0] = 0x83u;
        e[1] = static_cast<uint8_t>(std::strlen(lbl));
        for (size_t i = 0; i < std::strlen(lbl); i++) wr16le(e + 2u + i * 2u, static_cast<uint8_t>(lbl[i]));
        dir_off += 32u;
    }
    // 0x81 Allocation Bitmap entry
    {
        uint8_t *e = &root_dir[dir_off];
        e[0] = 0x81u;
        wr32le(e + 20u, 2u);
        wr64le(e + 24u, bitmap_bytes);
        dir_off += 32u;
    }
    // 0x82 Up-Case Table entry
    {
        uint8_t *e = &root_dir[dir_off];
        e[0] = 0x82u;
        wr32le(e + 4u, upcase_crc);
        wr32le(e + 20u, 3u);
        wr64le(e + 24u, upcase.size());
        dir_off += 32u;
    }

    uint32_t next_cl = 5u;
    std::vector<uint8_t> io_buf(1024u * 1024u);

    for (const auto &fs : files) {
        uint64_t fsize = fs.source_path.empty() ? fs.synth_size : get_file_size(fs.source_path);
        if (fsize == 0u) {
            std::fprintf(stderr, "Error: zero-size or missing file for %s (%s)\n",
                         fs.target_name.c_str(), fs.source_path.c_str());
            ::close(fd);
            return false;
        }
        uint32_t nclusters = static_cast<uint32_t>((fsize + cluster_bytes - 1u) / cluster_bytes);
        if (next_cl - 2u + nclusters > cluster_count) {
            std::fprintf(stderr, "Error: virtual SD out of space while placing %s\n", fs.target_name.c_str());
            ::close(fd);
            return false;
        }

        uint32_t start_cl = next_cl;
        next_cl += nclusters;
        mark_clusters(start_cl, nclusters);

        uint64_t dst_off = cluster_byte_off(start_cl);
        if (!fs.source_path.empty()) {
            std::ifstream in(fs.source_path, std::ios::binary);
            if (!in) {
                std::fprintf(stderr, "Error: cannot read %s\n", fs.source_path.c_str());
                ::close(fd);
                return false;
            }
            uint64_t rem = fsize;
            while (rem > 0u) {
                size_t chunk = static_cast<size_t>(std::min<uint64_t>(rem, io_buf.size()));
                if (!in.read(reinterpret_cast<char *>(io_buf.data()), static_cast<std::streamsize>(chunk))) {
                    ::close(fd);
                    return false;
                }
                if (!pwrite_all(fd, dst_off, io_buf.data(), chunk)) { ::close(fd); return false; }
                dst_off += chunk;
                rem -= chunk;
            }
        } else if (fs.is_blank_ds10) {
            // Write valid 16-byte sim990 DS10 header (150 cyl, 4 heads, 32 spt, 256B/sec = 4,915,200 + 16 bytes)
            // Rest of sparse file is already zero-filled!
            uint8_t hdr[16] = {};
            wr32be(hdr + 0, 150u);
            wr32be(hdr + 4, 4u);
            wr32be(hdr + 8, 32u);
            wr32be(hdr + 12, 256u);
            if (!pwrite_all(fd, dst_off, hdr, 16u)) { ::close(fd); return false; }
        }
        // Else synthetic zero-filled (e.g., RAM1M.BIN): sparse zeros already present!

        // Add exFAT directory entry set: 0x85 File + 0xC0 Stream + N * 0xC1 FileName
        size_t name_len = fs.target_name.size();
        size_t name_ents = (name_len + 14u) / 15u;
        size_t set_ents = 2u + name_ents;
        if (dir_off + set_ents * 32u > root_dir.size()) {
            std::fprintf(stderr, "Error: root directory full\n");
            ::close(fd);
            return false;
        }
        uint8_t *base = &root_dir[dir_off];
        // 0x85 File Directory Entry
        base[0] = 0x85u;
        base[1] = static_cast<uint8_t>(set_ents - 1u); // SecondaryCount
        wr16le(base + 4u, 0x0020u); // Archive attribute

        // 0xC0 Stream Extension Entry
        uint8_t *st = base + 32u;
        st[0] = 0xC0u;
        st[1] = 0x03u; // AllocationPossible (0x01) | NoFatChain contiguous (0x02)
        st[3] = static_cast<uint8_t>(name_len);
        wr16le(st + 4u, exfat_name_hash(fs.target_name));
        wr64le(st + 8u, fsize);  // ValidDataLength
        wr32le(st + 20u, start_cl);
        wr64le(st + 24u, fsize); // DataLength

        // 0xC1 File Name Entries
        for (size_t k = 0; k < name_ents; k++) {
            uint8_t *fn = base + (2u + k) * 32u;
            fn[0] = 0xC1u;
            fn[1] = 0x00u;
            for (size_t j = 0; j < 15u; j++) {
                size_t idx = k * 15u + j;
                uint16_t ch = (idx < name_len) ? static_cast<uint8_t>(fs.target_name[idx]) : 0u;
                wr16le(fn + 2u + j * 2u, ch);
            }
        }
        wr16le(base + 2u, exfat_entry_set_checksum(base, set_ents));
        dir_off += set_ents * 32u;

        std::printf("  [exFAT] %-16s %10llu bytes  cluster=%-6u lba=%-8u (contiguous)\n",
                    fs.target_name.c_str(),
                    static_cast<unsigned long long>(fsize),
                    start_cl,
                    heap_lba + (start_cl - 2u) * spc);
    }

    if (!pwrite_all(fd, cluster_byte_off(2u), bitmap.data(), bitmap.size()) ||
        !pwrite_all(fd, cluster_byte_off(4u), root_dir.data(), root_dir.size())) {
        ::close(fd);
        return false;
    }

    ::close(fd);
    return true;
}

bool build_vfat_image(const std::string &out_path, uint64_t size_bytes,
                      const std::vector<FileSpec> &files) {
    int fd = ::open(out_path.c_str(), O_CREAT | O_RDWR | O_TRUNC, 0644);
    if (fd < 0) {
        std::perror("open output image");
        return false;
    }
    if (::ftruncate(fd, static_cast<off_t>(size_bytes)) != 0) {
        std::perror("ftruncate");
        ::close(fd);
        return false;
    }

    const uint32_t total_sectors = static_cast<uint32_t>(size_bytes / 512ULL);
    const uint32_t part_lba = 2048u;
    const uint32_t part_sectors = total_sectors - part_lba;

    // Write MBR with partition 0 = FAT32 LBA (type 0x0C)
    uint8_t mbr[512] = {};
    uint8_t *pe = mbr + 446;
    pe[4] = 0x0C; // W95 FAT32 (LBA)
    wr32le(pe + 8, part_lba);
    wr32le(pe + 12, part_sectors);
    mbr[510] = 0x55;
    mbr[511] = 0xAA;
    if (!pwrite_all(fd, 0, mbr, 512)) { ::close(fd); return false; }
    ::close(fd);

    // Format partition with /sbin/mkfs.vfat -F 32 --offset=2048
    std::string cmd = "/sbin/mkfs.vfat -F 32 -n MYTI990 --offset=" + std::to_string(part_lba) +
                      " \"" + out_path + "\" >/dev/null";
    if (std::system(cmd.c_str()) != 0) {
        std::fprintf(stderr, "Error: /sbin/mkfs.vfat failed\n");
        return false;
    }

    std::string part_spec = out_path + "@@" + std::to_string(static_cast<uint64_t>(part_lba) * 512ULL);
    for (const auto &fs : files) {
        std::string tmp_path;
        std::string src = fs.source_path;
        if (src.empty()) {
            tmp_path = "/tmp/mk_sd_vfat_" + fs.target_name;
            int tfd = ::open(tmp_path.c_str(), O_CREAT | O_RDWR | O_TRUNC, 0644);
            if (tfd < 0 || ::ftruncate(tfd, static_cast<off_t>(fs.synth_size)) != 0) {
                if (tfd >= 0) ::close(tfd);
                return false;
            }
            if (fs.is_blank_ds10) {
                uint8_t hdr[16] = {};
                wr32be(hdr + 0, 150u);
                wr32be(hdr + 4, 4u);
                wr32be(hdr + 8, 32u);
                wr32be(hdr + 12, 256u);
                pwrite_all(tfd, 0, hdr, 16u);
            }
            ::close(tfd);
            src = tmp_path;
        }
        std::string mcmd = "mcopy -o -i \"" + part_spec + "\" \"" + src + "\" \"::/" + fs.target_name + "\"";
        int rc = std::system(mcmd.c_str());
        if (!tmp_path.empty()) ::unlink(tmp_path.c_str());
        if (rc != 0) {
            std::fprintf(stderr, "Error: mcopy failed for %s\n", fs.target_name.c_str());
            return false;
        }
        std::printf("  [VFAT]  %-16s copied from %s\n",
                    fs.target_name.c_str(),
                    fs.source_path.empty() ? "(generated)" : fs.source_path.c_str());
    }
    return true;
}

void print_usage(const char *prog) {
    std::fprintf(stderr,
        "Usage: %s <output.img> [options]\n"
        "\n"
        "Creates a sparse 2 GB virtual SD card image populated with myTI990 page and .dsk files.\n"
        "\n"
        "Options:\n"
        "  --fs <exfat|vfat>     Filesystem format (default: exfat, required by myTI990 ti990_exfat.c;\n"
        "                        use vfat for standard FAT32/VFAT via mkfs.vfat + mcopy)\n"
        "  --size-mb <N>         Virtual SD size in MiB (default: 2048 = 2 GiB sparse)\n"
        "  --page-mb <1|0>       Include contiguous RAM1M.BIN (1 MiB) page file (default: 1)\n"
        "  --page-512k           Include contiguous RAM512K.BIN (512 KiB) instead of RAM1M.BIN\n"
        "  --dsk <unit>=<path>   Add DS10_<unit>.DSK (unit 0..7) from host .dsk file\n"
        "  --blank-ds10 <unit>   Generate a valid blank DS10_<unit>.DSK (150x4x32x256 + 16B hdr)\n"
        "  --add <NAME>=<path>   Add any extra file into the SD root directory\n",
        prog);
}

} // namespace

int main(int argc, char **argv) {
    if (argc < 2) {
        print_usage(argv[0]);
        return 1;
    }

    std::string out_path;
    std::string fs_type = "exfat";
    uint64_t size_mb = 2048;
    int page_mode = 1024; // KiB: 1024 -> RAM1M.BIN, 512 -> RAM512K.BIN, 0 -> none
    std::vector<FileSpec> files;

    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            print_usage(argv[0]);
            return 0;
        } else if (a == "--fs" && i + 1 < argc) {
            fs_type = argv[++i];
        } else if (a == "--size-mb" && i + 1 < argc) {
            size_mb = std::strtoull(argv[++i], nullptr, 0);
        } else if (a == "--page-mb" && i + 1 < argc) {
            int mb = std::atoi(argv[++i]);
            page_mode = (mb > 0) ? (mb * 1024) : 0;
        } else if (a == "--page-512k") {
            page_mode = 512;
        } else if (a == "--dsk" && i + 1 < argc) {
            std::string spec = argv[++i];
            size_t eq = spec.find('=');
            if (eq == std::string::npos) { std::fprintf(stderr, "Invalid --dsk %s\n", spec.c_str()); return 1; }
            int u = std::atoi(spec.substr(0, eq).c_str());
            if (u < 0 || u > 7) { std::fprintf(stderr, "DS10 unit must be 0..7\n"); return 1; }
            files.push_back({"DS10_" + std::to_string(u) + ".DSK", spec.substr(eq + 1), 0, false});
        } else if (a == "--blank-ds10" && i + 1 < argc) {
            int u = std::atoi(argv[++i]);
            if (u < 0 || u > 7) { std::fprintf(stderr, "DS10 unit must be 0..7\n"); return 1; }
            files.push_back({"DS10_" + std::to_string(u) + ".DSK", "", 16ULL + 150ULL * 4ULL * 32ULL * 256ULL, true});
        } else if (a == "--add" && i + 1 < argc) {
            std::string spec = argv[++i];
            size_t eq = spec.find('=');
            if (eq == std::string::npos) { std::fprintf(stderr, "Invalid --add %s\n", spec.c_str()); return 1; }
            files.push_back({spec.substr(0, eq), spec.substr(eq + 1), 0, false});
        } else if (!a.empty() && a[0] != '-' && out_path.empty()) {
            out_path = a;
        } else {
            std::fprintf(stderr, "Unknown option: %s\n", a.c_str());
            return 1;
        }
    }

    if (out_path.empty()) {
        print_usage(argv[0]);
        return 1;
    }

    if (page_mode == 1024) {
        files.insert(files.begin(), {"RAM1M.BIN", "", 1024ULL * 1024ULL, false});
    } else if (page_mode == 512) {
        files.insert(files.begin(), {"RAM512K.BIN", "", 512ULL * 1024ULL, false});
    }

    uint64_t size_bytes = size_mb * 1024ULL * 1024ULL;
    std::printf("Building %llu MiB sparse virtual SD image (%s): %s\n",
                static_cast<unsigned long long>(size_mb), fs_type.c_str(), out_path.c_str());

    bool ok = false;
    if (fs_type == "exfat") {
        ok = build_exfat_image(out_path, size_bytes, files);
    } else if (fs_type == "vfat" || fs_type == "fat32") {
        ok = build_vfat_image(out_path, size_bytes, files);
    } else {
        std::fprintf(stderr, "Unsupported --fs '%s' (expected exfat or vfat)\n", fs_type.c_str());
        return 1;
    }

    if (!ok) return 1;
    std::printf("Done: %s\n", out_path.c_str());
    return 0;
}
