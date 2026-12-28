#include "rp2040_cpu.h"
#include "rp2040_bus.h"
#include "rp2040_periph.h"
#include "rp2040_usb.h"
#include "rp2040_pio.h"
#include "rp2040_sd.h"
#include "rp2040_ds1307.h"
#include "rp2040_loader.h"
#include "rp2040_console.h"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {

volatile std::sig_atomic_t g_stop = 0;

void handle_sigint(int) {
    g_stop = 1;
}

struct Options {
    std::string firmware_path;
    std::string sd_image_path;
    std::string flash_ds10_path;
    std::string script_input;
    bool        sd_read_only = false;
    uint32_t    sd_cs_pin = 17;
    bool        use_pty = false;
    bool        uart_console = false;
    bool        no_raw_tty = false;
    bool        no_ds1307 = false;
    bool        trace_cpu = false;
    bool        print_stats = false;
    bool        realtime = false;
    uint64_t    max_ms = 0;
    uint64_t    max_insns = 0;
    uint64_t    script_delay_ms = 600;
};

void print_usage(const char *prog) {
    std::fprintf(stderr,
        "RP2040 Local Simulator (Cortex-M0+ / USB CDC / SPI SDHC / PIO / I2C DS1307)\n"
        "Usage: %s <firmware.elf|firmware.uf2> [options]\n"
        "\n"
        "Options:\n"
        "  --sd <path>            Attach virtual SD card image on hardware SPI0 (e.g. 2 GB sparse .img)\n"
        "  --sd-ro                Attach SD image read-only\n"
        "  --sd-cs <pin>          GPIO pin for SD CS (default: 17 for myTI990)\n"
        "  --flash-ds10 <path>    Load raw DS10 image into 15 MB QSPI Flash XIP window @ 0x10100000\n"
        "  --pty                  Expose USB CDC (or UART0) on a Linux PTY (/dev/pts/N) for ti990_mux.py\n"
        "  --console <usb|uart>   Select console transport (default: usb)\n"
        "  --no-raw               Do not switch stdin to raw TTY mode\n"
        "  --no-ds1307            Disable virtual HW-111 DS1307 RTC on I2C1 (0x68)\n"
        "  --script <text>        Inject input string after boot (supports \\r, \\n escapes)\n"
        "  --script-delay <ms>    Simulated delay before injecting --script (default: 600 ms)\n"
        "  --max-ms <ms>          Stop after N simulated milliseconds (0 = run until exit)\n"
        "  --max-insns <N>        Stop after N Cortex-M0+ instructions (0 = unlimited)\n"
        "  --realtime             Pace simulated timer against host wall clock\n"
        "  --trace                Trace Cortex-M0+ instructions to stderr\n"
        "  --stats                Print execution & SD statistics on exit\n"
        "  -h, --help             Show this help\n"
        "\n"
        "Interactive exit: press Ctrl-^ (0x1E) in raw TTY mode (Ctrl-] / 0x1D passes to myTI990 mux).\n",
        prog);
}

std::string unescape_script(const std::string &in) {
    std::string out;
    out.reserve(in.size());
    for (size_t i = 0; i < in.size(); i++) {
        if (in[i] == '\\' && i + 1 < in.size()) {
            char next = in[++i];
            if (next == 'r') out.push_back('\r');
            else if (next == 'n') out.push_back('\n');
            else if (next == 't') out.push_back('\t');
            else if (next == '\\') out.push_back('\\');
            else { out.push_back('\\'); out.push_back(next); }
        } else {
            out.push_back(in[i]);
        }
    }
    return out;
}

bool parse_args(int argc, char **argv, Options &opt) {
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a == "-h" || a == "--help") {
            print_usage(argv[0]);
            std::exit(0);
        } else if (a == "--sd" && i + 1 < argc) {
            opt.sd_image_path = argv[++i];
        } else if (a == "--sd-ro") {
            opt.sd_read_only = true;
        } else if (a == "--sd-cs" && i + 1 < argc) {
            opt.sd_cs_pin = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 0));
        } else if (a == "--flash-ds10" && i + 1 < argc) {
            opt.flash_ds10_path = argv[++i];
        } else if (a == "--pty") {
            opt.use_pty = true;
        } else if (a == "--console" && i + 1 < argc) {
            std::string c = argv[++i];
            opt.uart_console = (c == "uart");
        } else if (a == "--no-raw") {
            opt.no_raw_tty = true;
        } else if (a == "--no-ds1307") {
            opt.no_ds1307 = true;
        } else if (a == "--script" && i + 1 < argc) {
            opt.script_input = unescape_script(argv[++i]);
        } else if (a == "--script-delay" && i + 1 < argc) {
            opt.script_delay_ms = std::strtoull(argv[++i], nullptr, 0);
        } else if (a == "--max-ms" && i + 1 < argc) {
            opt.max_ms = std::strtoull(argv[++i], nullptr, 0);
        } else if (a == "--max-insns" && i + 1 < argc) {
            opt.max_insns = std::strtoull(argv[++i], nullptr, 0);
        } else if (a == "--realtime") {
            opt.realtime = true;
        } else if (a == "--trace") {
            opt.trace_cpu = true;
        } else if (a == "--stats") {
            opt.print_stats = true;
        } else if (!a.empty() && a[0] != '-' && opt.firmware_path.empty()) {
            opt.firmware_path = a;
        } else {
            std::fprintf(stderr, "Unknown or incomplete option: %s\n", a.c_str());
            return false;
        }
    }
    if (opt.firmware_path.empty()) {
        print_usage(argv[0]);
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char **argv) {
    Options opt;
    if (!parse_args(argc, argv, opt)) {
        return 1;
    }

    std::signal(SIGINT, handle_sigint);
    std::signal(SIGTERM, handle_sigint);

    rp2040::CortexM0Plus  cpu;
    rp2040::Bus           bus;
    rp2040::Peripherals   periph;
    rp2040::UsbController usb;
    rp2040::PioBlock      pio0(0);
    rp2040::PioBlock      pio1(1);
    rp2040::VirtualSdCard sd;
    rp2040::VirtualDs1307 ds1307;
    rp2040::ConsoleBridge console;

    ds1307.set_enabled(!opt.no_ds1307);
    sd.set_cs_pin(opt.sd_cs_pin);

    if (!opt.sd_image_path.empty()) {
        if (!sd.attach_image(opt.sd_image_path, opt.sd_read_only)) {
            std::fprintf(stderr, "[RP2040] Failed to attach virtual SD image: %s\n",
                         opt.sd_image_path.c_str());
            return 1;
        }
        std::fprintf(stderr, "[RP2040] Attached virtual SD image: %s (%llu MiB, %u blocks, SPI0 CS=GP%u)\n",
                     opt.sd_image_path.c_str(),
                     static_cast<unsigned long long>(sd.size_bytes() / (1024ULL * 1024ULL)),
                     sd.block_count(), sd.cs_pin());
    }

    bus.attach(&cpu, &periph, &usb, &pio0, &pio1);
    cpu.attach_bus(&bus);
    periph.attach(&cpu, &bus, &sd, &ds1307, &console);
    periph.set_uart_console(opt.uart_console);
    usb.attach(&cpu, &console);
    pio0.attach(&cpu, &bus);
    pio1.attach(&cpu, &bus);

    // Wire GPIO CS pin changes to virtual SD card
    bus.set_gpio_cb([](void *ctx, uint32_t gpio_out, uint32_t gpio_oe) {
        auto *card = static_cast<rp2040::VirtualSdCard *>(ctx);
        uint32_t pin = card->cs_pin();
        bool driven_low = ((gpio_oe >> pin) & 1u) != 0u && ((gpio_out >> pin) & 1u) == 0u;
        card->on_cs_change(driven_low);
    }, &sd);

    // Load ELF or UF2 firmware
    rp2040::LoadedImageInfo img_info;
    std::string err;
    if (!rp2040::load_firmware_file(opt.firmware_path, bus, &img_info, &err)) {
        std::fprintf(stderr, "[RP2040] Load error: %s\n", err.c_str());
        return 1;
    }
    std::fprintf(stderr, "[RP2040] Loaded %s firmware: %s (%u bytes, 0x%08X..0x%08X, VTOR=0x%08X)\n",
                 img_info.format.c_str(), opt.firmware_path.c_str(),
                 img_info.bytes_loaded, img_info.min_addr, img_info.max_addr, img_info.entry_vtor);

    if (!opt.flash_ds10_path.empty()) {
        if (!rp2040::load_flash_xip_payload(opt.flash_ds10_path, 0x10100000u, 15u * 1024u * 1024u, bus, &err)) {
            std::fprintf(stderr, "[RP2040] Flash XIP load error: %s\n", err.c_str());
            return 1;
        }
        std::fprintf(stderr, "[RP2040] Loaded QSPI Flash XIP DS10 payload @ 0x10100000: %s\n",
                     opt.flash_ds10_path.c_str());
    }

    if (opt.use_pty) {
        std::string pty_slave;
        if (!console.init_pty(&pty_slave)) {
            std::fprintf(stderr, "[RP2040] Failed to allocate PTY\n");
            return 1;
        }
        std::fprintf(stderr, "[RP2040] USB CDC PTY ready: %s  (connect ti990_mux.py --port %s)\n",
                     pty_slave.c_str(), pty_slave.c_str());
        std::fflush(stderr);
    } else {
        console.init_stdio(!opt.no_raw_tty && opt.script_input.empty());
    }

    cpu.set_trace(opt.trace_cpu);
    cpu.reset(img_info.entry_vtor);

    bool script_injected = opt.script_input.empty();
    uint64_t next_cycle_us_acc = 0;
    constexpr uint32_t CYCLES_PER_US = 125u; // 125 MHz RP2040 system clock

    auto wall_start = std::chrono::steady_clock::now();
    uint64_t loop_iters = 0;

    while (!g_stop && !cpu.halted() && !cpu.faulted() && !console.exit_requested()) {
        uint32_t slice_cycles = 0;
        if (cpu.sleeping()) {
            // Fast-forward idle sleep in 50 us chunks so sleep_ms() and WFI are instant
            periph.advance_time_us(50u);
            cpu.tick_systick(50u * CYCLES_PER_US);
            if (opt.realtime) {
                std::this_thread::sleep_for(std::chrono::microseconds(50));
            }
        } else {
            for (int k = 0; k < 512; k++) {
                uint32_t c = cpu.step();
                slice_cycles += c;
                if (pio0.ctrl() & 0xFu) pio0.step_cycle();
                if (pio1.ctrl() & 0xFu) pio1.step_cycle();
                if (cpu.sleeping() || cpu.halted() || cpu.faulted()) break;
                if (opt.max_insns > 0 && cpu.total_insns() >= opt.max_insns) break;
            }
            next_cycle_us_acc += slice_cycles;
            if (next_cycle_us_acc >= CYCLES_PER_US) {
                uint64_t du = next_cycle_us_acc / CYCLES_PER_US;
                next_cycle_us_acc %= CYCLES_PER_US;
                periph.advance_time_us(du);
            }
        }

        if ((loop_iters++ & 3u) == 0u) {
            console.poll_input();
        }
        if (opt.uart_console) {
            periph.poll_uart_rx();
        }
        usb.tick(periph.time_us());

        if (!script_injected && usb.enumerated() && periph.time_us() >= opt.script_delay_ms * 1000ULL) {
            console.inject_rx(opt.script_input);
            script_injected = true;
        }

        if (opt.max_ms > 0 && periph.time_us() >= opt.max_ms * 1000ULL) break;
        if (opt.max_insns > 0 && cpu.total_insns() >= opt.max_insns) break;

        if (opt.realtime && !cpu.sleeping() && (loop_iters & 63u) == 0u) {
            auto elapsed_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now() - wall_start).count();
            if (static_cast<int64_t>(periph.time_us()) > elapsed_us + 2000) {
                std::this_thread::sleep_for(std::chrono::microseconds(1000));
            }
        }
    }

    console.shutdown();

    if (cpu.faulted()) {
        std::fprintf(stderr, "\n[RP2040] CPU FAULTED!\n");
        cpu.dump_regs();
    }

    if (opt.print_stats || cpu.faulted()) {
        auto wall_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - wall_start).count();
        std::fprintf(stderr,
            "\n[RP2040] Stats: insns=%llu cycles=%llu sim_time=%llu ms wall_time=%lld ms "
            "pc=0x%08X usb_enum=%s sd_rd=%llu sd_wr=%llu\n",
            static_cast<unsigned long long>(cpu.total_insns()),
            static_cast<unsigned long long>(cpu.total_cycles()),
            static_cast<unsigned long long>(periph.time_us() / 1000ULL),
            static_cast<long long>(wall_ms),
            cpu.pc(),
            usb.enumerated() ? "YES" : "no",
            static_cast<unsigned long long>(sd.read_blocks()),
            static_cast<unsigned long long>(sd.write_blocks()));
    }

    return cpu.faulted() ? 2 : 0;
}
