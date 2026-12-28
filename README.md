# RP2040 Local C/C++ Simulator (`myTI990` Use Case)

A fast, standalone **C++17** local simulator for the Raspberry Pi **RP2040** microcontroller designed to run unmodified `.elf` and `.uf2` firmware with a sparse **2 GB virtual SD card** (exFAT / VFAT) over hardware SPI0 and full **USB CDC-ACM** enumeration.

Its primary development and validation use case is **myTI990** — the RP2040-hosted TI-990/10A (`TMS99000`) minicomputer port in [`fredcwbr/CpuBoard`](https://github.com/fredcwbr/CpuBoard).

## Features

- **ARM Cortex-M0+ (ARMv6-M)** (`include/rp2040_cpu.h`, `src/rp2040_cpu.cpp`):
  - Complete 16-bit Thumb + ARMv6-M 32-bit Thumb-2 (`BL`, `MRS`, `MSR`, `DSB`/`DMB`/`ISB`), 32-IRQ NVIC with priority preemption & `EXC_RETURN`, SysTick, SCB (`VTOR` RAM relocation), and `WFI`/`WFE` sleep fast-forwarding (~38–40 MIPS on a modern Linux host).
- **RP2040 Bus, XIP SSI & Clean-Room Synthetic BootROM** (`include/rp2040_bus.h`, `src/rp2040_bus.cpp`):
  - 16 MB QSPI XIP Flash (including uncached aliases `0x11..0x13`), 264 KB SRAM (256 KB + Scratch X/Y), 16 KB XIP SRAM, SIO hardware divider & 32 spinlocks, XIP SSI flash commands (`0x05`, `0x35`, `0x4B` Unique ID, `0x9F` JEDEC ID), atomic peripheral aliases (`XOR`/`SET`/`CLR`), and a synthetic BootROM ABI (`memcpy`, `memset`, bit ops, soft-float/double tables).
- **USB Device Controller + Virtual USB Host (TinyUSB CDC-ACM)** (`include/rp2040_usb.h`, `src/rp2040_usb.cpp`):
  - Emulates `USBCTRL_DPRAM` (`0x50100000`) and `USBCTRL_REGS` (`0x50110000`), automatically enumerates TinyUSB CDC-ACM (`GET_DESCRIPTOR`, `SET_ADDRESS`, `SET_CONFIGURATION`, `SET_LINE_CODING`, `SET_CONTROL_LINE_STATE` DTR/RTS), and bridges Bulk IN/OUT traffic to host `stdio` or a Linux PTY (`/dev/pts/N`) for `ti990_mux.py`.
- **Hardware SPI0 Virtual SDHC Card (2 GB Sparse)** (`include/rp2040_sd.h`, `src/rp2040_sd.cpp`):
  - SPI-mode SDHC (`CMD0`, `CMD8`, `CMD9`, `CMD10`, `CMD12`, `CMD13`, `CMD16`, `CMD17`, `CMD18`, `CMD24`, `CMD25`, `CMD55`, `CMD58`, `ACMD41`) wired to `SPI0` + CS `GP17` (configurable via `--sd-cs`), with exact **CRC-16-CCITT** (`0x1021`) verification matching `myTI990`'s `ti990_sd.c`.
- **2 GB Virtual SD Image Builder (`mk_sd_image`)** (`tools/mk_sd_image.cpp`):
  - Creates sparse 2 GiB virtual SD images in **exFAT** (MBR `0x07` + VBR checksum + contiguous `no_fat_chain` allocation for `RAM1M.BIN` / `RAM512K.BIN` and `DS10_0.DSK`..`DS10_7.DSK`, directly mounted by `myTI990`'s `ti990_exfat.c`) or **VFAT (FAT32)** (`--fs vfat`).
- **PIO0 / PIO1 State Machine Emulator** (`include/rp2040_pio.h`, `src/rp2040_pio.cpp`):
  - 4 state machines per block, 32-word instruction memory, TX/RX FIFOs, wrap, side-set, delay, and all 9 PIO instructions (`JMP`, `WAIT`, `IN`, `OUT`, `PUSH`, `PULL`, `MOV`, `IRQ`, `SET`).
- **APB Peripherals & Virtual HW-111 DS1307 RTC** (`src/rp2040_periph.cpp`, `src/rp2040_ds1307.cpp`):
  - Clocks, Resets, XOSC, PLLs, Watchdog, 64-bit `TIMER` + 4 alarms (driving `myTI990`'s 120 Hz line-frequency RTC IRQ5), UART0/1, SPI0/1, I2C0/1, DMA, and live host-clock DS1307 on `I2C1` (`0x68`).

## Repository Layout

```text
rp2040/
├── CMakeLists.txt           # CMake build (rp2040_core, rp2040_sim, mk_sd_image, test_rp2040_sim)
├── Makefile                 # Convenience wrapper (make build / make test / make clean)
├── include/                 # Simulator headers (CPU, Bus, Peripherals, USB, PIO, SD, DS1307, Loader, Console)
├── src/                     # Simulator C++17 implementation & CLI entry point
├── tools/mk_sd_image.cpp    # 2 GB sparse exFAT / VFAT virtual SD image generator
├── tests/test_rp2040_sim.cpp# Unit tests (CPU/IRQ, SIO/BootROM, PIO0, SPI SDHC CRC-16)
├── CHANGELOG.md             # Version history
├── CREDITS.md               # References, upstream specifications, and attribution
└── LICENSE                  # GPLv3 license for this repository's original source
```

## Build & Unit Tests

Requirements: C++17 compiler (`g++` / `clang++`), `cmake` >= 3.16, `make` (plus `dosfstools` / `mtools` only if using `mk_sd_image --fs vfat`; `--fs exfat` has zero external dependencies).

```bash
make test
```

## Quick Start with `myTI990`

1. **Create a 2 GB sparse virtual SD image** with a contiguous 1 MiB page file (`RAM1M.BIN`) and `.dsk` drives:

```bash
mkdir -p images

# exFAT image (directly mounted by unmodified myTI990's ti990_exfat.c):
./build/mk_sd_image images/sd_2gb_exfat.img --fs exfat --size-mb 2048 --page-mb 1 --blank-ds10 0

# Or attach real TI-990 disk image(s) as DS10_0.DSK .. DS10_7.DSK:
./build/mk_sd_image images/sd_dx10.img --fs exfat --size-mb 2048 --page-mb 1 \
    --dsk 0=/path/to/DX10_3.7.0.dsk

# Or build a standard 2 GB VFAT (FAT32) image with the same files:
./build/mk_sd_image images/sd_2gb_vfat.img --fs vfat --size-mb 2048 --page-mb 1 --blank-ds10 0
```

2. **Run `myTI990` `.elf` or `.uf2` interactively on your terminal**:

```bash
./build/rp2040_sim /path/to/tms99000_rp2040.uf2 --sd images/sd_2gb_exfat.img --stats
```

*(Press `Ctrl-^` (`0x1E`) to exit raw terminal mode cleanly; `Ctrl-]` (`0x1D`) passes straight through to `myTI990`'s USB channel mux.)*

3. **Run with a Linux PTY for `TMS99000/tools/ti990_mux.py`**:

```bash
./build/rp2040_sim /path/to/tms99000_rp2040.elf --sd images/sd_dx10.img --pty
# Prints: [RP2040] USB CDC PTY ready: /dev/pts/N
# Connect the workstation mux in another terminal:
python3 /path/to/CpuBoard/TMS99000/tools/ti990_mux.py --port /dev/pts/N
```

4. **Non-interactive scripted smoke test**:

```bash
./build/rp2040_sim /path/to/tms99000_rp2040.uf2 \
    --sd images/sd_2gb_exfat.img \
    --script "ls\rmem\rdemo\r" \
    --script-delay 700 --max-ms 2200 --stats
```

## References, Credits & Licensing

See [CREDITS.md](CREDITS.md) for the complete list of references and attributions, including:
- **RP2040 PIO Emulator Documentation**: <https://rp2040pio-docs.readthedocs.io/en/latest/introduction.html>
- **Raspberry Pi Stack Exchange #136825**: <https://raspberrypi.stackexchange.com/questions/136825/emulator-for-rp2040>
- **`rp2040js` (Wokwi / Uri Shaked)**: <https://github.com/wokwi/rp2040js>
- **Bramble (`Night-Traders-Dev/Bramble`)**: <https://github.com/Night-Traders-Dev/Bramble>
- **Raspberry Pi Ltd.** (RP2040 Datasheet, `pico-sdk`) & **TinyUSB**
- **ARM Ltd.** (ARMv6-M Architecture Reference Manual)
- **`myTI990` / `CpuBoard`** (<https://github.com/fredcwbr/CpuBoard>), which acknowledges **Dave Pitts** (`sim990`), **SIMH / Robert M. Supnik**, and **Peter Kuschnerus / Hercules**.

Original simulator code and tooling in this repository are licensed under **GPLv3** — see [LICENSE](LICENSE).
