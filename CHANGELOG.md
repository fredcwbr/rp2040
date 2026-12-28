# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).

## [0.1.0] - 2026-12-28

### Added
- **ARM Cortex-M0+ (ARMv6-M) CPU Core** (`include/rp2040_cpu.h`, `src/rp2040_cpu.cpp`):
  - Full 16-bit Thumb and ARMv6-M 32-bit Thumb-2 instruction execution (`BL`, `MRS`, `MSR`, `DSB`/`DMB`/`ISB`).
  - 32-IRQ NVIC with priority preemption, `EXC_RETURN` stacking/unstacking, SysTick, SCB (`VTOR` RAM relocation), and `WFI`/`WFE` sleep fast-forwarding.
- **RP2040 Bus Fabric, XIP SSI & Clean-Room Synthetic BootROM** (`include/rp2040_bus.h`, `src/rp2040_bus.cpp`):
  - 16 MB QSPI XIP Flash (including uncached aliases), 264 KB SRAM (256 KB + Scratch X/Y), and 16 KB XIP SRAM.
  - SIO hardware divider, 32 hardware spinlocks, and GPIO state callbacks.
  - Minimal XIP SSI responder supporting QSPI Flash status registers (`0x05`/`0x35`), JEDEC ID (`0x9F`), and Read Unique ID (`0x4B`).
  - Synthetic RP2040 BootROM ABI (`'M','u',1,2`) implementing table lookup, `memcpy`/`memset`, bit operations, and soft-float/soft-double tables via host traps without shipping proprietary BootROM code.
- **USB Device Controller & Virtual USB Host (CDC-ACM)** (`include/rp2040_usb.h`, `src/rp2040_usb.cpp`):
  - `USBCTRL_DPRAM` (`0x50100000`) and `USBCTRL_REGS` (`0x50110000`) with atomic register aliases and 1 ms SOF ticks.
  - Built-in Virtual USB Host that automatically enumerates TinyUSB CDC-ACM (`GET_DESCRIPTOR`, `SET_ADDRESS`, `SET_CONFIGURATION`, `SET_LINE_CODING`, `SET_CONTROL_LINE_STATE` DTR/RTS) and dynamically binds CDC Bulk IN/OUT endpoints.
- **Hardware SPI0 Virtual SDHC Card** (`include/rp2040_sd.h`, `src/rp2040_sd.cpp`):
  - SPI-mode SDHC block device (`CMD0`, `CMD8`, `CMD9`, `CMD10`, `CMD12`, `CMD13`, `CMD16`, `CMD17`, `CMD18`, `CMD24`, `CMD25`, `CMD55`, `CMD58`, `ACMD41`) wired to `SPI0` and configurable CS pin (default `GP17` for `myTI990`).
  - Exact CRC-16-CCITT (`0x1021`, init `0x0000`) generation matching `myTI990`'s `ti990_sd.c` verification.
- **PIO0 / PIO1 State Machine Emulator** (`include/rp2040_pio.h`, `src/rp2040_pio.cpp`):
  - 4 state machines per block, 32-word instruction memory, TX/RX FIFOs, wrap, side-set, delay, and all 9 RP2040 PIO instructions (`JMP`, `WAIT`, `IN`, `OUT`, `PUSH`, `PULL`, `MOV`, `IRQ`, `SET`).
- **APB Peripherals & Virtual HW-111 DS1307 RTC** (`src/rp2040_periph.cpp`, `src/rp2040_ds1307.cpp`):
  - Clocks, Resets, XOSC, PLLs, Watchdog, 64-bit `TIMER` + 4 alarms (120 Hz line-frequency RTC IRQ5), UART0/1, SPI0/1, I2C0/1, DMA, and live host-time DS1307 (`0x68` on `I2C1`).
- **ELF32 & UF2 Firmware Loader + Console/PTY Bridge** (`src/rp2040_loader.cpp`, `src/rp2040_console.cpp`, `src/main.cpp`):
  - Direct `.elf` and `.uf2` loading plus optional 15 MB QSPI Flash XIP payload loading (`0x10100000`).
  - Interactive raw terminal (`Ctrl-^` exits cleanly so `Ctrl-]` / `0x1D` passes through to `myTI990`'s USB mux), automated `--script` injection, and `--pty` Linux PTY allocation (`/dev/pts/N`) for `TMS99000/tools/ti990_mux.py`.
- **2 GB Virtual SD Image Builder (`mk_sd_image`)** (`tools/mk_sd_image.cpp`):
  - Creates sparse 2 GiB virtual SD images in **exFAT** (spec-compliant MBR `0x07` + VBR checksum + contiguous `no_fat_chain` allocation for `RAM1M.BIN` / `RAM512K.BIN` and `DS10_0.DSK`..`DS10_7.DSK`) or **VFAT (FAT32)** (`--fs vfat`).
- **Unit Test Suite** (`tests/test_rp2040_sim.cpp`):
  - Verifies Cortex-M0+ ALU/WFI/NVIC preemption, SIO divider/spinlocks/BootROM, PIO0 SM0 FIFO loopback, and SPI SDHC read/write + CRC-16-CCITT.

### Verified Use Case (`myTI990` / `CpuBoard` `TMS99000`)
- Booted unmodified `tms99000_rp2040.elf` and `tms99000_rp2040.uf2` over emulated USB CDC with a 2 GiB sparse exFAT virtual SD card (`RAM1M.BIN` + `DS10_0.DSK`):
  - USB CDC enumeration (`usb_enum=YES`) and interactive `99000>` monitor prompt.
  - 960 KB SD-backed pager (`64 KB pinned + 96 KB LRU cache via RAM1M.BIN, SD RW: PASS`).
  - exFAT mount (`1/8 units mounted, try=1, dirty=no`) and DS10 sector reads (`load 0 0 2000 2`).
  - Virtual I2C1 DS1307 live clock probe and TMS99000 SoftCPU CRU UART `demo` (`TMS99000 OK`).
