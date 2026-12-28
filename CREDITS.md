# Credits, References & Attribution

This repository contains an original, clean-room C++17 RP2040 simulator and virtual SD image builder written by **Frederico Carlos Wilhelms (`fredcwbr`)** for local execution and validation of RP2040 firmware, using the **myTI990** (`TMS99000` / TI-990/10A) project as its primary use case.

No proprietary RP2040 BootROM binary or third-party emulator source code is copied into this repository. The following specifications, documentation, community discussions, and projects served as technical references and inspiration and are gratefully acknowledged:

## RP2040 & Emulation References

1. **RP2040 PIO Emulator Documentation (`rp2040pio`)**
   - URL: <https://rp2040pio-docs.readthedocs.io/en/latest/introduction.html>
   - Referenced for RP2040 PIO state-machine emulation concepts, instruction execution semantics, side-sets, FIFOs, and observability patterns.

2. **Raspberry Pi Stack Exchange — "Emulator for RP2040?" (Question #136825)**
   - URL: <https://raspberrypi.stackexchange.com/questions/136825/emulator-for-rp2040>
   - Referenced for background on RP2040 software emulation trade-offs and community tooling.

3. **`rp2040js` / Wokwi (Uri Shaked and contributors)**
   - URL: <https://github.com/wokwi/rp2040js>
   - Pioneering open-source JavaScript/TypeScript RP2040 emulator demonstrating full Cortex-M0+, PIO, and peripheral software simulation.

4. **Bramble (`Night-Traders-Dev/Bramble`)**
   - URL: <https://github.com/Night-Traders-Dev/Bramble>
   - Reference native C architecture for RP2040/RP2350 ELF/UF2 emulation and file-backed SPI SDHC card storage.

5. **Raspberry Pi Ltd. — RP2040 Datasheet & Pico SDK**
   - Hardware memory map, atomic peripheral register aliases, BootROM ABI table layout, SIO hardware divider/spinlocks, USBCTRL DPRAM/registers, PL011 UART, PL022 SPI, DW_apb_i2c, Timer/Alarms, and PIO ISA specifications.
   - `pico-sdk` & **TinyUSB** (`ha-thach/tinyusb`): RP2040 USB Device Controller Driver (`dcd_rp2040`) register interaction and CDC-ACM enumeration protocol.

6. **ARM Ltd. — ARMv6-M Architecture Reference Manual**
   - Cortex-M0+ Thumb-1 / Thumb-2 instruction set semantics, NVIC priority preemption, SysTick, and exception stacking (`EXC_RETURN`).

7. **Microsoft — UF2 (USB Flashing Format) & exFAT / FAT32 Specifications**
   - 512-byte UF2 block layout and exFAT/VFAT volume/directory/checksum structures implemented in `rp2040_loader.cpp` and `tools/mk_sd_image.cpp`.

8. **SD Association — Physical Layer Simplified Specification**
   - SPI-mode SDHC command set (`CMD0`, `CMD8`, `CMD9`, `CMD10`, `CMD12`, `CMD13`, `CMD16`, `CMD17`, `CMD18`, `CMD24`, `CMD25`, `CMD55`, `CMD58`, `ACMD41`) and CRC-16-CCITT (`0x1021`).

## Primary Use Case & Retrocomputing Lineage

9. **CpuBoard / myTI990 (`fredcwbr/CpuBoard`)**
   - URL: <https://github.com/fredcwbr/CpuBoard>
   - Primary target workload: RP2040-hosted TI-990/10A (`TMS99000`) environment by Frederico Carlos Wilhelms, featuring SPI0 MicroSD storage (`ti990_sd.c`, `ti990_exfat.c`), SD-backed paging (`RAM1M.BIN` / `RAM512K.BIN`), USB-multiplexed workstation tooling (`ti990_mux.py`, `ti990_term.py`, `ti990_panel.py`), and HW-111 DS1307 RTC integration.
   - The `myTI990` / `TMS99000` project separately acknowledges **Dave Pitts** (`sim990` TI-990 simulator), **Robert M. (Bob) Supnik & the SIMH community**, and **Peter Kuschnerus / Hercules** for historical TI-990 emulation and floating-point lineage (retained in `CpuBoard` under their respective third-party notices and licenses). Citation here acknowledges technical lineage and does not imply endorsement by any upstream author or project.
