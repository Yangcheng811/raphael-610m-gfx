# raphael-610m-gfx

macOS graphics/display Lilu plugin (`RembrandtGfx`) ported for **AMD Raphael Radeon 610M (`1002:164e`)** iGPUs.

Forked from [caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh](https://github.com/caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh) (which ported Apple's Navi 23 driver stack to Rembrandt / Radeon 680M).

Tested on:
- **Laptop**: Lenovo ThinkBook 16p 2025 G6 ADR (AMD Ryzen 9 8945HX)
- **iGPU**: AMD Radeon 610M (`1002:164e`, spoofed as `0x73ff` RX 6600)
- **dGPU**: NVIDIA GeForce RTX 5060 Laptop GPU (`10de:2d59`, NullMoth 3.1)
- **OS**: macOS 26.7.4 (`25G422`, OpenCore `MacPro7,1`)

## Current Progress (`v0.1.0-alpha`)

### Working
- **Radeon 610M bring-up & Metal acceleration**: `AMDRadeonX6000` + `AMDRadeonX6000Framebuffer` + `HWLibs` run on Raphael via IP discovery normalization (`NBIO 7.3 -> 7.2`, `SMUIO 13.0.10 -> 13.0.1`, `MMHUB 2.4 -> 2.3`, `ATHUB 2.4.1 -> 2.4.0`, `UMC 9.5 -> 8.11`, `SDMA 5.2.6 -> 5.2.3`, `GC 10.3.6 -> 10.3.3`, `VCN 3.1.2 -> 3.1.1`, `DCN 3.1.5 -> 3.1.2`), `UTCL2` bypass skip, CPU-side GART copy replacement for PIO CP_DMA, PowerPlay clock fallback, and scanout DCC disable.
- **SMU 13.0.5 & VBIOSSMC SMN mailboxes**: Implemented indirect SMN mailbox access (`PCIE_INDEX2` / `PCIE_DATA2`) for Raphael SMU 13.0.5 (`0x03b10508` / `0x03b10984` / `0x03b10988`) and VBIOSSMC (`0x03b1050c` / `0x03b10994` / `0x03b10998`), plus `DisallowZstatesEntry`.
- **Firmware filtering**: Skips Navi 23-only microcodes (`CP_MES`, `MES_STACK`, `RLC_P`) and retargets `psp+0x3590` (`AutoLoadFwIndex`) so `GFX_CMD_ID_AUTOLOAD_RLC` completes cleanly.
- **DarkWake ~21 s blackout fix**: Clamshell-sleep block in `src/RembrandtGfx/sleep.cpp` prevents unintended `DarkWake` / `setOutputPowerState(1)` panel blackouts.
- **Early boot log safety**: Delayed `disklog` file open past early cryptex/root mount switches (`src/RembrandtGfx/disklog.cpp`).
- **Coexistence with RTX 5060 (NullMoth 3.1)**: Verified `NVRM-xnu` / `NVAccel` initialization (`nvfb=1 nvaccel=1 nvfbheads=4 -nvkmsnosmooth nmxaudio=2`).

### Known Issues (Under Investigation)
1. **Gray screen / `WindowServer` watchdog timeout in `collect_stb`** *(root cause identified, fix pending)*:
   - When `IOAccelEventMachine2::hardwareErrorEvent()` runs `AMDRadeonX6000_AMDNavi23Hardware::collect_stb(AmdStbInfo*)`, unmatched STB registers (`0xecc182` / `0xecc183`) loop beyond `0x7ff` entries where the branch skips re-reading `0xecc182`, causing `AMDRadeonX6000_AMDAccelEventMachine` to spin in kernel mode holding the event machine mutex until WindowServer hits a 40 s watchdog timeout.
   - Planned next-version fix: hook `collect_stb` in `src/RembrandtGfx/probe.cpp` to return `false` (confirmed safe in `AMDRTHardware::writeSTBDiagnosisReport` teardown), eliminating the deadlock and letting `getHardwareDiagnosisReport` log the underlying GPU error.
2. **1024 MB UMA VRAM exhaustion (`AMD ERROR! Failed to allocate`)**:
   - BIOS provides `FB: 1024 MB, Aper: 256 MB` (`ResizeAppleGpuBars = 10` does not resize the iGPU aperture beyond BIOS limits). High-DPI WindowServer / Electron / Metal workloads can exhaust the 1024 MB pool (`free memory remaining -> 0`).
3. **Minimum brightness blackout**:
   - Lowering internal panel brightness all the way down still turns the backlight off completely on the iGPU path.
4. **Full sleep / S3**:
   - Currently tested with sleep-bypass boot-args (`-rmbnosleep -rmbnodispsleep -rmbnousb4sleep -rmbnohalt -rmbnomode2`).
5. **`nvcopy` / About This Mac dGPU**:
   - `nvcopy` pattern targets NullMoth 2.6.3 and cleanly skips patching on NullMoth 3.1; About This Mac does not list the NullMoth RTX 5060 despite active `NVAccel`.

## Building

### On macOS (`scripts/build-mac.sh`)

Requires Xcode / Command Line Tools, [Lilu](https://github.com/acidanthera/Lilu) source, [MacKernelSDK](https://github.com/acidanthera/MacKernelSDK), and split `src/RembrandtGfx/fw/*.bin` firmware files (see `scripts/fw-extract.py`, not shipped):

```sh
chmod +x scripts/build-mac.sh
LILU=/path/to/Lilu/Lilu MKSDK=/path/to/MacKernelSDK ./scripts/build-mac.sh
```

Output kext will be placed at `build/mac/RembrandtGfx.kext` (or override `OUT=...`).

### On Linux (`src/RembrandtGfx/Makefile`)

See upstream `src/RembrandtGfx/Makefile` (requires `cctools` `ld64`, `MacKernelSDK`, `Lilu`, and `/usr/lib/firmware/amdgpu/yellow_carp_*.bin` or Raphael/Rembrandt firmware blobs via `FWSRC=...`).

## Legal & License

- This repository contains only original source code and patches—no Apple binaries/kexts, no AMD firmware blobs, no VBIOS dumps, and no SMBIOS serials.
- Original upstream project and license: [caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh](https://github.com/caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh) — GPL-2.0 (`LICENSE`), subprojects retain their upstream licenses (`src/VoodooI2C-rmb`, `src/VoodooPS2Keyboard-rmb`, `src/BrightnessKeys-rmb`).
