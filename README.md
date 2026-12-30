# raphael-610m-gfx

macOS graphics/display Lilu plugin (`RembrandtGfx`) ported for **AMD Raphael Radeon 610M (`1002:164e`, GC 10.3.6 / 2-CU RDNA 2)** iGPUs.

Forked from [caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh](https://github.com/caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh) (which ported Apple's Navi 23 driver stack to Rembrandt / Radeon 680M), with additional 2-CU Raphael fixes inspired by RLuf's 610M patches and `wzh4869/Radeon-680M-Hackintosh`.

> [!CAUTION]
> **`v0.1.0-alpha` 存在严重 Bug（请勿使用） / `v0.1.0-alpha` has severe bugs — DO NOT USE**
>
> `v0.1.0-alpha` suffers from `collect_stb` 40 s `WindowServer` watchdog deadlocks (gray screen), `MacBookPro16,1` `displaypolicyd` GMUX boot black screens, 2-CU `GE_PC_ALLOC` System Settings freezes / `?` icons, and missing low-VRAM fallback. Please upgrade directly to **`v1.0.0`**!

Tested on:
- **Laptop**: Lenovo ThinkBook 16p 2025 G6 ADR (AMD Ryzen 9 8945HX)
- **iGPU**: AMD Radeon 610M (`1002:164e`, spoofed as `0x73ff` RX 6600, Metal 3)
- **dGPU**: NVIDIA GeForce RTX 5060 Laptop GPU (`10de:2d59`, NullMoth 3.1 / 3.4.1, Metal 4)
- **OS**: macOS 26.7.5 (`25G450`, OpenCore `MacBookPro16,1`)
- **Full EFI & User Guide**: [Yangcheng811/ThinkBook-16p-2025-G6-ADR-Hackintosh (`igpu-610m-rembrandtgfx`)](https://github.com/Yangcheng811/ThinkBook-16p-2025-G6-ADR-Hackintosh/tree/igpu-610m-rembrandtgfx)

## Release `v1.2.1` Highlights (New!)
- **Pooled GTT Overflow v2.5 — Eliminates Residual Dock / App Icon Corruption (`rmbgttcpuzero=1` + `rmbgttprunemaps=2`, enabled by default)**:
  - **Synchronous CPU Zero + Cache Flush on Pool Hit (`rmbgttcpuzero=1`)**: Root-caused rare residual Dock icon corruption in `v1.2.0` (where CPU-access paths like `lockForCPUAccess` / `addToAperture` / `prepareInTaskWithOption` bypassed `prepare()->zeroVidMemory()`, leaving hundreds of dirty pooled `IOAccelSysMemory` hits unzeroed and racing with async `SDMA0_PAGE` `doMemset`). Now synchronously clears pooled `IOAccelSysMemory` via `IOBufferMemoryDescriptor::getBytesNoCopy()` + `IOAccelSysMemory::flushProcessorCacheForOut()` right after `accel+0xb60` `getMemory()` (`testAllEvent() == true`), clearing `needsZero` immediately and eliminating async `SDMA0_PAGE` zeroing storms;
  - **Orphaned GPU Mapping Pruning (`rmbgttprunemaps=2`)**: Disassembly of `IOAccelMemory::createMappingInTaskAtAddressLength` confirmed stale orphaned GPU mappings could be blindly reused when `res+0x108` bit 3 is 0 (skipping `AMDAccelMemoryMap::matchOptionBits`). Calling native `IOAccelMemory::pruneOrphanedMappings()` on every pool hit guarantees a fresh `IOAccelMemoryMap` / GPU VA / AMD PTE while keeping wired RAM pooling intact — cutting `gartUsedBytes` in half (`842.8 MB` → `338.5 MB / 6.0 GB`);
  - **Bare-metal verified on 512 MB BIOS UMA (macOS 26.7.5 `25G450`)**: **`pool_hits == cpu_zeroes == maps_pruned` (`26,735 / 26,735`, 0 gap, 0 fails)**, `vramFreeBytes = 305.2 MB / 512 MB`, `alloclarge_fails = 0`, `vramEvictionWaitTime = 0`, `Swap = 0.00M`, 93% SysMem reuse rate, 0 `gpuRestart`, and 100% clean Dock & Apps icons.

## Release `v1.2.0` Highlights
- **Pooled GTT Overflow v2 (`rmbgttoverflow=3`) — Breaks Through the 512 MB BIOS UMA Wall**:
  - Hooks `IOAccelResource2::allocMemory` strictly for the 610M accelerator (`res+0x18 == gAmdAccel`, zero impact on RTX 5060) to route eligible `0x40` textures and non-scanout `0xc0` App `IOSurface`s into Apple's native O(1) `orphanedReusableSysMemoryPool` (`accel+0xb60`), strictly aligned with native `opts=0x363`/`0x33`, `wire=true`, and `accel->0x380` event merging;
  - Protects active `AMDAccelDisplayPipe` scanout framebuffers via `AMDHWDisplay::getDisplayPipeTransactionFlip`;
  - Adds `wrapZeroVidMemory` hooking `AMDRadeonX6000_AMDAccelResource::zeroVidMemory` to issue AMD hardware DMA/UBM `doFill` zeroing on pooled `IOAccelSysMemory` (native `zeroVidMemory` skips non-VRAM allocations, which previously left stale icon textures in Apps/Spotlight) while preserving `mem+0x140` event fields (live kill-switch `debug.rmb_gtt_gpuzero=0`).
  - **Bare-metal verified on 512 MB BIOS UMA (macOS 26.7.5 `25G450`)**: `vramFreeBytes` jumps from **`2.16 MB` to `305.2 MB`** (60% free), `debug.rmb_alloclarge_fails = 0` (down from 100k–1M+), `vramEvictionWaitTime = 0`, `Swap = 0`, 86% pool hit rate (95% SysMem reuse), zero icon corruption, zero `gpuRestart`, and zero `WindowServer` WATCHDOG timeouts.

## Release `v1.1.0` Highlights
- **Pure-EFI minimum brightness blackout fix for CSOT `MNG007DA6-2` (`0e77:1659`)** (`display.cpp`, opt-in `-rmbprobefloor`): Root-caused 0-step blackout (backlight lit, pixels dimmed to black) to `CoreDisplay` writing `brightness-probe = 0` → `linear-brightness-probe = 6590` → normalized `0` → `SetLinearBrightness(0)`. Clamps `brightness-probe` `0 -> 1` (`7405` → `0.013826` visible dim floor) strictly for panel `0e77:1659` only while `Otg0Control` & `Dp0VidStream` are active and no power-off is pending — zero interference with display sleep/DPMS/shutdown and zero user-space daemons needed. Exposes read-only telemetry sysctls (`debug.rmb_blp_*`) and optional `-rmbprobelog`.
- **SMU 13.0.5 `GFXCLK` floor & live telemetry** (`smu.cpp`, boot-arg `rmbmingfxclk=1600`): Adds `PPSMC_MSG_GetGfxclkFrequency` / `SetSoftMinGfxclk` / `SetHardMinGfxClk` (`debug.rmb_gfxclk`, `debug.rmb_min_gfxclk`, `debug.rmb_hardmin_gfxclk`) and boot-time `rmbmingfxclk=<400..2200>` to prevent idle `600 MHz` ramp-up lag and make desktop interaction noticeably smoother on small-UMA systems.
- **Small-UMA VRAM/GART diagnostics & opt-in GTT overflow hook** (`probe.cpp`, `kern_start.cpp`): Exposes live `debug.rmb_alloclow_*` / `debug.rmb_alloclarge_*` counters and installs an off-by-default (`debug.rmb_gttoverflow=0`) `IOAccelResource2::allocMemory` GTT overflow experiment (`rmbgttoverflow=1|2` or `sysctl`, strictly scoped to 610M non-scanout `canFallback` resources) for ongoing 512 MB / 1 GB UMA research.

## Release `v1.0.0` Highlights

### Working
- **Radeon 610M bring-up & Metal 3 acceleration**: `AMDRadeonX6000` + `AMDRadeonX6000Framebuffer` + `HWLibs` run on Raphael via IP discovery normalization (`NBIO 7.3 -> 7.2`, `SMUIO 13.0.10 -> 13.0.1`, `MMHUB 2.4 -> 2.3`, `ATHUB 2.4.1 -> 2.4.0`, `UMC 9.5 -> 8.11`, `SDMA 5.2.6 -> 5.2.3`, `GC 10.3.6 -> 10.3.3`, `VCN 3.1.2 -> 3.1.1`, `DCN 3.1.5 -> 3.1.2`), `UTCL2` bypass skip, CPU-side GART copy replacement for PIO `CP_DMA`, PowerPlay clock fallback, and scanout DCC disable.
- **Native 240 Hz + ProMotion (60–240 Hz VRR) via eDP DSC**: Enables eDP Display Stream Compression (`DSC`) and PMFW `dispclk` boost for high-refresh internal panels.
- **`MacBookPro16,1` `displaypolicyd` GMUX bypass** (`umdpatch.cpp`, opt-out `-rmbnodpdpatch`): Bypasses `/usr/libexec/displaypolicyd`'s GMUX board-id table lookup at runtime (`cs_validate_page/range`) so `MacBookPro16,1` SMBIOS boots cleanly without backlight-on black screen while keeping native Battery Low Power Mode and 240 Hz ProMotion working.
- **2-CU `GE_PC_ALLOC 0x3ff -> 0x7e` fix for both Metal & OpenGL** (`umdpatch.cpp`, opt-out `-rmbnopcalloc7e`): Disables parameter-cache oversubscription in both `AMDRadeonX6000MTLDriver` (`amdMtl_GFX10_InitStaticHwRegs`) and `AMDRadeonX6000GLDriver` (`_glrAMD_GFX10_InitGfxHwRegs`), eliminating 2-CU wave-launch hangs, desktop freezes, and `?` icons in System Settings.
- **`alloclow / allocboth` VRAM allocation fallback** (`probe.cpp`, opt-out `-rmbnoalloclow`, low-only `-rmballoclowonly`): Ported from `wzh4869/Radeon-680M-Hackintosh` with version-independent symbol resolution; retries failed `AMDHWMemory::allocateLargeBlocks` calls from `AMDAccelVidMemory::allocPhysical()` across the combined full VRAM range (including lower 256 MB BAR0), drastically reducing small-UMA allocation stalls.
- **Native Dual-GPU display in About This Mac** (`umdpatch.cpp`, opt-out `-rmbnoaboutdualgpu`): Zero-disk-modification `cs_validate_page/range` patch for `System Information.app` and `AboutExtension.appex` (`-[SPInfoDisplayList init]`), allowing macOS to natively display both the primary iGPU (`AMD Radeon 610M`) and the headless discrete GPU (`NVIDIA GeForce RTX 5060 Laptop GPU`) in **About This Mac** and **System Settings → General → About**.
- **`collect_stb` 40 s `WindowServer` watchdog deadlock fix** (`probe.cpp`, opt-out `-rmballowstb`): Prevents unmatched Raphael STB register polling from locking `AMDRadeonX6000_AMDAccelEventMachine`.
- **SMU 13.0.5 & VBIOSSMC SMN mailboxes**: Indirect SMN mailbox access (`PCIE_INDEX2` / `PCIE_DATA2`) plus `DisallowZstatesEntry`.
- **Dual-GPU coexistence with RTX 5060 (NullMoth 3.1 / 3.4.1)**: Marks 610M `isLowPower = true` (opt-out `-rmbnoigpulowpower`) and NullMoth `NVAccel` `isRemovable = true` so Metal workloads prefer the 8 GB RTX 5060 while `WindowServer` drives the built-in eDP display on 610M.

### Known Hardware / Platform Limitations
1. **Small UMA VRAM + 2-CU shader budget**: `WindowServer` on macOS must run on the GPU physically wired to the built-in display (610M in Hybrid mode). Enabling **`rmbgttoverflow=3`** together with **`rmbmingfxclk=1600`** breaks through the 512 MB–1 GB BIOS UMA wall via the 6 GB GART pool (`vramFreeBytes > 300 MB`, `alloclarge_fails = 0`, smooth multi-window animations); for extreme 240 Hz multi-window/live-wallpaper loads, 610M's 2-CU shader budget still favors static wallpapers or BIOS **Discrete GPU Direct** mode.
2. **Full ACPI S3 sleep**: Lenovo ThinkBook 16p G6 ADR BIOS only exposes S0ix Modern Standby (no ACPI S3); keep sleep-bypass boot-args (`-rmbnosleep -rmbnodispsleep -rmbnousb4sleep -rmbnohalt -rmbnomode2`) and use Display Sleep only.

## Useful Boot Arguments
- `-rmbprobefloor`: Enable pure-EFI minimum-brightness dim floor (`0 -> 1`) for CSOT `0e77:1659` panels so dragging brightness to 0 stays dimly visible instead of turning pixels black (debug log: `-rmbprobelog`).
- `rmbmingfxclk=1600`: Set SMU 13.0.5 soft minimum `GFXCLK` (`400..2200` MHz) at boot to eliminate 600 MHz clock-ramp stutter (`sysctl debug.rmb_gfxclk` / `debug.rmb_min_gfxclk`).
- `rmbgttoverflow=0|1|2|3`: Pooled GTT overflow routing via `IOAccelResource2::allocMemory` + `orphanedReusableSysMemoryPool` + synchronous CPU zero/flush (`rmbgttcpuzero=1`) & orphaned GPU map pruning (`rmbgttprunemaps=2`) (`3` recommended on 512 MB–1 GB UMA; live tunable via `sysctl debug.rmb_gttoverflow`, `debug.rmb_gtt_cpuzero`, `debug.rmb_gtt_prunemaps`).
- `-rmbnodisklog`: Disable `/private/var/log/rmb-msgbuf.log` periodic kernel `fsync` logging (recommended for daily use).
- `-rmbnoaboutdualgpu`: Disable the About This Mac dual-GPU display patch.
- `-rmbnoalloclow` / `-rmballoclowonly`: Disable or restrict the `alloclow` VRAM retry fallback.
- `-rmbnodpdpatch`: Disable the `displaypolicyd` GMUX bypass patch.
- `-rmbnopcalloc7e`: Disable the 2-CU `GE_PC_ALLOC` Metal/GL patch.
- `-rmbnoigpulowpower`: Disable marking 610M as `isLowPower = true`.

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

## Contributors

- **[@Yangcheng811](https://github.com/Yangcheng811)** — Raphael 610M port, ThinkBook 16p 2025 (G6 ADR / `21U0`) bare-metal testing & maintenance
- **Google Antigravity (Gemini)** — Driver porting, dual-GPU bring-up, SMU/VRAM engineering & release maintenance
- **OpenAI Codex** — `CoreDisplay` / `AppleBacklight` reverse-engineering and the CSOT `0e77:1659` pure-EFI minimum-brightness floor patch (`-rmbprobefloor`)

## Legal & License

- This repository contains only original source code and patches—no Apple binaries/kexts, no AMD firmware blobs, no VBIOS dumps, and no SMBIOS serials.
- Original upstream project and license: [caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh](https://github.com/caoshiyuan0211-blip/winmax2-2022-6800u-hackintosh) — GPL-2.0 (`LICENSE`), subprojects retain their upstream licenses (`src/VoodooI2C-rmb`, `src/VoodooPS2Keyboard-rmb`, `src/BrightnessKeys-rmb`).
