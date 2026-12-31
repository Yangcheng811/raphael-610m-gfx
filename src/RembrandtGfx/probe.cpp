//
//  VRAM probes. The accelerator's VRAM heap comes up empty on the 680M ("Failed to allocate ...
//  0 free memory remaining"), so log what the framebuffer and AMDHWMemory derive VRAM from.
//

#include "rmb.hpp"
#include <IOKit/IOBufferMemoryDescriptor.h>
#include <IOKit/IOLib.h>
#include <IOKit/IORegistryEntry.h>
#include <libkern/c++/OSObject.h>
#include <libkern/c++/OSString.h>
#include <libkern/sysctl.h>
#include <pexpert/pexpert.h>
#include <string.h>
#include <sys/proc.h>
#include <sys/sysctl.h>
extern "C" unsigned int ml_phys_read_64(addr64_t paddr64);

volatile bool gKiqSleepSkip;

namespace {

mach_vm_address_t orgPopulateMemorySize, orgHWMemInit, orgInitVRAMInfo, orgEnableAllocations,
	orgSetReservedVRAMOffset, orgUpdateHWInfoClocks, orgShouldAllocScanoutDcc, orgCollectStb, orgSdmaReset, orgResetHardware, orgPageOnOff, orgDoStretch, orgDoClear, orgDoExpand,
	orgAccelSubmitCommands, orgAllocateLargeBlocks, gAllocateNonContiguousByType, gAllocPhysicalStart, gAllocPhysicalEnd,
	orgIOAccelAllocMemory, gSysMemWithOptions, gSysMemFlushCache, gPruneOrphanedMaps, orgGetDisplayFlip, orgZeroVidMemory,
	gTotalFreeMemFn, orgPopulateAccelConfig, orgTotalTextureMemory, orgSetDriverBundleNames,
	orgCopyPropertyCStr, orgCopyPropertySym;
volatile uint64_t gAmdAccel, gHwMem, gHwMemInitFree, gOrigConfigVram;
int gGttOverflow, gGttMinKb = 64, gGttWsDisp, gGttWsVram = 1, gGttWsCapMb = 180, gGttPool = 1,
	gGttMapReuse = 1, gGttKeepBacking = 0, gGttCpuZero = 1, gGttPruneMaps = 2, gGttGpuZero = 0,
	gGttOpts = 0x363, gGttWire = 1, gWorkingSetMb = 0, gQcShimWanted = 0, gQcShimApplied = 0,
	gGttHooked, gGttFlipHooked, gGttZeroHooked;
uint32_t gGttRouted, gGttRoutedMb, gGttRoutedC0, gGttRoutedDisp;
uint32_t gGttPoolHits, gGttPoolMisses;
uint32_t gGttSkipped, gGttSkipDisp, gGttSkipNoFb, gGttSkipSmall, gGttSkipWs, gGttSkipWsVram, gGttSkipBack, gGttNeedZero;
uint32_t gGttCpuZeroes, gGttCpuZeroFails, gGttMapsPruned;
uint32_t gGttGpuZeroes, gGttZeroSkip;
uint32_t gGttFails, gGttFlipRejected, gQcShimWsHits;
uint32_t gScanoutW[4], gScanoutH[4], gScanoutSeen, gScanoutPipe0WH;
uint64_t gGttRoutedBytes;

inline uint64_t vramFreeBytesNow() {
	uint64_t hm = __atomic_load_n(&gHwMem, __ATOMIC_ACQUIRE);
	if (!hm || !gTotalFreeMemFn)
		return 0;
	return reinterpret_cast<uint64_t (*)(uint64_t)>(gTotalFreeMemFn)(hm);
}

inline uint64_t vramUsedBytesNow(uint64_t freeB) {
	uint64_t initFree = __atomic_load_n(&gHwMemInitFree, __ATOMIC_ACQUIRE);
	return (initFree > freeB) ? (initFree - freeB) : 0;
}

int sysctlVramFreeMb(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
	uint64_t freeB = vramFreeBytesNow();
	int mb = static_cast<int>(freeB >> 20);
	return sysctl_handle_int(oidp, &mb, 0, req);
}

int sysctlVramUsedMb(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
	uint64_t freeB = vramFreeBytesNow();
	int mb = static_cast<int>(vramUsedBytesNow(freeB) >> 20);
	return sysctl_handle_int(oidp, &mb, 0, req);
}

int sysctlWorkingSet(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
	int val = __atomic_load_n(&gWorkingSetMb, __ATOMIC_RELAXED);
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr)
		return err;
	if (val < 0) val = 0;
	if (val > 0 && val < 512) val = 512;
	if (val > 8192) val = 8192;
	__atomic_store_n(&gWorkingSetMb, val, __ATOMIC_RELAXED);
	uint64_t accel = __atomic_load_n(&gAmdAccel, __ATOMIC_ACQUIRE);
	uint64_t orig = __atomic_load_n(&gOrigConfigVram, __ATOMIC_ACQUIRE);
	if (accel && orig) {
		uint64_t bytes = val > 0 ? (static_cast<uint64_t>(val) << 20) : orig;
		*reinterpret_cast<uint64_t *>(accel + 0xca8) = bytes;
		LOG("workingset: live accel+0xca8 -> %llu MB", bytes >> 20);
	}
	return 0;
}

SYSCTL_INT(_debug, OID_AUTO, rmb_gttoverflow, CTLFLAG_RW | CTLFLAG_KERN, &gGttOverflow, 0,
	"RembrandtGfx small-UMA pooled GTT overflow (0=off, 1=0x40, 2=0x40+0xc0, 3=+app displayable IOSurface)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_min_kb, CTLFLAG_RW | CTLFLAG_KERN, &gGttMinKb, 0,
	"RembrandtGfx GTT overflow min resource size in KB (default 64)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_ws_disp, CTLFLAG_RW | CTLFLAG_KERN, &gGttWsDisp, 0,
	"RembrandtGfx mode 3: 0=keep all WindowServer displayable in VRAM, 1=only keep scanout-sized WS surfaces");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_ws_vram, CTLFLAG_RW | CTLFLAG_KERN, &gGttWsVram, 0,
	"RembrandtGfx WS VRAM fast-path: 1=keep WindowServer !isDisp surfaces in VRAM below cap (credit: Game-5040)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_ws_cap_mb, CTLFLAG_RW | CTLFLAG_KERN, &gGttWsCapMb, 0,
	"RembrandtGfx WS VRAM fast-path live VRAM cap in MB (default 180, range 64..448)");
SYSCTL_PROC(_debug, OID_AUTO, rmb_vram_free_mb, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_KERN,
	nullptr, 0, sysctlVramFreeMb, "I", "RembrandtGfx live AMDHWMemory free VRAM (MB)");
SYSCTL_PROC(_debug, OID_AUTO, rmb_vram_used_mb, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_KERN,
	nullptr, 0, sysctlVramUsedMb, "I", "RembrandtGfx live AMDHWMemory used VRAM (MB)");
SYSCTL_PROC(_debug, OID_AUTO, rmb_workingset_mb, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_KERN,
	nullptr, 0, sysctlWorkingSet, "I", "RembrandtGfx Metal working-set budget in MB (0=stock, 512..8192)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_qcshim_hits, CTLFLAG_RD | CTLFLAG_KERN, &gQcShimWsHits, 0,
	"RembrandtGfx per-process WindowServer AMD610MShim redirects");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_pool, CTLFLAG_RW | CTLFLAG_KERN, &gGttPool, 0,
	"RembrandtGfx GTT overflow: 1=reuse orphanedReusableSysMemoryPool (accel+0xb60), 0=fresh SysMem");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_mapreuse, CTLFLAG_RW | CTLFLAG_KERN, &gGttMapReuse, 0,
	"RembrandtGfx GTT overflow: 1=keep orphaned GPU mappings (setFlags 1|2), 0=setFlags 1 only");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_keepback, CTLFLAG_RW | CTLFLAG_KERN, &gGttKeepBacking, 0,
	"RembrandtGfx GTT overflow: 1=keep resources with existing res+0x80 backing on native VRAM path");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_cpuzero, CTLFLAG_RW | CTLFLAG_KERN, &gGttCpuZero, 0,
	"RembrandtGfx GTT overflow: 1=synchronously CPU-zero+flush reused pooled SysMemory on pool hit (default 1)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_prune_maps, CTLFLAG_RW | CTLFLAG_KERN, &gGttPruneMaps, 0,
	"RembrandtGfx GTT overflow: prune orphaned GPU maps on pool hit (0=keep, 1=on option mismatch, 2=always)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_gpuzero, CTLFLAG_RW | CTLFLAG_KERN, &gGttGpuZero, 0,
	"RembrandtGfx GTT overflow: 1=GPU-clear reused pooled SysMemory in zeroVidMemory (legacy fallback when cpuzero=0)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_opts, CTLFLAG_RW | CTLFLAG_KERN, &gGttOpts, 0,
	"RembrandtGfx GTT overflow IOAccelSysMemory options (default 0x363 matching native allocMemory)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_wire, CTLFLAG_RW | CTLFLAG_KERN, &gGttWire, 0,
	"RembrandtGfx GTT overflow IOAccelSysMemory::withOptions wireNow flag (default 1)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_hooked, CTLFLAG_RD | CTLFLAG_KERN, &gGttHooked, 0,
	"RembrandtGfx IOAccelResource2::allocMemory hook installed (0/1)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_flip_hooked, CTLFLAG_RD | CTLFLAG_KERN, &gGttFlipHooked, 0,
	"RembrandtGfx AMDHWDisplay::getDisplayPipeTransactionFlip guard installed (0/1)");
SYSCTL_INT(_debug, OID_AUTO, rmb_gtt_zero_hooked, CTLFLAG_RD | CTLFLAG_KERN, &gGttZeroHooked, 0,
	"RembrandtGfx AMDAccelResource::zeroVidMemory SysMemory-clear hook installed (0/1)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_routed, CTLFLAG_RD | CTLFLAG_KERN, &gGttRouted, 0,
	"RembrandtGfx resources routed to pooled GTT SysMemory");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_routed_mb, CTLFLAG_RD | CTLFLAG_KERN, &gGttRoutedMb, 0,
	"RembrandtGfx cumulative MB routed to pooled GTT SysMemory");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_routed_c0, CTLFLAG_RD | CTLFLAG_KERN, &gGttRoutedC0, 0,
	"RembrandtGfx 0xc0 IOSurface resources routed to GTT");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_routed_disp, CTLFLAG_RD | CTLFLAG_KERN, &gGttRoutedDisp, 0,
	"RembrandtGfx displayable App IOSurface resources routed to GTT");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_pool_hits, CTLFLAG_RD | CTLFLAG_KERN, &gGttPoolHits, 0,
	"RembrandtGfx orphanedReusableSysMemoryPool O(1) reuse hits");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_pool_misses, CTLFLAG_RD | CTLFLAG_KERN, &gGttPoolMisses, 0,
	"RembrandtGfx orphanedReusableSysMemoryPool misses (new SysMem allocations)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skipped, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipped, 0,
	"RembrandtGfx resources kept in VRAM carve-out");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skip_disp, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipDisp, 0,
	"RembrandtGfx skipped: displayable surface (res+0x1b8 & 0x20)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skip_nofb, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipNoFb, 0,
	"RembrandtGfx skipped: non-fallback resource (!(res+0xe & 1))");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skip_small, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipSmall, 0,
	"RembrandtGfx skipped: below rmb_gtt_min_kb");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skip_ws, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipWs, 0,
	"RembrandtGfx skipped: protected WindowServer scanout surface");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skip_ws_vram, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipWsVram, 0,
	"RembrandtGfx skipped: WindowServer !isDisp surface kept in VRAM fast-path");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_skip_back, CTLFLAG_RD | CTLFLAG_KERN, &gGttSkipBack, 0,
	"RembrandtGfx skipped: resource with existing res+0x80 backing memory");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_need_zero, CTLFLAG_RD | CTLFLAG_KERN, &gGttNeedZero, 0,
	"RembrandtGfx routed resources that had needsZero (res+0xf & 0x8) set");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_cpu_zeroes, CTLFLAG_RD | CTLFLAG_KERN, &gGttCpuZeroes, 0,
	"RembrandtGfx reused pooled GTT SysMemory resources synchronously CPU-zeroed+flushed on pool hit");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_cpu_zero_fails, CTLFLAG_RD | CTLFLAG_KERN, &gGttCpuZeroFails, 0,
	"RembrandtGfx synchronous CPU-zero failures (fell back to fresh SysMemory)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_maps_pruned, CTLFLAG_RD | CTLFLAG_KERN, &gGttMapsPruned, 0,
	"RembrandtGfx pool hits whose orphaned GPU mappings were pruned for fresh PTEs");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_gpu_zeroes, CTLFLAG_RD | CTLFLAG_KERN, &gGttGpuZeroes, 0,
	"RembrandtGfx reused pooled GTT SysMemory resources GPU-cleared via zeroVidMemory");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_zero_skip, CTLFLAG_RD | CTLFLAG_KERN, &gGttZeroSkip, 0,
	"RembrandtGfx reused pooled GTT SysMemory zeroVidMemory calls skipped (unmapped/unwired)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_fails, CTLFLAG_RD | CTLFLAG_KERN, &gGttFails, 0,
	"RembrandtGfx pooled GTT allocation failures (fell back to VRAM)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_flip_rej, CTLFLAG_RD | CTLFLAG_KERN, &gGttFlipRejected, 0,
	"RembrandtGfx DisplayPipe flips rejected for GTT surfaces (composited cleanly into VRAM FB)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_gtt_scanout_wh, CTLFLAG_RD | CTLFLAG_KERN, &gScanoutPipe0WH, 0,
	"RembrandtGfx pipe 0 recorded scanout (width<<16 | height)");

using FnIOAccelAllocMemory = bool (*)(uint64_t, uint64_t);
using FnSysMemWithOptions = uint64_t (*)(uint64_t, uint64_t, uint64_t, uint64_t, uint32_t, uint64_t, bool);
using FnVoid1 = void (*)(uint64_t);
using FnGetDisplayFlip = bool (*)(uint64_t, uint32_t, uint64_t, uint64_t, uint32_t, uint64_t, uint64_t, uint64_t, uint64_t);
using FnZeroVidMemory = void (*)(uint64_t, uint64_t, uint64_t);

// Synchronously zero an IOAccelSysMemory's wired backing pages on the CPU and flush the
// processor cache for GPU visibility. Called immediately on pool hit inside allocMemory() —
// after IOAccelOrphanedMemoryPool::getMemory() has verified testAllEvent() == true — so no
// consumer (GPU prepare(), CPU lockForCPUAccess/addToAperture, pageon/pageoff, or aliased
// resource views) can ever observe stale pixels from the previous owner.
bool zeroSysMemCPU(uint64_t mem, uint64_t len) {
	auto *md = *reinterpret_cast<IOMemoryDescriptor **>(mem + 0xd0);
	if (!md || !len)
		return false;
	if (auto *bmd = OSDynamicCast(IOBufferMemoryDescriptor, md)) {
		void *buf = bmd->getBytesNoCopy();
		if (buf && bmd->getLength() >= len) {
			bzero(buf, len);
			if (gSysMemFlushCache)
				reinterpret_cast<FnVoid1>(gSysMemFlushCache)(mem);
			else
				__asm__ volatile("mfence" ::: "memory");
			return true;
		}
	}
	IOMemoryMap *km = md->map();
	if (!km)
		return false;
	IOVirtualAddress va = km->getVirtualAddress();
	bool ok = false;
	if (va && km->getLength() >= len) {
		bzero(reinterpret_cast<void *>(va), len);
		if (gSysMemFlushCache)
			reinterpret_cast<FnVoid1>(gSysMemFlushCache)(mem);
		else
			__asm__ volatile("mfence" ::: "memory");
		ok = true;
	}
	km->release();
	return ok;
}

void maybePruneOrphanedMaps(uint64_t mem, uint64_t res, uint32_t reqAlign) {
	if (!gPruneOrphanedMaps)
		return;
	int pruneMode = __atomic_load_n(&gGttPruneMaps, __ATOMIC_RELAXED);
	if (pruneMode <= 0)
		return;
	int16_t numMaps = *reinterpret_cast<int16_t *>(mem + 0x5a);
	if (numMaps <= 0)
		return;
	bool shouldPrune = (pruneMode >= 2);
	if (!shouldPrune) {
		auto **maps = *reinterpret_cast<uint64_t ***>(mem + 0x50);
		uint32_t resOpts = *reinterpret_cast<uint32_t *>(res + 0x108);
		for (int16_t i = 0; maps && i < numMaps; i++) {
			uint64_t map = reinterpret_cast<uint64_t>(maps[i]);
			if (!map)
				continue;
			uint64_t mapAlign = *reinterpret_cast<uint64_t *>(map + 0x80);
			auto mapVt = *reinterpret_cast<void ***>(map);
			auto matchOpts = reinterpret_cast<bool (*)(uint64_t, uint32_t)>(mapVt[0x120 / sizeof(void *)]);
			if (mapAlign < reqAlign || !matchOpts(map, resOpts)) {
				shouldPrune = true;
				break;
			}
		}
	}
	if (shouldPrune) {
		reinterpret_cast<FnVoid1>(gPruneOrphanedMaps)(mem);
		__atomic_add_fetch(&gGttMapsPruned, 1, __ATOMIC_RELAXED);
	}
}

// AMDRadeonX6000_AMDAccelResource::zeroVidMemory skips GPU zero-fill whenever map+0x10 bit 0x10
// (isVidMem) is clear, assuming SysMemory always comes fresh from XNU VM. When a pooled GTT
// SysMemory object is reused from accel+0xb60 (res+0xe & 0x4), leaving it unzeroed leaks stale
// contents from the previous owner (e.g. duplicated app icons in macOS 26 Spotlight/Apps).
// Temporarily expose bit 0x10 on the prepared map so AMD's hardware DMA/UBM fill clears it on GPU
// and merges the completion event into res+0x38 & map+0x38, while preserving mem+0x140 (which
// zeroVidMemory writes assuming IOAccelVidMemory, but sits inside IOAccelSysMemory's mem+0x108 event).
void wrapZeroVidMemory(uint64_t res, uint64_t event, uint64_t traceId) {
	if (__atomic_load_n(&gGttGpuZero, __ATOMIC_RELAXED) != 0 && res) {
		uint64_t amdAccel = __atomic_load_n(&gAmdAccel, __ATOMIC_ACQUIRE);
		if (amdAccel && *reinterpret_cast<uint64_t *>(res + 0x18) == amdAccel &&
		    (*reinterpret_cast<uint8_t *>(res + 0xe) & 0x4u) != 0) {
			uint64_t mem = *reinterpret_cast<uint64_t *>(res + 0x88);
			uint64_t map = *reinterpret_cast<uint64_t *>(res + 0x40);
			if (mem && !(*reinterpret_cast<uint8_t *>(mem + 0xc) & 0x4u)) {
				if (map && (*reinterpret_cast<uint8_t *>(mem + 0xc) & 0x2u) &&
				    !(*reinterpret_cast<uint8_t *>(map + 0x10) & 0x10u)) {
					uint64_t saved140 = *reinterpret_cast<uint64_t *>(mem + 0x140);
					*reinterpret_cast<uint8_t *>(map + 0x10) |= 0x10u;
					reinterpret_cast<FnZeroVidMemory>(orgZeroVidMemory)(res, event, traceId);
					*reinterpret_cast<uint8_t *>(map + 0x10) &= static_cast<uint8_t>(~0x10u);
					*reinterpret_cast<uint64_t *>(mem + 0x140) = saved140;
					__atomic_add_fetch(&gGttGpuZeroes, 1, __ATOMIC_RELAXED);
					return;
				}
				__atomic_add_fetch(&gGttZeroSkip, 1, __ATOMIC_RELAXED);
			}
		}
	}
	reinterpret_cast<FnZeroVidMemory>(orgZeroVidMemory)(res, event, traceId);
}

// Hardware scanout safety guard on AMDRadeonX6000_AMDHWDisplay::getDisplayPipeTransactionFlip:
// 1. Record live scanout dimensions (w, h) per display pipe so GTT overflow mode 3 always protects
//    active scanout framebuffers across internal eDP and external monitors.
// 2. Reject any direct-to-display flip whose backing memory is IOAccelSysMemory (not IOAccelVidMemory,
//    mem+0xc & 4 == 0). WindowServer's validateTransaction() then sees kIOReturnUnsupported and
//    seamlessly composites that surface into its VRAM scanout swapchain.
bool wrapGetDisplayFlip(uint64_t self, uint32_t pipe, uint64_t res, uint64_t res2, uint32_t swapInt,
	uint64_t flipOut, uint64_t commit, uint64_t rot1, uint64_t rot2) {
	if (res) {
		uint16_t w = *reinterpret_cast<uint16_t *>(res + 0xb0);
		uint16_t h = *reinterpret_cast<uint16_t *>(res + 0xb2);
		if (pipe < 4 && w >= 640 && h >= 480) {
			__atomic_store_n(&gScanoutW[pipe], w, __ATOMIC_RELAXED);
			__atomic_store_n(&gScanoutH[pipe], h, __ATOMIC_RELAXED);
			__atomic_store_n(&gScanoutSeen, 1u, __ATOMIC_RELEASE);
			if (pipe == 0)
				__atomic_store_n(&gScanoutPipe0WH, (static_cast<uint32_t>(w) << 16) | h, __ATOMIC_RELAXED);
		}
		uint64_t mem = *reinterpret_cast<uint64_t *>(res + 0x88);
		if (!mem || !(*reinterpret_cast<uint8_t *>(mem + 0xc) & 0x4)) {
			__atomic_add_fetch(&gGttFlipRejected, 1, __ATOMIC_RELAXED);
			return false;
		}
	}
	if (res2) {
		uint64_t mem2 = *reinterpret_cast<uint64_t *>(res2 + 0x88);
		if (!mem2 || !(*reinterpret_cast<uint8_t *>(mem2 + 0xc) & 0x4)) {
			__atomic_add_fetch(&gGttFlipRejected, 1, __ATOMIC_RELAXED);
			return false;
		}
	}
	return reinterpret_cast<FnGetDisplayFlip>(orgGetDisplayFlip)(
		self, pipe, res, res2, swapInt, flipOut, commit, rot1, rot2);
}

bool isRecordedScanoutSize(uint16_t w, uint16_t h) {
	if (w >= 2560 && h >= 1440)
		return true;
	for (int i = 0; i < 4; i++) {
		uint32_t sw = __atomic_load_n(&gScanoutW[i], __ATOMIC_RELAXED);
		uint32_t sh = __atomic_load_n(&gScanoutH[i], __ATOMIC_RELAXED);
		if (sw && sh && sw == w && sh == h)
			return true;
	}
	return false;
}

// Allocate pooled IOAccelSysMemory directly from IOGraphicsAccelerator2::orphanedReusableSysMemoryPool
// (accel+0xb60) on hit, or create reusable SysMemory via IOAccelSysMemory::withOptions matching
// Apple's native IOAccelResource2::allocMemory (0x14b889f2..0x14b88b76): opts=0x363 (or 0x33 when
// res+0xc bit 30 is set), wireNow=true, and event-machine merge on new allocations (0x14b88aaf..b04).
bool allocPooledGttSysMem(uint64_t accel, uint64_t res, uint64_t shared, uint64_t sz) {
	uint64_t alignedSize = (sz + 0xfffULL) & ~0xfffULL;
	if (!alignedSize || !gSysMemWithOptions)
		return false;
	// Match Apple's IOAccelResource2::allocMemory locking rule: only touch the accelerator's
	// orphanedReusableSysMemoryPool (accel+0xb60) when shared != 0 (new_resource holds accel->0x88
	// mutex) and bit 30 of res+0xc is clear. For shared == 0 (long-lived IOSurface DeviceCache),
	// allocate non-pooled SysMemory directly to avoid any lock race with DisplayPipeTransaction.
	uint32_t resFlags0c = *reinterpret_cast<uint32_t *>(res + 0xc);
	bool bit30 = (resFlags0c & 0x40000000u) != 0;
	bool needZero = (*reinterpret_cast<uint8_t *>(res + 0xf) & 0x8u) != 0;
	if (needZero)
		__atomic_add_fetch(&gGttNeedZero, 1, __ATOMIC_RELAXED);
	uint32_t baseOpts = static_cast<uint32_t>(__atomic_load_n(&gGttOpts, __ATOMIC_RELAXED));
	uint32_t createOpts = bit30 ? 0x33u : baseOpts;
	bool wireNow = __atomic_load_n(&gGttWire, __ATOMIC_RELAXED) != 0;
	uint32_t reqAlign = *reinterpret_cast<uint32_t *>(res + 0x218);
	// Only pool resources with alignment <= 64 KB (all pooled objects get >= 64 KB GPU VA alignment
	// so tiled textures never reuse a 4 KB-aligned orphaned GPU mapping). For needsZero resources,
	// reuse the pool only when synchronous CPU-zero (default) or GPU zeroVidMemory hook is enabled.
	bool canCpuZero = (__atomic_load_n(&gGttCpuZero, __ATOMIC_RELAXED) != 0);
	bool canGpuZero = (__atomic_load_n(&gGttGpuZero, __ATOMIC_RELAXED) != 0) && (gGttZeroHooked != 0);
	bool canClearPooled = canCpuZero || canGpuZero;
	bool usePool = (__atomic_load_n(&gGttPool, __ATOMIC_RELAXED) != 0) &&
	               (shared != 0) && !bit30 && (!needZero || canClearPooled) && (reqAlign <= 0x10000u);
	uint64_t mem = 0;
	if (usePool) {
		struct SysPoolMatch {
			uint32_t opts;
			uint32_t pad;
			uint64_t task;
		};
		SysPoolMatch match {baseOpts, 0xaaaaaaaau, 0ULL};
		uint64_t pool = accel + 0xb60;
		auto poolVt = *reinterpret_cast<void ***>(pool);
		auto getMem = reinterpret_cast<uint64_t (*)(uint64_t, uint64_t, uint64_t, uint64_t, void *)>(
			poolVt[0x10 / sizeof(void *)]);
		mem = getMem(pool, shared, res, alignedSize, &match);
	}
	if (mem && canCpuZero) {
		if (zeroSysMemCPU(mem, alignedSize)) {
			__atomic_add_fetch(&gGttCpuZeroes, 1, __ATOMIC_RELAXED);
			*reinterpret_cast<uint8_t *>(res + 0xf) &= static_cast<uint8_t>(~0x8u);
		} else {
			__atomic_add_fetch(&gGttCpuZeroFails, 1, __ATOMIC_RELAXED);
			*reinterpret_cast<uint64_t *>(mem + 0x38) = 0;
			reinterpret_cast<OSObject *>(mem)->release();
			mem = 0;
		}
	}
	if (mem) {
		__atomic_add_fetch(&gGttPoolHits, 1, __ATOMIC_RELAXED);
		*reinterpret_cast<uint8_t *>(res + 0xe) |= 0x4;
		maybePruneOrphanedMaps(mem, res, reqAlign);
	} else {
		__atomic_add_fetch(&gGttPoolMisses, 1, __ATOMIC_RELAXED);
		mem = reinterpret_cast<FnSysMemWithOptions>(gSysMemWithOptions)(
			accel, 0, shared, res, createOpts, alignedSize, wireNow);
		if (!mem)
			return false;
		// IOAccelMemory::setFlags(1 | 2): mark reusable (0x08) + keep orphaned GPU mapping
		// (0x10) so IOAccelMemoryMap::release() orphans the mapping instead of destroying it,
		// letting IOAccelMemory::release() -> orphanIt() place mem into accel+0xb60 for O(1) reuse.
		if (usePool) {
			uint8_t flags = __atomic_load_n(&gGttMapReuse, __ATOMIC_RELAXED) ? 0x18u : 0x08u;
			*reinterpret_cast<uint8_t *>(mem + 0xd) |= flags;
		}
		// Match native IOAccelResource2::allocMemory (0x14b88aaf..0x14b88b04): propagate high flag
		// bit and merge mem+0x108 into the resource's read/write event slots via accel->0x380.
		if (*reinterpret_cast<uint8_t *>(mem + 0xd) & 0x80u) {
			if (canCpuZero && zeroSysMemCPU(mem, alignedSize)) {
				__atomic_add_fetch(&gGttCpuZeroes, 1, __ATOMIC_RELAXED);
				*reinterpret_cast<uint8_t *>(res + 0xf) &= static_cast<uint8_t>(~0x8u);
			}
			*reinterpret_cast<uint8_t *>(res + 0xe) |= 0x4;
		}
		uint64_t em = *reinterpret_cast<uint64_t *>(accel + 0x380);
		uint64_t resEvents = *reinterpret_cast<uint64_t *>(res + 0x38);
		if (em && resEvents) {
			auto emVt = *reinterpret_cast<void ***>(em);
			auto mergeEv = reinterpret_cast<void (*)(uint64_t, uint64_t, uint64_t)>(
				emVt[0x1b8 / sizeof(void *)]);
			uint64_t idxA = *reinterpret_cast<uint8_t *>(res + 0x16);
			uint64_t idxB = *reinterpret_cast<uint8_t *>(res + 0x15);
			mergeEv(em, mem + 0x108, resEvents + (idxA << 6));
			mergeEv(em, mem + 0x108, resEvents + (idxB << 6));
		}
	}
	*reinterpret_cast<uint64_t *>(res + 0x88) = mem;
	if (*reinterpret_cast<uint64_t *>(res + 0x40) == 0) {
		uint32_t align = (usePool && reqAlign < 0x10000u) ? 0x10000u : reqAlign;
		*reinterpret_cast<uint32_t *>(mem + 0x1a0) = align;
	}
	uint64_t aper = *reinterpret_cast<uint64_t *>(res + 0x240);
	if (aper) {
		auto avt = *reinterpret_cast<void ***>(aper);
		reinterpret_cast<void (*)(uint64_t, uint64_t)>(avt[0x1c0 / sizeof(void *)])(aper, mem);
	}
	return true;
}

// On small BIOS UMA (512 MB / 1 GB), 610M shares DDR5 with the CPU and already has a 6 GB GART
// pool while VRAM carve-out thrashing causes hundreds of thousands of allocateLargeBlocks failures.
// GTT Overflow v2 routes eligible AMD 610M resources straight into pooled IOAccelSysMemory
// (orphanedReusableSysMemoryPool at accel+0xb60), leaving RTX 5060 and active DisplayPipe scanout
// framebuffers completely untouched.
bool wrapIOAccelAllocMemory(uint64_t res, uint64_t shared) {
	int mode = __atomic_load_n(&gGttOverflow, __ATOMIC_RELAXED);
	if (mode > 0 && res && gSysMemWithOptions) {
		uint64_t amdAccel = __atomic_load_n(&gAmdAccel, __ATOMIC_ACQUIRE);
		if (amdAccel && *reinterpret_cast<uint64_t *>(res + 0x18) == amdAccel) {
			uint8_t rtype = *reinterpret_cast<uint8_t *>(res + 0x14);
			bool typeOk = (rtype == 0x40) || (mode >= 2 && rtype == 0xc0);
			if (typeOk && *reinterpret_cast<uint64_t *>(res + 0x88) == 0 &&
			    *reinterpret_cast<uint64_t *>(res + 0x40) == 0) {
				uint64_t sz = *reinterpret_cast<uint64_t *>(res + 0xc8);
				int minKb = __atomic_load_n(&gGttMinKb, __ATOMIC_RELAXED);
				uint64_t minBytes = minKb > 0 ? (static_cast<uint64_t>(minKb) << 10) : 0;
				uint8_t flags0e = *reinterpret_cast<uint8_t *>(res + 0xe);
				uint8_t flags1b8 = *reinterpret_cast<uint8_t *>(res + 0x1b8);
				bool isDisp = (flags1b8 & 0x20) != 0;
				bool canFb = (flags0e & 0x1) != 0;
				bool routeIt = false;
				if (sz < minBytes) {
					__atomic_add_fetch(&gGttSkipSmall, 1, __ATOMIC_RELAXED);
					__atomic_add_fetch(&gGttSkipped, 1, __ATOMIC_RELAXED);
				} else if (!isDisp) {
					if (canFb) {
						// WS VRAM Fast-Path (credit: Game-5040/gpumux-610m-macos, GPL-2.0):
						// Keep WindowServer non-displayable compositing surfaces in fast native VRAM
						// up to rmb_gtt_ws_cap_mb while preserving a 64 MB free-VRAM safety floor.
						bool keepWsVram = false;
						if (__atomic_load_n(&gGttWsVram, __ATOMIC_RELAXED) != 0 &&
						    __atomic_load_n(&gHwMem, __ATOMIC_ACQUIRE) != 0 && gTotalFreeMemFn) {
							char pname[20] {};
							proc_selfname(pname, sizeof(pname));
							if (!strncmp(pname, "WindowServer", 12)) {
								int capMb = __atomic_load_n(&gGttWsCapMb, __ATOMIC_RELAXED);
								uint64_t capBytes = (capMb >= 64 && capMb <= 448)
								                        ? (static_cast<uint64_t>(capMb) << 20)
								                        : 0;
								uint64_t freeB = vramFreeBytesNow();
								uint64_t usedB = vramUsedBytesNow(freeB);
								constexpr uint64_t kSafetyFree = 64ULL << 20;
								if (capBytes && usedB + sz <= capBytes && freeB >= sz + kSafetyFree)
									keepWsVram = true;
							}
						}
						if (keepWsVram) {
							__atomic_add_fetch(&gGttSkipWsVram, 1, __ATOMIC_RELAXED);
							__atomic_add_fetch(&gGttSkipped, 1, __ATOMIC_RELAXED);
						} else {
							routeIt = true;
						}
					} else {
						__atomic_add_fetch(&gGttSkipNoFb, 1, __ATOMIC_RELAXED);
						__atomic_add_fetch(&gGttSkipped, 1, __ATOMIC_RELAXED);
					}
				} else if (mode >= 3 && gGttFlipHooked) {
					char pname[20] {};
					proc_selfname(pname, sizeof(pname));
					bool isWs = !strncmp(pname, "WindowServer", 12);
					if (!isWs) {
						routeIt = true;
					} else if (__atomic_load_n(&gGttWsDisp, __ATOMIC_RELAXED) != 0 &&
					           __atomic_load_n(&gScanoutSeen, __ATOMIC_ACQUIRE) != 0 &&
					           !isRecordedScanoutSize(*reinterpret_cast<uint16_t *>(res + 0xb0),
					                                  *reinterpret_cast<uint16_t *>(res + 0xb2))) {
						routeIt = true;
					} else {
						__atomic_add_fetch(&gGttSkipWs, 1, __ATOMIC_RELAXED);
						__atomic_add_fetch(&gGttSkipped, 1, __ATOMIC_RELAXED);
					}
				} else {
					__atomic_add_fetch(&gGttSkipDisp, 1, __ATOMIC_RELAXED);
					__atomic_add_fetch(&gGttSkipped, 1, __ATOMIC_RELAXED);
				}
				if (routeIt) {
					// Keep resources that already have CPU backing memory (res+0x80 != 0, e.g. Managed
					// textures uploaded via pageon/pageOnOffBuffer) on Apple's native VRAM path.
					if (__atomic_load_n(&gGttKeepBacking, __ATOMIC_RELAXED) != 0 &&
					    *reinterpret_cast<uint64_t *>(res + 0x80) != 0) {
						__atomic_add_fetch(&gGttSkipBack, 1, __ATOMIC_RELAXED);
						__atomic_add_fetch(&gGttSkipped, 1, __ATOMIC_RELAXED);
						return reinterpret_cast<FnIOAccelAllocMemory>(orgIOAccelAllocMemory)(res, shared);
					}
					if (allocPooledGttSysMem(amdAccel, res, shared, sz)) {
						auto n = __atomic_add_fetch(&gGttRouted, 1, __ATOMIC_RELAXED);
						if (rtype == 0xc0)
							__atomic_add_fetch(&gGttRoutedC0, 1, __ATOMIC_RELAXED);
						if (isDisp)
							__atomic_add_fetch(&gGttRoutedDisp, 1, __ATOMIC_RELAXED);
						uint64_t totalB = __atomic_add_fetch(&gGttRoutedBytes, sz, __ATOMIC_RELAXED);
						__atomic_store_n(&gGttRoutedMb, static_cast<uint32_t>(totalB >> 20), __ATOMIC_RELAXED);
						if (n <= 8 || !(n & (n - 1)))
							LOG("gttoverflow v2: #%u type=%#x disp=%d sz=%llu KB (hits=%u miss=%u total=%llu MB)",
							    n, rtype, isDisp ? 1 : 0, sz >> 10,
							    __atomic_load_n(&gGttPoolHits, __ATOMIC_RELAXED),
							    __atomic_load_n(&gGttPoolMisses, __ATOMIC_RELAXED), totalB >> 20);
						return true;
					}
					__atomic_add_fetch(&gGttFails, 1, __ATOMIC_RELAXED);
				}
			}
		}
	}
	return reinterpret_cast<FnIOAccelAllocMemory>(orgIOAccelAllocMemory)(res, shared);
}
bool gAllocLowOnly;
uint32_t gAllocLowEvents, gAllocLowSuccesses, gAllocLargeCalls, gAllocLargeFails;
SYSCTL_UINT(_debug, OID_AUTO, rmb_alloclow_events, CTLFLAG_RD | CTLFLAG_KERN, &gAllocLowEvents, 0,
	"RembrandtGfx alloclow retry attempts");
SYSCTL_UINT(_debug, OID_AUTO, rmb_alloclow_ok, CTLFLAG_RD | CTLFLAG_KERN, &gAllocLowSuccesses, 0,
	"RembrandtGfx alloclow retry successes");
SYSCTL_UINT(_debug, OID_AUTO, rmb_alloclarge_calls, CTLFLAG_RD | CTLFLAG_KERN, &gAllocLargeCalls, 0,
	"RembrandtGfx allocateLargeBlocks total calls");
SYSCTL_UINT(_debug, OID_AUTO, rmb_alloclarge_fails, CTLFLAG_RD | CTLFLAG_KERN, &gAllocLargeFails, 0,
	"RembrandtGfx allocateLargeBlocks final failures");

using FnAllocateLargeBlocks = bool (*)(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint32_t, uint32_t, bool);
using FnAllocateByType = bool (*)(uint64_t, uint64_t, uint64_t, uint64_t, uint32_t, bool, bool, uint64_t, uint32_t, uint32_t);

// Ported from wzh4869/Radeon-680M-Hackintosh (alloclow/allocboth):
// On small UMA (512 MB / 1 GB), AMDHWMemory::allocateLargeBlocks only retries in the upper non-BAR0
// VRAM range and fails with "AMD ERROR! Failed to allocate" even when the lower 256 MB BAR0 range has
// ample free space. When called from AMDRadeonX6000_AMDAccelVidMemory::allocPhysical() with lower VRAM
// allowed (!skipFirstType0), retry non-contiguously across the combined full VRAM range (type 2, or
// low-only type 0 with -rmballoclowonly). Opt-out: -rmbnoalloclow.
bool wrapAllocateLargeBlocks(uint64_t self, uint64_t element, uint64_t size, uint64_t alignment,
	uint64_t block, uint32_t originator, uint32_t operation, bool skipFirstType0) {
	auto caller = reinterpret_cast<mach_vm_address_t>(__builtin_return_address(0));
	__atomic_add_fetch(&gAllocLargeCalls, 1, __ATOMIC_RELAXED);
	bool result = reinterpret_cast<FnAllocateLargeBlocks>(orgAllocateLargeBlocks)(
		self, element, size, alignment, block, originator, operation, skipFirstType0);
	if (result)
		return true;
	if (!gAllocateNonContiguousByType || skipFirstType0 || size <= block || (block & (block - 1)) ||
	    caller < gAllocPhysicalStart || caller >= gAllocPhysicalEnd) {
		__atomic_add_fetch(&gAllocLargeFails, 1, __ATOMIC_RELAXED);
		return false;
	}
	auto total = __atomic_add_fetch(&gAllocLowEvents, 1, __ATOMIC_RELAXED);
	auto rounded = (size + block - 1) & ~(block - 1);
	uint32_t retryType = gAllocLowOnly ? 0u : 2u;
	bool ok = reinterpret_cast<FnAllocateByType>(gAllocateNonContiguousByType)(
		self, element, rounded, alignment, retryType, false, false, block, originator, operation);
	if (!ok)
		__atomic_add_fetch(&gAllocLargeFails, 1, __ATOMIC_RELAXED);
	auto succ = ok ? __atomic_add_fetch(&gAllocLowSuccesses, 1, __ATOMIC_RELAXED)
	               : __atomic_load_n(&gAllocLowSuccesses, __ATOMIC_RELAXED);
	if (!(total & (total - 1)) || total <= 4)
		LOG("alloclow: retry #%u size=%llu rounded=%llu block=%llu type=%u -> %s (saved=%u)",
		    total, size, rounded, block, retryType, ok ? "OK" : "fail", succ);
	return ok;
}

uint64_t q(uint64_t obj, uint32_t off) { return *reinterpret_cast<uint64_t *>(obj + off); }

// AmdAsicInfoNavi2: +0x120 RCC_CONFIG_MEMSIZE << 20, +0x128 CONFIG_APER_SIZE << 20,
// +0x12c CONFIG_REG_APER_SIZE.
uint64_t wrapPopulateMemorySize(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgPopulateMemorySize)(self, b, c, d, e, f);
	LOG("populateMemorySize: memsize %llx aper %x reg aper %x; fb loc base %llx top %llx offset %llx",
		q(self, 0x120), *reinterpret_cast<uint32_t *>(self + 0x128), *reinterpret_cast<uint32_t *>(self + 0x12c),
		q(self, 0x110), q(self, 0x118), q(self, 0x120));
	return r;
}

void dumpHWMem(const char *when, uint64_t self) {
	LOG("hwmem %s: +28 %llx +38 %llx +40 %llx +48 %llx +50 %llx +58 %llx +60 %llx +68 %llx +70 %llx", when,
		q(self, 0x28), q(self, 0x38), q(self, 0x40), q(self, 0x48), q(self, 0x50), q(self, 0x58),
		q(self, 0x60), q(self, 0x68), q(self, 0x70));
}

uint64_t wrapHWMemInit(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgHWMemInit)(self, b, c, d, e, f);
	dumpHWMem(r & 0xFF ? "init ok" : "init FAILED", self);
	return r;
}

uint64_t wrapInitVRAMInfo(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgInitVRAMInfo)(self, b, c, d, e, f);
	dumpHWMem(r & 0xFF ? "initVRAMInfo ok" : "initVRAMInfo FAILED", self);
	return r;
}

uint64_t wrapEnableAllocations(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	dumpHWMem("enableAllocations", self);
	auto r = reinterpret_cast<Fn6>(orgEnableAllocations)(self, b, c, d, e, f);
	if ((r & 0xFF) && self) {
		__atomic_store_n(&gHwMem, self, __ATOMIC_RELEASE);
		if (gTotalFreeMemFn) {
			uint64_t initFree = reinterpret_cast<uint64_t (*)(uint64_t)>(gTotalFreeMemFn)(self);
			if (initFree && !__atomic_load_n(&gHwMemInitFree, __ATOMIC_RELAXED))
				__atomic_store_n(&gHwMemInitFree, initFree, __ATOMIC_RELEASE);
			LOG("enableAllocations = %llx (hwmem=%llx free=%llu MB)", r & 0xFF, self, initFree >> 20);
		} else {
			LOG("enableAllocations = %llx", r & 0xFF);
		}
	} else {
		LOG("enableAllocations = %llx", r & 0xFF);
	}
	vmWatchStart();
	return r;
}

// Opt-in Metal working-set budget override (`rmbworkingset=<512..8192>`, credit: Game-5040, GPL-2.0).
void wrapPopulateAccelConfig(void *accel, void *cfg) {
	reinterpret_cast<void (*)(void *, void *)>(orgPopulateAccelConfig)(accel, cfg);
	if (!accel || !cfg)
		return;
	auto a = reinterpret_cast<uint8_t *>(accel);
	auto c = reinterpret_cast<uint8_t *>(cfg);
	if (c == a + 0xc88) {
		__atomic_store_n(&gAmdAccel, reinterpret_cast<uint64_t>(a), __ATOMIC_RELEASE);
		__atomic_store_n(&gOrigConfigVram, *reinterpret_cast<uint64_t *>(c + 0x20), __ATOMIC_RELEASE);
	}
	int wsMb = __atomic_load_n(&gWorkingSetMb, __ATOMIC_RELAXED);
	if (wsMb >= 512 && wsMb <= 8192) {
		*reinterpret_cast<uint64_t *>(c + 0x20) = static_cast<uint64_t>(wsMb) << 20;
		LOG("workingset: populateAccelConfig cfg+0x20 %llu MB -> %d MB",
		    __atomic_load_n(&gOrigConfigVram, __ATOMIC_RELAXED) >> 20, wsMb);
	}
}

uint64_t wrapTotalTextureMemory(void *accel) {
	uint64_t orig = reinterpret_cast<uint64_t (*)(void *)>(orgTotalTextureMemory)(accel);
	int wsMb = __atomic_load_n(&gWorkingSetMb, __ATOMIC_RELAXED);
	if (wsMb >= 512 && wsMb <= 8192) {
		uint64_t bytes = static_cast<uint64_t>(wsMb) << 20;
		return bytes > orig ? bytes : orig;
	}
	return orig;
}

void wrapSetDriverBundleNames(void *accel) {
	reinterpret_cast<void (*)(void *)>(orgSetDriverBundleNames)(accel);
	if (accel)
		__atomic_store_n(&gAmdAccel, reinterpret_cast<uint64_t>(accel), __ATOMIC_RELEASE);
}

// Opt-in per-process AMD610MShim MetalPluginName redirect (`rmbqcshim=1`, credit: Game-5040, GPL-2.0):
// Only redirects WindowServer so WebKit/Safari stay on stock AMDRadeonX6000MTLDriver (0 sandbox denies).
inline OSObject *maybeShimProperty(const IORegistryEntry *self, const char *key) {
	if (__builtin_expect(!key || !gQcShimWanted, 1))
		return nullptr;
	uint64_t amd = __atomic_load_n(&gAmdAccel, __ATOMIC_ACQUIRE);
	if (__builtin_expect(!amd || reinterpret_cast<uint64_t>(self) != amd, 1))
		return nullptr;
	if (__builtin_expect(key[0] != 'M', 1))
		return nullptr;
	bool isName = !strcmp(key, "MetalPluginName");
	bool isClass = !isName && !strcmp(key, "MetalPluginClassName");
	if (!isName && !isClass)
		return nullptr;
	char pname[20] {};
	proc_selfname(pname, sizeof(pname));
	if (strncmp(pname, "WindowServer", 12) != 0)
		return nullptr;
	OSString *s = OSString::withCString(
	    isName ? "../../../Library/GPUBundles/AMD610MShim" : "AMD610MShimDevice");
	if (s) {
		auto n = __atomic_add_fetch(&gQcShimWsHits, 1, __ATOMIC_RELAXED);
		if (n <= 4)
			LOG("qcshim: per-proc %s -> %s (WindowServer #%u)", key, s->getCStringNoCopy(), n);
	}
	return s;
}

OSObject *wrapCopyPropertyCStr(const IORegistryEntry *self, const char *key) {
	if (OSObject *ov = maybeShimProperty(self, key))
		return ov;
	return reinterpret_cast<OSObject *(*)(const IORegistryEntry *, const char *)>(orgCopyPropertyCStr)(self, key);
}

OSObject *wrapCopyPropertySym(const IORegistryEntry *self, const OSSymbol *key) {
	const char *k = key ? key->getCStringNoCopy() : nullptr;
	if (OSObject *ov = maybeShimProperty(self, k))
		return ov;
	return reinterpret_cast<OSObject *(*)(const IORegistryEntry *, const OSSymbol *)>(orgCopyPropertySym)(self, key);
}

uint64_t wrapSetReservedVRAMOffset(uint64_t self, uint64_t off, uint64_t size, uint64_t d, uint64_t e, uint64_t f) {
	LOG("setReservedVRAMOffset(%llx, %llx)", off, size);
	return reinterpret_cast<Fn6>(orgSetReservedVRAMOffset)(self, off, size, d, e, f);
}

// AMDHardware::updateHWInfoClocks asks PowerPlay (stubbed) for current clocks and stores
// sysClk/memClk (10 kHz units) at +0x198/+0x1a0 -> both 0. AMDAccelDevice::getHardwareInfo
// then rejects every userspace HW-info query (0xe00002bc), so the GL driver's compute device
// stays NULL and anything using CoreImage/CGL crashes (Terminal, iconservicesagent, Dock).
uint64_t wrapUpdateHWInfoClocks(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgUpdateHWInfoClocks)(self, b, c, d, e, f);
	auto sys = reinterpret_cast<uint64_t *>(self + 0x198), mem = reinterpret_cast<uint64_t *>(self + 0x1a0);
	if (!*sys || !*mem) {
		LOG("hwclk: PowerPlay gave sysClk %llu memClk %llu -> 2200/1600 MHz", *sys, *mem);
		if (!*sys) *sys = 220000;
		if (!*mem) *mem = 160000;
		r = 1;
	}
	return r;
}

// Channel restarts (e.g. a hung SDMA0_PAGE) reset the SDMA engine, which may put
// SDMA0_GB_ADDR_CONFIG back to its 0x444 reset value; re-sync it after every reset.
uint64_t wrapSdmaReset(uint64_t self, uint64_t ring, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	LOG("sdma-reset: ring type %llu", ring);
	diskLogSync(100);
	auto r = reinterpret_cast<Fn6>(orgSdmaReset)(self, ring, c, d, e, f);
	syncSdmaAddrConfig("after SDMA reset");
	return r;
}

uint64_t wrapResetHardware(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	LOG("hw-reset: resetHardware(%llx)", b);
	diskLogSync(100);
	auto r = reinterpret_cast<Fn6>(orgResetHardware)(self, b, c, d, e, f);
	syncSdmaAddrConfig("after resetHardware");
	return r;
}

// Managed-texture uploads (CPU copy -> GPU) go through pageOnOffBuffer as a UBM blit. Dump the
// src/dst _UBM_SURFINFO (0x2c8 bytes; +0x5c width, +0x60 height) of square 64/96 px surfaces to
// compare a working (no DCC) and a stale (DCC-able RT) upload.
using FnPageOnOff = uint64_t (*)(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
static void dumpSurf(const char *tag, uint64_t si) {
	auto d = reinterpret_cast<const uint32_t *>(si);
	for (uint32_t i = 0; i < 0x2c8 / 4; i += 8)
		LOG("pageon: %s +%03x: %08x %08x %08x %08x %08x %08x %08x %08x", tag, i * 4, d[i], d[i + 1], d[i + 2], d[i + 3],
			i + 4 < 0x2c8 / 4 ? d[i + 4] : 0, i + 5 < 0x2c8 / 4 ? d[i + 5] : 0, i + 6 < 0x2c8 / 4 ? d[i + 6] : 0,
			i + 7 < 0x2c8 / 4 ? d[i + 7] : 0);
}

static thread_t gPageOnThread;

// UBM ops issued from inside a dumped pageOnOffBuffer call (same thread).
template <uint64_t *Org, char Op>
uint64_t wrapUbmOp(uint64_t self, uint64_t info, uint64_t opts, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(*Org)(self, info, opts, d, e, f);
	if (gPageOnThread == current_thread()) {
		auto o = reinterpret_cast<const uint32_t *>(opts);
		LOG("pageon:  ubm %c -> %llx, opts %08x %08x %08x %08x", Op, r & 0xffffffff, o ? o[0] : 0, o ? o[1] : 0,
			o ? o[2] : 0, o ? o[3] : 0);
	}
	return r;
}

uint64_t wrapPageOnOff(uint64_t self, uint64_t src, uint64_t dst, uint64_t srcMap, uint64_t dstMap, uint64_t dir,
	uint64_t srcRect, uint64_t dstRect) {
	static uint32_t dumps;
	uint32_t w = *reinterpret_cast<uint32_t *>(dst + 0x5c), h = *reinterpret_cast<uint32_t *>(dst + 0x60);
	bool dump = w == h && (w == 64 || w == 72 || w == 96) && dumps < 12;
	if (dump)
		gPageOnThread = current_thread();
	auto r = reinterpret_cast<FnPageOnOff>(orgPageOnOff)(self, src, dst, srcMap, dstMap, dir, srcRect, dstRect);
	gPageOnThread = nullptr;
	if (dump) {
		dumps++;
		LOG("pageon: %ux%u dir %llu -> %llu, blt flags %x", w, h, dir, r & 0xff,
			*reinterpret_cast<uint32_t *>(q(self, 0x18) + 0xdd8));
		dumpSurf("src", src);
		dumpSurf("dst", dst);
	}
	return r;
}

// Scanout-capable surfaces (window layers, decoded images, WebGL canvases) get DCC when the
// accelerator's GPUDCCDisplayable flag is set. Our DCN path strips DCC from HUBP (its meta
// addressing is wrong on 3.1.2), and CPU/scanout readers then see raw compressed blocks:
// garbled About-This-Mac image / Launchpad icons, WebGL trails, white flashes.
// -rmbscandcc keeps Apple's behaviour.
bool gKeepScanoutDcc;
uint64_t wrapShouldAllocScanoutDcc(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	if (gKeepScanoutDcc) return reinterpret_cast<Fn6>(orgShouldAllocScanoutDcc)(self, b, c, d, e, f);
	static int n;
	if (n++ < 3) LOG("scandcc: shouldAllocScanoutDcc(%llx, %llx, %llx, %llx) -> 0", b, c, d, e);
	return 0;
}

// AMDRadeonX6000_AMDNavi23Hardware::collect_stb(AmdStbInfo*) reads Navi 23 STB registers
// (0xecc182 / 0xecc183) inside IOAccelEventMachine2::hardwareErrorEvent(). On Raphael those
// registers do not match Navi 23, so the loop runs past 0x7ff entries and spins forever while
// holding the event machine mutex until WindowServer hits a 40 s watchdog timeout (gray screen).
// Returning false is handled cleanly by AMDRTHardware::writeSTBDiagnosisReport and lets
// getHardwareDiagnosisReport log the real GPU error. -rmballowstb restores Apple's behaviour.
bool gAllowStb;
uint64_t wrapCollectStb(uint64_t self, uint64_t info, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	if (gAllowStb)
		return reinterpret_cast<Fn6>(orgCollectStb)(self, info, c, d, e, f);
	static uint32_t calls;
	calls++;
	LOG("stb: collect_stb(#%u, info %llx) skipped on Raphael", calls, info);
	diskLogSync(100);
	return 0;
}

#define PROBE_TRACE(name)                                                                     \
	mach_vm_address_t org_##name;                                                            \
	uint64_t wrap_##name(uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) { \
		LOG(">> " #name "(%llx, %llx)", b, c);                                                                    \
		auto r = reinterpret_cast<Fn6>(org_##name)(a, b, c, d, e, f);                       \
		LOG("<< " #name " = %llx", r);                                                       \
		return r;                                                                            \
	}

mach_vm_address_t org_AccelPowerUpHW;
uint64_t wrap_AccelPowerUpHW(uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	__atomic_store_n(&gAmdAccel, a, __ATOMIC_RELEASE);
	LOG(">> AccelPowerUpHW(%llx, %llx) [amdAccel=%llx]", b, c, a);
	auto r = reinterpret_cast<Fn6>(org_AccelPowerUpHW)(a, b, c, d, e, f);
	LOG("<< AccelPowerUpHW = %llx", r);
	return r;
}
// AMDGFX10Hardware::initHWInfo (run before powerUp) builds the chip description user space gets:
// +0x40, +0x64 SE count, +0x68, +0x6c SH per SE, +0x70 u32 CU masks [se][2], +0xa8, +0xf8 u64
// masks, +0x158.. copies. Dump it to see what the Metal driver is told about Rembrandt.
mach_vm_address_t org_Navi23HwPowerUp;
uint64_t wrap_Navi23HwPowerUp(uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	LOG(">> Navi23HwPowerUp");
	static bool hwinfoLogged;
	if (!hwinfoLogged || rmbVerbose()) {
		hwinfoLogged = true;
		auto u = [&](uint32_t off) { return *reinterpret_cast<uint32_t *>(a + off); };
		for (uint32_t off = 0x40; off < 0x1f0; off += 0x20)
			LOG("hwinfo +%03x: %08x %08x %08x %08x %08x %08x %08x %08x", off, u(off), u(off + 4), u(off + 8), u(off + 12),
				u(off + 16), u(off + 20), u(off + 24), u(off + 28));
	}
	auto r = reinterpret_cast<Fn6>(org_Navi23HwPowerUp)(a, b, c, d, e, f);
	LOG("<< Navi23HwPowerUp = %llx", r);
	static bool topoLogged;
	if (!topoLogged) {
		topoLogged = true;
		dumpTopology();
		diskLogSync(100);
	}
	return r;
}
PROBE_TRACE(HWMemSetVirtualSpace)
PROBE_TRACE(PM4DoStart)
PROBE_TRACE(PM4InitComputeMQD)
PROBE_TRACE(PM4InitGraphicsMQD)

const char *className(uint64_t obj) {
	return obj ? reinterpret_cast<OSObject *>(obj)->getMetaClass()->getClassName() : "(null)";
}

// GC register dump (gc_10_3_0 offsets; GC seg0 0x1260, seg1 0xA000 on both chips).
constexpr uint32_t GC0 = 0x1260, GC1 = 0xA000;
uint32_t gc(uint32_t off) { return mmioRead(GC0 + off); }

void dumpHQD(uint32_t me, uint32_t pipe, uint32_t queue) {
	auto old = gc(0x0dc2);
	mmioWrite(GC0 + 0x0dc2, (queue << 8) | (me << 2) | pipe);  // GRBM_GFX_CNTL
	LOG("hqd me%u pipe%u q%u: active %x vmid %x base %x_%08x rptr %x wptr %x_%x ctl %x db %x mqd %x deq %x",
		me, pipe, queue, gc(0x1fab), gc(0x1fac), gc(0x1fb2), gc(0x1fb1), gc(0x1fb3), gc(0x1fe0), gc(0x1fdf),
		gc(0x1fba), gc(0x1fb8), gc(0x1fa9), gc(0x1fc1));
	if (me == 2) {
		mmioWrite(GC0 + 0x0dc2, (queue << 8) | (me << 2) | pipe);
		LOG("hqd me%u pipe%u q%u: eop %x_%x ctl %x mqd hi %x ctl %x rptr_rep %x_%x wptr_poll %x_%x persist %x ib %x prio %x quantum %x hq_st0 %x hq_ctl0 %x err %x eop_wptr %x",
			me, pipe, queue, gc(0x1fcf), gc(0x1fce), gc(0x1fd0), gc(0x1faa), gc(0x1fcb), gc(0x1fb5), gc(0x1fb4),
			gc(0x1fb7), gc(0x1fb6), gc(0x1fad), gc(0x1fbe), gc(0x1fae), gc(0x1fb0), gc(0x1fc9), gc(0x1fca),
			gc(0x1fdc), gc(0x1fdd));
		mmioWrite(GC0 + 0x0dc2, old);
		LOG("cp: PQ_WPTR_POLL_CNTL %x PQ_STATUS %x ME2P1_INT %x INT_STATUS %x ECC %x CPC_STALL %x CPF_STALL %x CPF_BUSY %x hdr dump me1 %x me2 %x",
			gc(0x1e23), gc(0x1e58), gc(0x1e32), gc(0x1dea), gc(0x1e1a), gc(0x0e26), gc(0x0e29), gc(0x0e28), gc(0x0e2e), gc(0x0e2f));
	}
}

void dumpCP(const char *when) {
	if (!mmioAvailable())
		return;
	LOG("cp %s: GRBM_STATUS %x STATUS2 %x CP_STAT %x CPC_STATUS %x CPC_BUSY %x CPF_STATUS %x MEC_CNTL %x", when,
		gc(0x0da4), gc(0x0da2), gc(0x0f40), gc(0x0e24), gc(0x0e25), gc(0x0e27), gc(0x0f55));
	LOG("cp %s: MEC1 IP %x MEC2 IP %x DB range %x-%x RLC_CNTL %x RLC_STAT %x RLC_CP_SCHED %x CPC_IC_BASE_LO %x", when,
		gc(0x0f48), gc(0x0f49), gc(0x1dfc), gc(0x1dfd), mmioRead(GC1 + 0x4c00), mmioRead(GC1 + 0x4c04),
		mmioRead(GC1 + 0x4ca1), mmioRead(GC1 + 0x584c));
	LOG("gcvm %s: FB %x-%x off %x AGP %x %x-%x SYSAP %x-%x def %x_%x L1TLB %x L2 %x", when,
		gc(0x16fc), gc(0x16fd), gc(0x16e7), gc(0x1700), gc(0x16ff), gc(0x16fe), gc(0x1701), gc(0x1702),
		gc(0x16e9), gc(0x16e8), gc(0x1703), gc(0x15bc));
	LOG("gcvm %s: ctx0 cntl %x pt %x_%08x start %x_%08x end %x_%08x fault status %x addr %x_%08x cntl %x utcl1 cpc %x cpf %x",
		when, gc(0x15fc), gc(0x1668), gc(0x1667), gc(0x1688), gc(0x1687), gc(0x16a8), gc(0x16a7),
		gc(0x15c8), gc(0x15ca), gc(0x15c9), gc(0x15c4), gc(0x1f55), gc(0x1f56));
	// GART (VMID0, flat table): PTE for the faulting page. PT base is the physical address;
	// minus FB_OFFSET << 24 gives the VRAM offset.
	uint64_t ptBase = ((uint64_t)gc(0x1668) << 32 | gc(0x1667)) & ~0xFFFULL;
	uint64_t fbPhys = (uint64_t)(gc(0x16e7) & 0xFFFFFF) << 24;
	uint64_t start = (uint64_t)gc(0x1688) << 32 | gc(0x1687);
	uint64_t fault = (uint64_t)gc(0x15ca) << 32 | gc(0x15c9);
	if (ptBase >= fbPhys && fault >= start) {
		uint64_t pt = ptBase - fbPhys, idx = fault - start;
		LOG("gart %s: pt vram %llx, fault page idx %llx: pte %llx (prev %llx next %llx), pte[0] %llx", when, pt, idx,
			vramRead64(pt + idx * 8), vramRead64(pt + idx * 8 - 8), vramRead64(pt + idx * 8 + 8), vramRead64(pt));
	}
	dumpHQD(1, 0, 0);
	dumpHQD(2, 1, 0);
}

mach_vm_address_t orgSubmitKIQFrame;
uint64_t wrapSubmitKIQFrame(uint64_t self, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	// Sleep entry: the MEC never answers Apple's UNMAP here (5 s stamp timeout, VM and BM), and one BM
	// sleep died 3.5 s into that wait. Fail at once like Apple's "KIQ ring is disabled" path (nothing
	// committed, no doorbell); haltGfxEngines + MODE2 stop the queues anyway. Cleared by startKIQ/wake.
	if (gKiqSleepSkip && !checkKernelArgument("-rmbkiqsleep")) {
		static int n;
		if (n++ < 8)
			LOG("sleep: KIQ submit skipped (#%d)", n);
		return 0;
	}
	auto r = reinterpret_cast<Fn6>(orgSubmitKIQFrame)(self, b, c, d, e, f);
	if (!(r & 0xFF)) {
		// Bare-metal sleep entry died ~5 s into IOGraphics' capability change, where the VM showed
		// this failure (normal at S3 entry); skip the register dump then, it may be what hangs.
		if (diskLogSleeping()) {
			LOG("sleep: KIQ submit failed, register dump skipped");
			diskLogSync(1000);
		} else
			dumpCP("KIQ submit failed");
	}
	return r;
}

// The APU only gets a light reset between VM runs (and from the host's amdgpu before that), so HQDs
// mapped earlier are still active and the MEC firmware may be wedged on an old KIQ packet; mapping
// queues again then hangs the KIQ. Halt the CP (as Linux cp_compute_enable/cp_gfx_enable(false)),
// deactivate every HQD by register, and unhalt so the firmware restarts from a clean state.
void cpResetQueues() {
	constexpr uint32_t MecHalt = (1u << 30) | (1u << 28);              // MEC_ME1_HALT | MEC_ME2_HALT
	constexpr uint32_t MeHalt = (1u << 28) | (1u << 26) | (1u << 24);  // ME | PFP | CE
	auto old = gc(0x0dc2);
	LOG("cp reset: MEC_CNTL %x ME_CNTL %x CP_STAT %x", gc(0x0f55), gc(0x0f56), gc(0x0f40));
	mmioWrite(GC0 + 0x0f55, MecHalt);
	mmioWrite(GC0 + 0x0f56, gc(0x0f56) | MeHalt);
	IODelay(100);
	uint32_t n = 0;
	for (uint32_t me = 1; me <= 2; me++)
		for (uint32_t pipe = 0; pipe < 4; pipe++)
			for (uint32_t queue = 0; queue < 8; queue++) {
				mmioWrite(GC0 + 0x0dc2, (queue << 8) | (me << 2) | pipe);
				n += gc(0x1fab) & 1;
				mmioWrite(GC0 + 0x1fb8, 0);  // doorbell control
				mmioWrite(GC0 + 0x1fab, 0);  // CP_HQD_ACTIVE
				mmioWrite(GC0 + 0x1fc1, 0);  // DEQUEUE_REQUEST
				mmioWrite(GC0 + 0x1fb3, 0);  // RPTR
				mmioWrite(GC0 + 0x1fdf, 0);  // WPTR
				mmioWrite(GC0 + 0x1fe0, 0);
				mmioWrite(GC0 + 0x1fdc, 0);  // CP_HQD_ERROR
			}
	for (uint32_t pipe = 0; pipe < 2; pipe++) {
		mmioWrite(GC0 + 0x0dc2, pipe);
		n += gc(0x1e80) & 1;
		mmioWrite(GC0 + 0x1e80, 0);  // CP_GFX_HQD_ACTIVE
		mmioWrite(GC0 + 0x1e93, 0);
	}
	mmioWrite(GC0 + 0x0dc2, old);
	mmioWrite(GC0 + 0x0f56, gc(0x0f56) & ~MeHalt);
	mmioWrite(GC0 + 0x0f55, 0);
	IODelay(1000);
	LOG("cp reset: %u active queues deactivated; MEC_CNTL %x ME_CNTL %x CP_STAT %x MEC1 IP %x MEC2 IP %x",
		n, gc(0x0f55), gc(0x0f56), gc(0x0f40), gc(0x0f48), gc(0x0f49));
}

// Logging copy of AMDGFX10KIQHWChannel::startKIQ(gpuAddr, gpuAddr2, spec, out).
mach_vm_address_t gAccelBase;
uint64_t wrapStartKIQ(uint64_t self, uint64_t a1, uint64_t a2, uint64_t spec, uint64_t, uint64_t) {
	auto ring = q(self, 0x30);
	struct { uint32_t r0, r4; uint64_t r8, r10, r18, r20, r28, r30; } in {};
	in.r0 = *reinterpret_cast<uint32_t *>(ring + 0x84) & ~3u;
	in.r4 = 0x80;
	in.r8 = q(ring, 0x48), in.r10 = q(ring, 0xb8), in.r18 = q(ring, 0xd0);
	in.r20 = a1, in.r28 = a2, in.r30 = 0x200;
	uint32_t out[6] {};
	gKiqSleepSkip = false;
	gartRestore("before startKIQ");  // S3 wake: Apple never re-maps the lost kernel GART PTEs
	cpResetQueues();  // every start: boot and S3 wake both find stale HQDs
	// Clear the sticky GCVM protection-fault status so later dumps show only new faults.
	mmioWrite(GC0 + 0x15c4, gc(0x15c4) | 1);
	IODelay(10);
	mmioWrite(GC0 + 0x15c4, gc(0x15c4) & ~1u);
	LOG("startKIQ: fault status cleared -> %x", gc(0x15c8));
	auto owner = q(self, 0x20);
	auto svc = reinterpret_cast<uint64_t (*)(uint64_t)>((*reinterpret_cast<uint64_t **>(owner))[0x2c0 / 8])(owner);
	auto fn = (*reinterpret_cast<uint64_t **>(svc))[0x120 / 8];
	LOG("startKIQ: svc vtable %llx fn %llx (accel base %llx); in %x %x %llx %llx %llx %llx %llx", q(svc, 0), fn, gAccelBase,
		in.r0, in.r4, in.r8, in.r10, in.r18, in.r20, in.r28);
	auto r = static_cast<uint32_t>(reinterpret_cast<uint64_t (*)(uint64_t, uint64_t, uint64_t, void *, void *)>(fn)(svc, 8, 0, &in, out));
	auto sp = reinterpret_cast<uint32_t *>(spec);
	LOG("startKIQ: r %x out %x %x %x (spec %x %x %x) %x%08x", r, out[0], out[1], out[2], sp[0], sp[1], sp[2], out[5], out[4]);
	if (r)
		return r;
	if (out[0] != sp[0] || out[1] != sp[1] || out[2] != sp[2])
		r = 0xe00002bc;
	*reinterpret_cast<uint64_t *>(ring + 0xc0) = *reinterpret_cast<uint64_t *>(&out[4]);
	// The host's amdgpu ran its KIQ on this same HQD; a latched CP_HQD_ERROR (PQ_UTCL1_ERROR) from
	// then survives the APU's light reset and keeps the MEC from servicing the queue. Clear it.
	{
		auto sp2 = reinterpret_cast<uint32_t *>(spec);
		auto old = gc(0x0dc2);
		mmioWrite(GC0 + 0x0dc2, (sp2[2] << 8) | (sp2[0] << 2) | sp2[1]);
		auto err = gc(0x1fdc);
		mmioWrite(GC0 + 0x1fdc, 0);
		LOG("startKIQ: HQD error %x -> %x", err, gc(0x1fdc));
		mmioWrite(GC0 + 0x0dc2, old);
	}
	dumpCP("after startKIQ");
	return r;
}
PROBE_TRACE(KIQMapQueues)
PROBE_TRACE(PM4WaitForActive)

// AMDHardware status word (this+0x18 -> vfunc 0x178, +0x8): bit 0x100 = engines powered,
// 0x200 = engines started. Kept as the originals set them.
void setStatusBit(uint64_t hw, uint16_t bit, bool on) {
	auto obj = *reinterpret_cast<uint64_t *>(hw + 0x18);
	auto fn = reinterpret_cast<uint64_t (*)(uint64_t)>((*reinterpret_cast<uint64_t **>(obj))[0x178 / 8]);
	auto w = reinterpret_cast<uint16_t *>(fn(obj) + 0x8);
	*w = on ? (*w | bit) : (*w & ~bit);
}

uint64_t callSlot(uint64_t obj, uint32_t slot) {
	return reinterpret_cast<uint64_t (*)(uint64_t)>((*reinterpret_cast<uint64_t **>(obj))[slot / 8])(obj);
}

// AMDHardware::powerUpHWEngines: engines[0..10] at +0x3b0, each ->powerUp (slot 0x138).
uint64_t wrapPowerUpHWEngines(uint64_t hw, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {
	bool ok = true;
	for (uint32_t i = 0; i < 11 && ok; i++) {
		auto e = *reinterpret_cast<uint64_t *>(hw + 0x3b0 + i * 8);
		if (!e)
			continue;
		ok = callSlot(e, 0x138) & 0xFF;
		LOG("engine %u %s powerUp = %d", i, className(e), ok);
	}
	setStatusBit(hw, 0x100, ok);
	return ok;
}

// AMDHardware::startHWEngines: 2 + 2 * byte[+0xc2] engines from +0x3b8, each ->start (0x148).
uint64_t wrapStartHWEngines(uint64_t hw, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {
	uint32_t n = 2 + 2 * *reinterpret_cast<uint8_t *>(hw + 0xc2);
	bool ok = true;
	syncSdmaAddrConfig("before engine start");
	for (uint32_t i = 0; i < n && ok; i++) {
		auto e = *reinterpret_cast<uint64_t *>(hw + 0x3b8 + i * 8);
		ok = e && (callSlot(e, 0x148) & 0xFF);
		syncSdmaAddrConfig("after engine start");
		LOG("engine slot %u %s start = %d", i + 1, className(e), ok);
		// Rembrandt has a single SDMA instance; Navi 23's SDMA1 slot (start slot 2) has no hardware.
		if (!ok && i + 1 == 2) {
			LOG("engine slot 2: no SDMA1 on Rembrandt, ignoring");
			ok = true;
		}
	}
	setStatusBit(hw, 0x200, ok);
	return ok;
}

// AMDRTHardware::getHWChannel(channelType, priority, index): for SDMA (type 2) it picks engine
// ((caps+0x92 ? 3 : 1) & index) + 1 and ring caps+0x8f, then AMDHardware::getHWChannel(engine, ring).
// Low-priority work (e.g. the VM page-table channel) lands on engine 2 = SDMA1, which Rembrandt
// doesn't have, so its jobs never complete. Same selection, clamped to SDMA0.
mach_vm_address_t orgRTGetHWChannel, gGetHWChannelEngineRing;
uint64_t wrapRTGetHWChannel(uint64_t hw, uint64_t type, uint64_t prio, uint64_t index, uint64_t e, uint64_t f) {
	if ((type & 0xFFFFFFFF) != 2 || !gGetHWChannelEngineRing)
		return reinterpret_cast<Fn6>(orgRTGetHWChannel)(hw, type, prio, index, e, f);
	auto caps = reinterpret_cast<uint8_t *>(callSlot(hw, 0x158));
	uint32_t p = prio & 0xFFFFFFFF, idx = index & 0xFFFFFFFF, ring = 0;
	if (p == 1)
		ring = caps[0x8f];
	else if (p == 0)
		idx = 1, ring = caps[0x8f];
	uint32_t engine = ((caps[0x92] * 2 + 1) & idx) + 1;
	if (engine != 1) {
		static uint32_t logged;
		if (logged++ < 8)
			LOG("getHWChannel: SDMA prio %u index %u -> engine %u ring %u, using SDMA0", p, idx, engine, ring);
		engine = 1;
	}
	return reinterpret_cast<Fn6>(gGetHWChannelEngineRing)(hw, engine, ring, 0, 0, 0);
}

// AMDHWMemory::adjustVRAMAddress(mc): MC address -> GPU physical (Linux amdgpu_gmc_vram_mc2pa), used
// for page-table bases/PDEs. hwmem +0x50 = FB MC base, +0x58 = FB physical offset, +0x40 = VRAM size,
// +0x1b8 = segment count, +0x60 = base - offset. The original range-checks against +0x60 instead of
// the MC base, which only coincides on dGPUs (offset 0); with the UMA carve-out MC addresses fall
// outside and pass through unconverted (VMID page-table base 0xF4_xxxxxxxx).
uint64_t wrapAdjustVRAMAddress(uint64_t hwmem, uint64_t mc, uint64_t, uint64_t, uint64_t, uint64_t) {
	uint64_t fb = q(hwmem, 0x50), phys = q(hwmem, 0x58);
	uint64_t size = q(hwmem, 0x40) * *reinterpret_cast<uint32_t *>(hwmem + 0x1b8);
	uint64_t r = mc >= fb && mc < fb + size ? mc - fb + phys : mc;
	static uint32_t logged;
	if (logged < 6 && r != mc) {
		logged++;
		LOG("adjustVRAMAddress(%llx) -> %llx", mc, r);
	}
	return r;
}

void route(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size,
	KernelPatcher::RouteRequest *reqs, size_t count) {
	for (size_t i = 0; i < count; i++) {
		if (!patcher.routeMultiple(index, &reqs[i], 1, address, size))
			LOG("failed to route %s (err %d)", reqs[i].symbol, patcher.getError());
		patcher.clearError();
	}
}

}  // namespace

void probeRouteFramebuffer(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	KernelPatcher::RouteRequest reqs[] {
		{"__ZN31AMDRadeonX6000_AmdAsicInfoNavi218populateMemorySizeEv", wrapPopulateMemorySize, orgPopulateMemorySize},
	};
	route(patcher, index, address, size, reqs, arrsize(reqs));
	{
		KernelPatcher::RouteRequest flipReq {
			"__ZN27AMDRadeonX6000_AMDHWDisplay29getDisplayPipeTransactionFlipEjP16IOAccelResource2S1_17_eAMDSwapIntervalP14_AMD_PIPE_FLIPb42AMDAccelDisplayPipeTransactionPipeRotationS4_",
			wrapGetDisplayFlip, orgGetDisplayFlip};
		bool fok = patcher.routeMultiple(index, &flipReq, 1, address, size);
		patcher.clearError();
		if (fok) gGttFlipHooked = 1;
		LOG("gttoverflow: AMDHWDisplay::getDisplayPipeTransactionFlip guard %s (fb)", fok ? "installed" : "skipped");
	}
}

// -rmbnosubmit: bare-metal diagnostic. Drop every user (Metal/WindowServer) command buffer so the
// GPU never runs client work; kernel-internal rings (KIQ, SDMA page tables, blits) are untouched.
// Tells whether the NVMe/xHCI death right after login is caused by GPU command execution.
void wrapAccelSubmitCommands(uint64_t self, uint64_t desc) {
	static uint32_t drops;
	if (++drops <= 5 || drops % 1000 == 0)
		LOG("nosubmit: dropped user command buffer #%u (chan %llx)", drops, self);
	if (drops == 1)
		ptScan("first user command buffer");
}

// Local APIC of every CPU, read on that CPU by an xnu cross-call through xnu's own lapic_ops (xAPIC
// or x2APIC). Registers are lapic_register_t numbers (MMIO offset >> 4): ID 0x02, TPR 0x08,
// PPR 0x0A, ISR 0x10-0x17, IRR 0x20-0x27. The GPU MSI (vector 0x78) goes to APIC 0 like NVMe and
// xHCI; a vector stuck in-service (no EOI) blocks every vector of its priority class and below on
// that CPU while IPIs/timer (0xD0+) still run. A CPU spinning with interrupts off never answers:
// then mp_cpus_call_wait NMIs it and the panic carries its backtrace.
struct LapicOps {
	void (*init)();
	uint32_t (*read)(uint32_t);
	void (*write)(uint32_t, uint32_t);
};
LapicOps **gLapicOps;
int *gIsX2apic;
bool gIerFix;
uint32_t (*gMpCpusCall)(uint64_t, int, void (*)(void *), void *);
int (*gCpuNumber)();

struct LapicSnap {
	uint32_t id, tpr, ppr, isr[8], irr[8];
	uint32_t svr, esr, tmr3, ef, ec, ier[8];
	bool done, ext, ierFixed;
} gLapic[64];

// 10-25 15:55 bt0: CPU 0 sits IDLE in hlt (idle_thread → processor_idle → machine_idle), takes the
// IPI/timer, yet 0x71-0x78 stay in IRR for 10 s with TPR 0 and nothing else in service. The one
// mechanism that holds vectors pending in IRR like that is AMD's extended APIC Interrupt Enable
// Registers (ext-feature 0x400 bit 0 = IER present, ext-control 0x410 bit 0 = IER on, IER 0x480-0x4F0
// one bit per vector, clear = never dispatched). xAPIC MMIO only. If IER is on with the class-7 word
// not all set, set it (-rmbnoierfix off) and read IRR again a moment later.

// CPU 0 sat in class-D service (ppr d0, 10-25 15:40 boot) with every device vector pending: it answers
// the cross-call from inside whatever loop it spins in, so its frame-pointer chain names the loop.
struct Int0 {
	uint64_t thread, rip, cs, rflags, rsp, bt[16];
	int32_t intLevel, preempt;
	uint32_t flavor, btLen;
	uint16_t trapno;
	bool ok;
} gInt0;

// 10-25 16:45 int0: CPU 0 really is in machine_idle's sti;hlt (IF 1), wakes for our IPI, yet 71-78
// stay in IRR. Every read so far was inside the 0xDE handler (ppr d0). At stall dumps the CPU 0 action
// EOIs 0xDE itself (A = ppr/isr/irr with nothing in service), then runs 1 ms with interrupts ON in
// non-hlt code (B). B irr empty + ih rptr moves = the core takes them when awake, only the hlt wake
// fails; still pending with ppr 0 = the core refuses class-7 fixed vectors. xnu's own EOI at the
// end of the handler then finds ISR empty (harmless). -rmbnoeoi0 off.
bool gEoi0Off;
struct Eoi0 {
	LapicSnap a, b;
	uint32_t ppr0, rp0, rp1;
	uint64_t t0, t1;
	volatile bool ok;
} gEoi0;
void lapicRead(LapicSnap &s);

// 10-25 17:00 eoi0 RESULT: in the IF=1 window CPU 0 took the GPU MSI and then stayed >= 250 ms in the
// fb interrupt path (IH ring check → re-arm write → our wrapRawWrite), so the caller's SYNC cross-call
// NMI-panicked first and our line was lost. Long handler or interrupt storm? Every register write CPU
// 0 makes inside the window is recorded (count, first 12, last 12 with time since the window opened).
volatile bool gEoi0Window;
struct Eoi0Write {
	uint32_t reg, val;
	uint64_t t;
};
struct Eoi0Rec {
	Eoi0Write first[12], last[12];
	volatile uint32_t n;
} gEoi0Rec;

void eoi0Note(uint32_t reg, uint32_t val) {
	if (!gEoi0Window || gCpuNumber() != 0)
		return;
	uint32_t i = gEoi0Rec.n++;
	Eoi0Write w {reg, val, mach_absolute_time()};
	if (i < arrsize(gEoi0Rec.first))
		gEoi0Rec.first[i] = w;
	gEoi0Rec.last[i % arrsize(gEoi0Rec.last)] = w;
}

struct KextSummaryHeader {
	uint32_t version, entrySize, num, reserved;
};
KextSummaryHeader **gKextSummaries;

// "Kext+off" from OSKext's loaded-kext summaries (name[64] uuid[16] address size ...), else the
// unslid-looking kernel address.
int frameName(char *buf, int n, uint64_t a) {
	if (gKextSummaries && *gKextSummaries) {
		auto h = *gKextSummaries;
		auto base = reinterpret_cast<const uint8_t *>(h + 1);
		for (uint32_t i = 0; i < h->num; i++) {
			auto e = base + i * h->entrySize;
			uint64_t addr = *reinterpret_cast<const uint64_t *>(e + 80), size = *reinterpret_cast<const uint64_t *>(e + 88);
			if (a >= addr && a < addr + size) {
				auto name = reinterpret_cast<const char *>(e);
				auto dot = strrchr(name, '.');
				return snprintf(buf, n, " %s+%llx", dot ? dot + 1 : name, a - addr);
			}
		}
	}
	return snprintf(buf, n, " %llx", a);
}

void lapicSnapAction(void *) {
	int c = gCpuNumber();
	if (c < 0 || c >= 64)
		return;
	auto rd = (*gLapicOps)->read;
	auto &s = gLapic[c];
	s.id = rd(0x02), s.tpr = rd(0x08), s.ppr = rd(0x0A);
	for (uint32_t i = 0; i < 8; i++)
		s.isr[i] = rd(0x10 + i), s.irr[i] = rd(0x20 + i);
	s.ef = s.ec = 0, s.ierFixed = false;
	for (auto &w : s.ier)
		w = 0;
	s.svr = rd(0x0F), s.tmr3 = rd(0x18 + 3);
	(*gLapicOps)->write(0x28, 0), s.esr = rd(0x28);  // ESR latches on write
	s.ext = gIsX2apic && !*gIsX2apic;
	if (s.ext) {
		s.ef = rd(0x40), s.ec = rd(0x41);
		if (s.ef & 1)
			for (uint32_t i = 0; i < 8; i++)
				s.ier[i] = rd(0x48 + i);
		if ((s.ef & 1) && (s.ec & 1) && s.ier[3] != ~0U && gIerFix) {
			for (uint32_t i = 0; i < 8; i++)
				(*gLapicOps)->write(0x48 + i, ~0U);
			s.ierFixed = true;
		}
	}
	if (c == 0) {
		// 10-25 16:40: the fp walk from here stops at hndl_allintrs → call_continuation (interrupt
		// frame), so "idle in hlt" was never proven. cpu_int_state (cpu_data +0x28, set by
		// hndl_allintrs) = the code our IPI interrupted: x86_saved_state_t flavor @0, ss_64 @0x10
		// (rbp +0x60, isf +0x90: trapno +0, rip +0x18, cs +0x20, rflags +0x28, rsp +0x30).
		auto &q = gInt0;
		q = {};
		uint64_t cd;
		asm volatile("mov %%gs:0, %0" : "=r"(cd));  // cpu_data.cpu_this
		auto cdp = reinterpret_cast<const uint8_t *>(cd);
		q.thread = *reinterpret_cast<const uint64_t *>(cdp + 0x10);
		q.intLevel = *reinterpret_cast<const int32_t *>(cdp + 0x54);
		q.preempt = *reinterpret_cast<const int32_t *>(cdp + 0x58);
		auto st = *reinterpret_cast<const uint8_t *const *>(cdp + 0x28);
		if (st && reinterpret_cast<uint64_t>(st) >= 0xffffff8000000000ULL) {
			auto ss = st + 0x10, isf = ss + 0x90;
			q.flavor = *reinterpret_cast<const uint32_t *>(st);
			q.trapno = *reinterpret_cast<const uint16_t *>(isf);
			q.rip = *reinterpret_cast<const uint64_t *>(isf + 0x18);
			q.cs = *reinterpret_cast<const uint64_t *>(isf + 0x20);
			q.rflags = *reinterpret_cast<const uint64_t *>(isf + 0x28);
			q.rsp = *reinterpret_cast<const uint64_t *>(isf + 0x30);
			uint64_t rbp = *reinterpret_cast<const uint64_t *>(ss + 0x60);
			q.ok = true;
			// Interrupted kernel stack: frames must stay inside [rsp, rsp + 64K) and grow upward.
			uint64_t lo = q.rsp;
			while ((q.cs & 3) == 0 && q.btLen < arrsize(q.bt) && !(rbp & 7) && rbp >= lo &&
			       rbp < q.rsp + 0x10000 && rbp >= 0xffffff8000000000ULL) {
				auto fp = reinterpret_cast<const uint64_t *>(rbp);
				if (fp[1] < 0xffffff8000000000ULL)
					break;
				q.bt[q.btLen++] = fp[1];
				lo = rbp + 16, rbp = fp[0];
			}
		}
	}
	s.done = true;
}

// Vector numbers set in a 256-bit ISR/IRR image, minus `skip` (the cross-call IPI 0xDE itself is
// always in service while the snapshot runs).
int vectorList(char *buf, int n, const uint32_t *bits, uint32_t skip = 0x100) {
	int k = 0;
	for (uint32_t v = 0; v < 256; v++)
		if (v != skip && (bits[v / 32] & (1U << (v % 32))))
			k += snprintf(buf + k, n - k, " %02x", v);
	return k ? k : snprintf(buf, n, " -");
}

// CPU 0 only, sent NOSYNC: EOI our 0xDE, 1 ms with interrupts on, record what it writes meanwhile.
void eoi0Action(void *) {
	if (gCpuNumber() != 0)
		return;
	auto &e = gEoi0;
	e.ppr0 = (*gLapicOps)->read(0x0A);
	(*gLapicOps)->write(0x0B, 0);  // EOI our 0xDE
	lapicRead(e.a);
	e.rp0 = mmioRead(0x10A0 + 0x83);
	e.t0 = mach_absolute_time();
	gEoi0Window = true;
	ml_set_interrupts_enabled(true);
	IODelay(1000);
	ml_set_interrupts_enabled(false);
	gEoi0Window = false;
	e.t1 = mach_absolute_time();
	lapicRead(e.b);
	e.rp1 = mmioRead(0x10A0 + 0x83);
	__atomic_store_n(&e.ok, true, __ATOMIC_RELEASE);
}

uint32_t eoi0Us(uint64_t t) {
	uint64_t ns = 0;
	if (t > gEoi0.t0)
		absolutetime_to_nanoseconds(t - gEoi0.t0, &ns);
	return static_cast<uint32_t>(ns / 1000);
}

// The caller does not wait in xnu (NOSYNC, so no NMIPI 250 ms later); it polls 50 ms itself. CPU 0
// still inside then → keep the record and panic at once (our stall panic prints the kept lines).
void eoi0Probe(const char *why) {
	static bool busy;
	if (busy)
		return;
	busy = true;
	gEoi0 = {};
	gEoi0Rec.n = 0;
	gMpCpusCall(1ULL, 2 /* NOSYNC */, eoi0Action, nullptr);
	uint32_t ms = 0;
	while (!__atomic_load_n(&gEoi0.ok, __ATOMIC_ACQUIRE) && ms < 50) {
		IODelay(1000);
		ms++;
	}
	auto &e = gEoi0;
	bool ok = __atomic_load_n(&e.ok, __ATOMIC_ACQUIRE);
	uint32_t n = gEoi0Rec.n;
	char line[800], ar[120], br[120];
	vectorList(ar, sizeof(ar), e.a.irr), vectorList(br, sizeof(br), e.b.irr);
	int k;
	if (ok)
		k = snprintf(line, sizeof(line), "eoi0 %s: in ipi ppr %x; after eoi ppr %x r%s; window %u us: ppr %x r%s; ih rptr %x -> %x; %u wr",
		             why, e.ppr0, e.a.ppr, ar, eoi0Us(e.t1), e.b.ppr, br, e.rp0, e.rp1, n);
	else
		k = snprintf(line, sizeof(line), "eoi0 %s: CPU 0 STILL IN after %u ms (t0 %s); after eoi ppr %x r%s; ih rptr %x now %x wptr %x; %u wr",
		             why, ms, e.t0 ? "set" : "NOT set", e.a.ppr, ar, e.rp0, mmioRead(0x10A0 + 0x83), mmioRead(0x10A0 + 0x84), n);
	uint32_t nf = n < arrsize(gEoi0Rec.first) ? n : arrsize(gEoi0Rec.first);
	k += snprintf(line + k, sizeof(line) - k, "; first");
	for (uint32_t i = 0; i < nf && k < static_cast<int>(sizeof(line)); i++)
		k += snprintf(line + k, sizeof(line) - k, " %x=%x@%u", gEoi0Rec.first[i].reg, gEoi0Rec.first[i].val, eoi0Us(gEoi0Rec.first[i].t));
	if (n > nf) {
		k += snprintf(line + k, sizeof(line) - k, "; last");
		uint32_t nl = n - nf < arrsize(gEoi0Rec.last) ? n - nf : arrsize(gEoi0Rec.last);
		for (uint32_t j = n - nl; j < n && k < static_cast<int>(sizeof(line)); j++) {
			auto &w = gEoi0Rec.last[j % arrsize(gEoi0Rec.last)];
			k += snprintf(line + k, sizeof(line) - k, " %x=%x@%u", w.reg, w.val, eoi0Us(w.t));
		}
	}
	panicKeep("%s", line);
	if (!ok)
		keepPanic();
	busy = false;
}

// One line per CPU that has anything besides the IPI in service or pending (CPU 0 always); with
// `keep` a compact copy goes to the panic text.
void lapicDump(const char *why, bool keep = false) {
	if (!gLapicOps || !*gLapicOps || !gMpCpusCall || !gCpuNumber) {
		LOG("lapic: %s: symbols missing", why);
		return;
	}
	for (auto &s : gLapic)
		s.done = false;
	uint64_t t0 = mach_absolute_time();
	uint32_t n = gMpCpusCall(~0ULL, 0 /* SYNC */, lapicSnapAction, nullptr);
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time() - t0, &ns);
	LOG("lapic: %s: %u cpus answered in %llu us (caller cpu %d)", why, n, ns / 1000, gCpuNumber());
	char sum[600];
	int k = snprintf(sum, sizeof(sum), "lapic %s: %u cpus%s", why, n, gLapic[0].done ? "" : ", cpu 0 NO ANSWER");
	for (int c = 0; c < 64; c++) {
		auto &s = gLapic[c];
		if (!s.done)
			continue;
		bool any = false;
		for (uint32_t i = 0; i < 8; i++)
			any |= s.irr[i] || (s.isr[i] & ~(i == 6 ? 1U << 30 : 0U));  // 0xDE = isr[6] bit 30
		if (c && !any)
			continue;
		char isr[200], irr[200];
		vectorList(isr, sizeof(isr), s.isr, 0xDE);
		vectorList(irr, sizeof(irr), s.irr);
		LOG("lapic: cpu %d id %x tpr %x ppr %x isr%s irr%s", c, s.id, s.tpr, s.ppr, isr, irr);
		if (k < static_cast<int>(sizeof(sum)))
			k += snprintf(sum + k, sizeof(sum) - k, "; c%d t%x i%s r%s", c, s.tpr, isr, irr);
		if (c == 0 && k < static_cast<int>(sizeof(sum)))  // 10-25 16:20: ec 0 = IER off, ier all ffffffff
			k += snprintf(sum + k, sizeof(sum) - k, " svr %x esr %x tmr7 %x %s ef %x ec %x%s",
			              s.svr, s.esr, s.tmr3, s.ext ? "xapic" : "x2apic/unk", s.ef, s.ec, s.ierFixed ? " IER FIXED" : "");

	}
	if (keep)
		panicKeep("%s", sum);
	else
		LOG("lapic sum %s", sum);
	// After an IER fix: does CPU 0 now drain the stuck device vectors?
	if (gLapic[0].ierFixed) {
		IOSleep(50);
		for (auto &s : gLapic)
			s.done = false;
		gMpCpusCall(1ULL, 0, lapicSnapAction, nullptr);
		char irr[200];
		vectorList(irr, sizeof(irr), gLapic[0].irr);
		panicKeep("ierfix %s: cpu 0 irr 50 ms after:%s", why, irr);
	}
	if (gLapic[0].done) {
		auto &q = gInt0;
		char rip[100] = " ?", bt[700] = "";
		int b = 0;
		if (q.ok)
			frameName(rip, sizeof(rip), q.rip);
		for (uint32_t i = 0; i < q.btLen && b < static_cast<int>(sizeof(bt)); i++)
			b += frameName(bt + b, sizeof(bt) - b, q.bt[i]);
		char line[900];
		snprintf(line, sizeof(line), "int0 %s:%s rip%s cs %llx fl %llx IF %d trap %x rsp %llx; il %d pl %d thr %llx; bt%s",
		         why, q.ok ? "" : " NO int_state", rip, q.cs, q.rflags, static_cast<int>((q.rflags >> 9) & 1), q.trapno,
		         q.rsp, q.intLevel, q.preempt, q.thread, b ? bt : " -");
		LOG("lapic: %s (flavor %x)", line, q.flavor);  // 10-25 16:45: answered (idle hlt), log only
	}
	if (keep && !gEoi0Off)
		eoi0Probe(why);
}

// 10-25 16:20: every snapshot so far ran INSIDE our 0xDE IPI handler, so CPU 0's PPR outside a
// handler was never seen, and CPU 0 was always idle in hlt. A thread bound to CPU 0 reads the LAPIC
// with interrupts off (A = real PPR/ISR), then runs 1 ms with interrupts ON (B: does the core take
// 71-78 while running code?), and if they are still pending writes one EOI and runs 1 ms more (C).
void *(*gCpuToProcessor)(int);
void *(*gThreadBind)(void *);
int (*gThreadBlock)(void *);

struct Cpu0Probe {
	LapicSnap a, b, c;
	uint64_t cr8;
	int cpu;
	bool ifWas, eoi;
	volatile bool done;
} gCpu0;

void lapicRead(LapicSnap &s) {
	auto rd = (*gLapicOps)->read;
	s.tpr = rd(0x08), s.ppr = rd(0x0A);
	for (uint32_t i = 0; i < 8; i++)
		s.isr[i] = rd(0x10 + i), s.irr[i] = rd(0x20 + i);
}

bool devicePending(const LapicSnap &s) {
	for (uint32_t i = 1; i < 6; i++)  // vectors 0x20-0xBF
		if (s.irr[i])
			return true;
	return false;
}

void cpu0ProbeThread(void *, wait_result_t) {
	auto &p = gCpu0;
	gThreadBind(gCpuToProcessor(0));
	gThreadBlock(nullptr);  // THREAD_CONTINUE_NULL: come back on CPU 0
	p.cpu = gCpuNumber();
	if (p.cpu == 0) {
		p.ifWas = ml_set_interrupts_enabled(false);
		uint64_t cr8;
		asm volatile("mov %%cr8, %0" : "=r"(cr8));
		p.cr8 = cr8;
		lapicRead(p.a);
		ml_set_interrupts_enabled(true);
		IODelay(1000);
		ml_set_interrupts_enabled(false);
		lapicRead(p.b);
		if (devicePending(p.b)) {
			(*gLapicOps)->write(0x0B, 0);
			p.eoi = true;
			ml_set_interrupts_enabled(true);
			IODelay(1000);
			ml_set_interrupts_enabled(false);
			lapicRead(p.c);
		}
		ml_set_interrupts_enabled(p.ifWas);
	}
	gThreadBind(nullptr);
	p.done = true;
}

void cpu0Probe(const char *why) {
	if (!gCpuToProcessor || !gThreadBind || !gThreadBlock || !gLapicOps || !*gLapicOps) {
		LOG("t0: %s: symbols missing", why);
		return;
	}
	static bool busy;
	if (busy) {  // last probe thread still not back: keep its result slot
		panicKeep("t0 %s: previous probe thread never returned", why);
		return;
	}
	busy = true;
	gCpu0 = {};
	uint32_t rp0 = mmioRead(0x10A0 + 0x83);
	thread_t t;
	if (kernel_thread_start(cpu0ProbeThread, nullptr, &t) != KERN_SUCCESS) {
		busy = false;
		return;
	}
	thread_deallocate(t);
	uint32_t ms = 0;
	while (!gCpu0.done && ms < 2000)
		IOSleep(10), ms += 10;
	uint32_t rp1 = mmioRead(0x10A0 + 0x83);
	if (!gCpu0.done) {
		panicKeep("t0 %s: thread bound to cpu 0 did NOT run in 2 s; ih rptr %x -> %x", why, rp0, rp1);
		return;
	}
	busy = false;
	auto &p = gCpu0;
	char ai[120], ar[120], bi[120], br[120], ci[120], cr[120], c[300] = "";
	vectorList(ai, sizeof(ai), p.a.isr), vectorList(ar, sizeof(ar), p.a.irr);
	vectorList(bi, sizeof(bi), p.b.isr), vectorList(br, sizeof(br), p.b.irr);
	if (p.eoi) {
		vectorList(ci, sizeof(ci), p.c.isr), vectorList(cr, sizeof(cr), p.c.irr);
		snprintf(c, sizeof(c), " eoi+1ms: ppr %x i%s r%s;", p.c.ppr, ci, cr);
	}
	panicKeep("t0 %s: cpu %d in %u ms if %d cr8 %llx; A tpr %x ppr %x i%s r%s; 1ms IF=1: ppr %x i%s r%s;%s ih rptr %x -> %x",
	          why, p.cpu, ms, p.ifWas, p.cr8, p.a.tpr, p.a.ppr, ai, ar, p.b.ppr, bi, br, c, rp0, rp1);
}

// IH ring 0 as the driver sees it: MMIO rptr/wptr vs the wptr WRITEBACK in RAM (what Apple's IRQ
// manager reads to find new entries; stale writeback = rptr stuck with no IRQ problem at all), and
// the pending entries decoded (client, src id, ring, vmid, src data).
void ihSnapshot(const char *why) {
	constexpr uint32_t Oss = 0x10A0;
	uint32_t cntl = mmioRead(Oss + 0x80), rp = mmioRead(Oss + 0x83), wp = mmioRead(Oss + 0x84);
	uint64_t rb = (static_cast<uint64_t>(mmioRead(Oss + 0x82)) << 32 | mmioRead(Oss + 0x81)) << 8;
	uint64_t wb = static_cast<uint64_t>(mmioRead(Oss + 0x85)) << 32 | mmioRead(Oss + 0x86);
	bool sane = [](uint64_t a) { return a && a < (64ULL << 30); }(rb);
	uint32_t wbVal = wb && wb < (64ULL << 30) ? ml_phys_read_64(wb & ~3ULL) : 0xFFFFFFFF;
	uint32_t mask = (4U << ((cntl >> 1) & 0x1F)) - 1;  // RB_SIZE = log2(dwords)
	char ent[700];
	int k = 0;
	for (uint32_t off = rp & ~0x1FU, i = 0; sane && off != (wp & mask & ~0x1FU) && i < 8; off = (off + 32) & mask, i++) {
		uint32_t d[8];
		for (uint32_t j = 0; j < 8; j++)
			d[j] = ml_phys_read_64(rb + off + 4 * j);
		k += snprintf(ent + k, sizeof(ent) - k, " %x:c%x s%x r%x v%x d%x,%x", off, d[0] & 0xFF, (d[0] >> 8) & 0xFF,
		              (d[0] >> 16) & 0xFF, (d[0] >> 24) & 0xF, d[4], d[5]);
	}
	panicKeep("ih %s: cntl %x rptr %x wptr %x wb@%llx=%x;%s", why, cntl, rp, wp, wb, wbVal, k ? ent : " none");
}

void logGpuHealth(const char *why) {
	uint32_t grbm = mmioRead(0x1260 + 0x0da4);
	uint32_t rlcCntl = mmioRead(0xA000 + 0x4c00), rlcPg = mmioRead(0xA000 + 0x4c43), rlcCgcg = mmioRead(0xA000 + 0x4c49),
	         gpm = mmioRead(0xA000 + 0x4e6e);
	uint32_t safe = mmioRead(0xA000 + 0x4ca0), smuSafe = mmioRead(0xA000 + 0x4c09);
	uint32_t fault = mmioRead(0x1260 + 0x15c8), fHi = mmioRead(0x1260 + 0x15ca), fLo = mmioRead(0x1260 + 0x15c9);
	uint32_t mmFault = mmioRead(0x1A000 + 0x70c);
	uint32_t gb = mmioRead(0x1260 + 0x13de), sdmaGb = mmioRead(0x1260 + 0x001e);
	uint32_t gl2c = mmioRead(0xA000 + 0x2e03), gl2a = mmioRead(0xA000 + 0x2e21);
	LOG("gpuhlt %s: GRBM %x RLC %x PG %x CGCG %x GPM %x SAFE %x/%x FAULT %x@%x_%08x MMFLT %x GB %x/%x GL2 %x/%x",
	    why, grbm, rlcCntl, rlcPg, rlcCgcg, gpm, safe, smuSafe, fault, fHi, fLo, mmFault, gb, sdmaGb, gl2c, gl2a);
}

// -rmbsubmitscan: same census, but user command buffers DO reach the GPU. User VMIDs get their page
// tables only when the first Metal client (login window) starts, ~5 s after the first WindowServer
// buffer, and the NVMe/xHCI die ~2 s later: so poll the user contexts every 50 ms for 90 s, scan a
// VMID the moment its base changes, and rescan the live ones every second.
void submitScanThread(void *, wait_result_t) {
	bool doLapic = checkKernelArgument("-rmblapicscan");
	IOSleep(300);
	ptScan("+0.3 s after first submit");
	mmhubDump("+0.3 s");
	logGpuHealth("+0.3 s");
	char irq[160];
	gpuIrqState(irq, sizeof(irq));
	LOG("irq: +0.3 s: %s", irq);
	if (doLapic)
		lapicDump("+0.3 s baseline");
	char tg[600];
	pciIrqTargets(tg, sizeof(tg));
	LOG("targets: gpu %s; %s", irq, tg);  // 10-25 15:40: all MSIs → APIC 0, vectors 71-78
	ihSnapshot("+0.3 s");
	diskLogSync(100);
	uint64_t seen[16] {};
	uint32_t lastRp = ~0U, lastWp = ~0U, stuck = 0, lapicDumps = 0, firstStuck = ~0U;
	uint32_t lastFault = 0, lastMmFault = 0, lastPg = ~0u, lastCgcg = ~0u, lastGl2c = ~0u, lastGb = ~0u, lastSdmaGb = ~0u;
	bool wasGcFfff = false;
	bool periodicPt = checkKernelArgument("-rmbptperiodic");
	for (uint32_t tick = 0; tick < 12000; tick++) {
		IOSleep(50);
		uint32_t grbm = mmioRead(0x1260 + 0x0da4);
		bool gcFfff = (grbm == 0xFFFFFFFF);
		if (gcFfff != wasGcFfff) {
			wasGcFfff = gcFfff;
			logGpuHealth(gcFfff ? "gc-ffff-enter" : "gc-ffff-exit");
			mmhubDump(gcFfff ? "gc-ffff-enter" : "gc-ffff-exit");
			diskLogSync(50);
		}
		if (gcFfff)
			continue;
		uint32_t flt = mmioRead(0x1260 + 0x15c8);
		uint32_t mmFlt = mmioRead(0x1A000 + 0x70c);
		bool newGcvFlt = flt && flt != 0xFFFFFFFF && flt != lastFault;
		bool newMmFlt = mmFlt && mmFlt != 0xFFFFFFFF && mmFlt != lastMmFault;
		if (newGcvFlt || newMmFlt) {
			static uint32_t faultDumps = 0;
			if (newGcvFlt)
				lastFault = flt;
			if (newMmFlt)
				lastMmFault = mmFlt;
			logGpuHealth("vmfault");
			mmhubDump("vmfault");
			if (newGcvFlt && faultDumps++ < 2) {
				uint64_t fPage = (static_cast<uint64_t>(mmioRead(0x1260 + 0x15ca) & 0xF) << 32) |
				                 mmioRead(0x1260 + 0x15c9);
				vmFaultDump(flt, fPage);
			}
			diskLogSync(50);
		}
		// Once a second: IH ring0 read/write pointers (does the GPU still post interrupts, does the
		// driver still consume them) + the GPU's INTx/MSI state.
		if (tick % 20 == 0) {
			uint32_t pg = mmioRead(0xA000 + 0x4c43), cgcg = mmioRead(0xA000 + 0x4c49), gl2c = mmioRead(0xA000 + 0x2e03);
			uint32_t gb = mmioRead(0x1260 + 0x13de), sdmaGb = mmioRead(0x1260 + 0x001e);
			if (pg != lastPg || cgcg != lastCgcg || gl2c != lastGl2c || gb != lastGb || sdmaGb != lastSdmaGb) {
				lastPg = pg;
				lastCgcg = cgcg;
				lastGl2c = gl2c;
				lastGb = gb;
				lastSdmaGb = sdmaGb;
				logGpuHealth("state-chg");
				diskLogSync(50);
			}
			uint32_t rp = mmioRead(0x10A0 + 0x83), wp = mmioRead(0x10A0 + 0x84);
			if (rp != lastRp && stuck >= 2)
				panicKeep("irq: rptr moved %x -> %x (wptr %x) after %u s stuck", lastRp, rp, wp, stuck);
			if (tick % 200 == 0 || (wp & 1) || stuck >= 2) {
				char irq[160];
				gpuIrqState(irq, sizeof(irq));
				uint32_t fc, fe, fs;
				ihFlushStats(fc, fe, fs);
				LOG("irq: tick %u IH ring0 rptr %x wptr %x%s; flush %u calls %u entries %u stale; %s", tick, rp, wp,
				    wp & 1 ? " OVERFLOW" : "", fc, fe, fs, irq);
			}
			// Entries pending and rptr not moving for 2 s = driver stopped taking GPU interrupts:
			// snapshot the LAPICs then and 5 s later.
			stuck = rp == lastRp && (wp & ~1U) != rp ? stuck + 1 : 0;
			lastRp = rp, lastWp = wp;
			// Snapshots at the first 2 s stall, then 5 s and 10 s later whether or not rptr moved
			// (the stall panic comes ~15 s after the disk dies).
			if (stuck == 2 && lapicDumps == 0)
				firstStuck = tick;
			if (lapicDumps < 3 && firstStuck != ~0U && tick == firstStuck + lapicDumps * 100) {
				static const char *const names[] {"stall+0", "stall+5s", "stall+10s"};
				ihSnapshot(names[lapicDumps]);
				if (doLapic)
					lapicDump(names[lapicDumps], true);
				// 10-25 16:40 t0 RESULT: a thread bound to cpu 0 never ran (2 s, still not at +5 s) → probe off.
				lapicDumps++;
			}
		}
		for (uint32_t v = 1; v < 16; v++) {
			uint64_t base = ptVmidBase(v);
			bool changed = base != seen[v];
			seen[v] = base;
			if (base && (changed || (periodicPt && tick % 100 == 0))) {
				if (changed) {
					LOG("ptscan: vmid %u now live, base %llx (tick %u)", v, base, tick);
					mmhubDump("gc vmid live");
				}
				ptScanVmid(v, !changed);
				if (changed)
					diskLogSync(50);
			}
		}
	}
	LOG("ptscan: watch over");
}

uint64_t wrapAccelSubmitScan(uint64_t self, uint64_t desc) {
	static uint32_t submits;
	if (++submits <= 5)
		LOG("submitscan: user command buffer #%u (chan %llx)", submits, self);
	if (submits == 1) {
		ptScan("before first user command buffer");
		logGpuHealth("before first submit");
		diskLogSync(150);
		thread_t t;
		if (kernel_thread_start(submitScanThread, nullptr, &t) == KERN_SUCCESS)
			thread_deallocate(t);
	}
	return reinterpret_cast<uint64_t (*)(uint64_t, uint64_t)>(orgAccelSubmitCommands)(self, desc);
}

// Patch AMDRadeonX6000_AMDGraphicsAccelerator::populateAccelConfig IOAccelConfig+0x8 bit 10
// (0x00000400 = isLowPower=1) so Metal apps prefer RTX 5060 (`-rmbnoigpulowpower` disables).
// NOTE: Keep bit 26/27 (0x04000000/0x08000000) OFF as Apple intended — enabling bit 26/27 globally
// makes IOAccelResource2::newResourceWithOptions() pool CPU-mapped 0x80 staging buffers on AMD,
// which causes stale/duplicated icons in macOS 26 Spotlight/Apps. Our allocPooledGttSysMem() uses
// accel+0xb60 directly (initialized unconditionally by IOGraphicsAccelerator2::start()) only for
// 0x88 GPU overflow memory without touching bit 26/27.
void patchIgpuLowPower(mach_vm_address_t address, size_t size) {
	if (checkKernelArgument("-rmbnoigpulowpower")) {
		LOG("accelcfg: isLowPower disabled (-rmbnoigpulowpower)");
		return;
	}
	// AMDRadeonX6000_AMDGraphicsAccelerator::populateAccelConfig:
	//   movl 0x8(%rbx), %ecx; orl $0x30804200, %ecx; movl %ecx, 0x8(%rbx)
	static const uint8_t find[] {0x8b, 0x4b, 0x08, 0x81, 0xc9, 0x00, 0x42, 0x80, 0x30, 0x89, 0x4b, 0x08};
	auto p = reinterpret_cast<uint8_t *>(address);
	size_t at = 0, hits = 0;
	for (size_t i = 0; i + sizeof(find) <= size; i++) {
		if (!memcmp(p + i, find, sizeof(find))) {
			at = i;
			hits++;
		}
	}
	if (hits != 1) {
		LOG("accelcfg: populateAccelConfig pattern found %zu times (want 1) - not patched", hits);
		return;
	}
	if (MachInfo::setKernelWriting(true, KernelPatcher::kernelWriteLock) != KERN_SUCCESS) {
		LOG("accelcfg: kernel writing failed");
		return;
	}
	p[at + 6] = 0x46;  // set bit 10 = 0x00000400 (isLowPower=1), keep high byte 0x30 intact
	MachInfo::setKernelWriting(false, KernelPatcher::kernelWriteLock);
	LOG("accelcfg: populateAccelConfig @%llx+%zx flags 0x30804200 -> 0x30804600 (isLowPower=1)", address, at);
}

void probeRouteAccel(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	gAccelBase = address;
	patchIgpuLowPower(address, size);
	gKeepScanoutDcc = checkKernelArgument("-rmbscandcc");
	gAllowStb = checkKernelArgument("-rmballowstb");
	gGetHWChannelEngineRing = patcher.solveSymbol(index,
		"__ZN26AMDRadeonX6000_AMDHardware12getHWChannelE20_eAMD_HW_ENGINE_TYPE18_eAMD_HW_RING_TYPE", address, size);
	patcher.clearError();
	KernelPatcher::RouteRequest reqs[] {
		{"__ZN26AMDRadeonX6000_AMDHWMemory4initEP30AMDRadeonX6000_IAMDHWInterface", wrapHWMemInit, orgHWMemInit},
		{"__ZN26AMDRadeonX6000_AMDHWMemory12initVRAMInfoEv", wrapInitVRAMInfo, orgInitVRAMInfo},
		{"__ZN26AMDRadeonX6000_AMDHWMemory17enableAllocationsEv", wrapEnableAllocations, orgEnableAllocations},
		{"__ZN26AMDRadeonX6000_AMDHardware21setReservedVRAMOffsetEyy", wrapSetReservedVRAMOffset, orgSetReservedVRAMOffset},
		{"__ZN26AMDRadeonX6000_AMDHardware18updateHWInfoClocksEv", wrapUpdateHWInfoClocks, orgUpdateHWInfoClocks},
		{"__ZNK36AMDRadeonX6000_AMDAccelResourceAddr221shouldAllocScanoutDccEjjjj", wrapShouldAllocScanoutDcc, orgShouldAllocScanoutDcc},
		{"__ZN32AMDRadeonX6000_AMDNavi23Hardware11collect_stbEP10AmdStbInfo", wrapCollectStb, orgCollectStb},
		{"__ZN37AMDRadeonX6000_AMDGraphicsAccelerator9powerUpHWEv", wrap_AccelPowerUpHW, org_AccelPowerUpHW},
		{"__ZN32AMDRadeonX6000_AMDNavi23Hardware7powerUpEv", wrap_Navi23HwPowerUp, org_Navi23HwPowerUp},
		{"__ZN26AMDRadeonX6000_AMDHWMemory15setVirtualSpaceEP18IOMemoryDescriptor", wrap_HWMemSetVirtualSpace, org_HWMemSetVirtualSpace},
		{"__ZN32AMDRadeonX6000_AMDGFX10PM4Engine7doStartEb", wrap_PM4DoStart, org_PM4DoStart},
		{"__ZN30AMDRadeonX6000_AMDKIQHWChannel14submitKIQFrameEv", wrapSubmitKIQFrame, orgSubmitKIQFrame},
		{"__ZN32AMDRadeonX6000_AMDGFX10PM4Engine14initComputeMQDE18_eAMD_HW_RING_TYPE", wrap_PM4InitComputeMQD, org_PM4InitComputeMQD},
		{"__ZN32AMDRadeonX6000_AMDGFX10PM4Engine15initGraphicsMQDEv", wrap_PM4InitGraphicsMQD, org_PM4InitGraphicsMQD},
		{"__ZN35AMDRadeonX6000_AMDGFX10KIQHWChannel8startKIQEyyPK18AMD_PM4_QUEUE_SPECPj", wrapStartKIQ},
		{"__ZN35AMDRadeonX6000_AMDGFX10KIQHWChannel21submitMapQueuesPacketE18_eAMD_HW_RING_TYPEjyPK18AMD_PM4_QUEUE_SPECy", wrap_KIQMapQueues, org_KIQMapQueues},
		{"__ZN32AMDRadeonX6000_AMDGFX10PM4Engine18waitForActiveValueE18_eAMD_HW_RING_TYPEbb", wrap_PM4WaitForActive, org_PM4WaitForActive},
		{"__ZN26AMDRadeonX6000_AMDHWMemory17adjustVRAMAddressEy", wrapAdjustVRAMAddress},
		{"__ZN26AMDRadeonX6000_AMDHardware16powerUpHWEnginesEv", wrapPowerUpHWEngines},
		{"__ZN28AMDRadeonX6000_AMDRTHardware12getHWChannelE18_eAMD_CHANNEL_TYPE11SS_PRIORITYj", wrapRTGetHWChannel, orgRTGetHWChannel},
		{"__ZN26AMDRadeonX6000_AMDHardware14startHWEnginesEv", wrapStartHWEngines},
		{"__ZN33AMDRadeonX6000_AMDGFX10SDMAEngine5resetE18_eAMD_HW_RING_TYPEPj", wrapSdmaReset, orgSdmaReset},
		{"__ZN26AMDRadeonX6000_AMDHardware13resetHardwareEjPj", wrapResetHardware, orgResetHardware},
		{"__ZN31AMDRadeonX6000_AMDAccelResource15pageOnOffBufferEP13_UBM_SURFINFOS1_P16IOAccelMemoryMapS3_jP10_UBM_RECTLS5_", wrapPageOnOff, orgPageOnOff},
		{"__ZN35AMDRadeonX6000_AMDAtomicBlitManager9doStretchEP16_UBM_STRETCHINFOPK11ABM_OPTIONS", wrapUbmOp<&orgDoStretch, 'S'>, orgDoStretch},
		{"__ZN35AMDRadeonX6000_AMDAtomicBlitManager7doClearEP14_UBM_CLEARINFOPK11ABM_OPTIONS", wrapUbmOp<&orgDoClear, 'C'>, orgDoClear},
		{"__ZN35AMDRadeonX6000_AMDAtomicBlitManager8doExpandEP15_UBM_EXPANDINFOPK11ABM_OPTIONS", wrapUbmOp<&orgDoExpand, 'E'>, orgDoExpand},
	};
	route(patcher, index, address, size, reqs, arrsize(reqs));
	{
		KernelPatcher::RouteRequest flipReq {
			"__ZN27AMDRadeonX6000_AMDHWDisplay29getDisplayPipeTransactionFlipEjP16IOAccelResource2S1_17_eAMDSwapIntervalP14_AMD_PIPE_FLIPb42AMDAccelDisplayPipeTransactionPipeRotationS4_",
			wrapGetDisplayFlip, orgGetDisplayFlip};
		bool fok = patcher.routeMultiple(index, &flipReq, 1, address, size);
		patcher.clearError();
		if (fok) gGttFlipHooked = 1;
		LOG("gttoverflow: AMDHWDisplay::getDisplayPipeTransactionFlip guard %s (accel)", fok ? "installed" : "skipped");
	}
	{
		KernelPatcher::RouteRequest zeroReq {
			"__ZN31AMDRadeonX6000_AMDAccelResource13zeroVidMemoryEP12IOAccelEventy",
			wrapZeroVidMemory, orgZeroVidMemory};
		bool zok = patcher.routeMultiple(index, &zeroReq, 1, address, size);
		patcher.clearError();
		if (zok) gGttZeroHooked = 1;
		LOG("gttoverflow: AMDAccelResource::zeroVidMemory SysMemory-clear hook %s", zok ? "installed" : "FAILED");
	}
	if (!checkKernelArgument("-rmbnoalloclow")) {
		static bool allocSysctlReg;
		if (!allocSysctlReg) {
			allocSysctlReg = true;
			sysctl_register_oid(&sysctl__debug_rmb_alloclow_events);
			sysctl_register_oid(&sysctl__debug_rmb_alloclow_ok);
			sysctl_register_oid(&sysctl__debug_rmb_alloclarge_calls);
			sysctl_register_oid(&sysctl__debug_rmb_alloclarge_fails);
		}
		gAllocLowOnly = checkKernelArgument("-rmballoclowonly");
		gAllocPhysicalStart = patcher.solveSymbol(index,
			"__ZN32AMDRadeonX6000_AMDAccelVidMemory13allocPhysicalEv", address, size);
		patcher.clearError();
		auto deallocPhys = patcher.solveSymbol(index,
			"__ZN32AMDRadeonX6000_AMDAccelVidMemory15deallocPhysicalEv", address, size);
		patcher.clearError();
		gAllocPhysicalEnd = (deallocPhys > gAllocPhysicalStart && deallocPhys - gAllocPhysicalStart <= 0x2000)
			? deallocPhys : (gAllocPhysicalStart ? gAllocPhysicalStart + 0x500 : 0);
		gAllocateNonContiguousByType = patcher.solveSymbol(index,
			"__ZN26AMDRadeonX6000_AMDHWMemory21allocateNonContiguousEP16AMDMemoryElementyy28_eAMD_MEMORY_ALLOCATION_TYPEbby15_eOP_ORIGINATOR9_eOP_TYPE",
			address, size);
		patcher.clearError();
		if (gAllocPhysicalStart && gAllocateNonContiguousByType) {
			KernelPatcher::RouteRequest allocReq {
				"__ZN26AMDRadeonX6000_AMDHWMemory19allocateLargeBlocksEP16AMDMemoryElementyyy15_eOP_ORIGINATOR9_eOP_TYPEb",
				wrapAllocateLargeBlocks, orgAllocateLargeBlocks};
			bool ok = patcher.routeMultiple(index, &allocReq, 1, address, size);
			patcher.clearError();
			LOG("alloclow: %s (type=%u, allocPhysical +%llx..+%llx)",
			    ok ? "installed" : "FAILED", gAllocLowOnly ? 0u : 2u,
			    gAllocPhysicalStart - address, gAllocPhysicalEnd - address);
		} else {
			LOG("alloclow: skipped (symbols missing: phys=%d noncontig=%d)",
			    gAllocPhysicalStart != 0, gAllocateNonContiguousByType != 0);
		}
	} else {
		LOG("alloclow: disabled (-rmbnoalloclow)");
	}
	if (checkKernelArgument("-rmbnosubmit")) {
		KernelPatcher::RouteRequest req {"__ZN30AMDRadeonX6000_AMDAccelChannel14submitCommandsEP24IOAccelCommandDescriptor",
			wrapAccelSubmitCommands, orgAccelSubmitCommands};
		route(patcher, index, address, size, &req, 1);
		LOG("nosubmit: user command submission DISABLED");
	} else if (checkKernelArgument("-rmbsubmitscan")) {
		KernelPatcher::RouteRequest req {"__ZN30AMDRadeonX6000_AMDAccelChannel14submitCommandsEP24IOAccelCommandDescriptor",
			wrapAccelSubmitScan, orgAccelSubmitCommands};
		route(patcher, index, address, size, &req, 1);
		gLapicOps = reinterpret_cast<LapicOps **>(patcher.solveSymbol(KernelPatcher::KernelID, "_lapic_ops"));
		gMpCpusCall = reinterpret_cast<decltype(gMpCpusCall)>(patcher.solveSymbol(KernelPatcher::KernelID, "_mp_cpus_call"));
		gCpuNumber = reinterpret_cast<decltype(gCpuNumber)>(patcher.solveSymbol(KernelPatcher::KernelID, "_cpu_number"));
		gIsX2apic = reinterpret_cast<int *>(patcher.solveSymbol(KernelPatcher::KernelID, "_is_x2apic"));
		gIerFix = !checkKernelArgument("-rmbnoierfix");
		gEoi0Off = checkKernelArgument("-rmbnoeoi0");
		patcher.clearError();
		gCpuToProcessor = reinterpret_cast<decltype(gCpuToProcessor)>(patcher.solveSymbol(KernelPatcher::KernelID, "_cpu_to_processor"));
		gThreadBind = reinterpret_cast<decltype(gThreadBind)>(patcher.solveSymbol(KernelPatcher::KernelID, "_thread_bind"));
		gThreadBlock = reinterpret_cast<decltype(gThreadBlock)>(patcher.solveSymbol(KernelPatcher::KernelID, "_thread_block"));
		patcher.clearError();
		gKextSummaries = reinterpret_cast<KextSummaryHeader **>(patcher.solveSymbol(KernelPatcher::KernelID, "_gLoadedKextSummaries"));
		patcher.clearError();
		LOG("submitscan: page-table census around the first user command buffer");
	}
	gTotalFreeMemFn = patcher.solveSymbol(index,
		"__ZN26AMDRadeonX6000_AMDHWMemory15totalFreeMemoryEv", address, size);
	patcher.clearError();
	int argWs = 0;
	if (PE_parse_boot_argn("rmbworkingset", &argWs, sizeof(argWs)) && argWs >= 512 && argWs <= 8192) {
		gWorkingSetMb = argWs;
		KernelPatcher::RouteRequest wsReqs[] {
			{"__ZN37AMDRadeonX6000_AMDGraphicsAccelerator19populateAccelConfigEP13IOAccelConfig",
			 wrapPopulateAccelConfig, orgPopulateAccelConfig},
			{"__ZN37AMDRadeonX6000_AMDGraphicsAccelerator18totalTextureMemoryEv",
			 wrapTotalTextureMemory, orgTotalTextureMemory},
		};
		bool wsOk = patcher.routeMultiple(index, wsReqs, arrsize(wsReqs), address, size);
		patcher.clearError();
		LOG("workingset: rmbworkingset=%d MB hooks %s", gWorkingSetMb, wsOk ? "installed" : "FAILED");
	}
	int argShim = 0;
	if (PE_parse_boot_argn("rmbqcshim", &argShim, sizeof(argShim)) && argShim != 0 &&
	    !checkKernelArgument("-rmbnoqcshim")) {
		gQcShimWanted = 1;
		KernelPatcher::RouteRequest bReq {
			"__ZN42AMDRadeonX6000_AMDGFX10GraphicsAccelerator20setDriverBundleNamesEv",
			wrapSetDriverBundleNames, orgSetDriverBundleNames};
		patcher.routeMultiple(index, &bReq, 1, address, size);
		patcher.clearError();
		KernelPatcher::RouteRequest cpReqs[] {
			{"__ZNK15IORegistryEntry12copyPropertyEPKc", wrapCopyPropertyCStr, orgCopyPropertyCStr},
			{"__ZNK15IORegistryEntry12copyPropertyEPK8OSSymbol", wrapCopyPropertySym, orgCopyPropertySym},
		};
		bool cpOk = patcher.routeMultiple(KernelPatcher::KernelID, cpReqs, arrsize(cpReqs));
		patcher.clearError();
		gQcShimApplied = cpOk ? 1 : 0;
		LOG("qcshim: WindowServer-only AMD610MShim copyProperty hook %s", cpOk ? "installed" : "FAILED");
	}
	LOG("accel probes installed");
}

void probeRouteIOAccel(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	int argMode = 0;
	if (PE_parse_boot_argn("rmbgttoverflow", &argMode, sizeof(argMode)))
		gGttOverflow = (argMode >= 0 && argMode <= 3) ? argMode : 0;
	else if (checkKernelArgument("-rmbgttoverflow"))
		gGttOverflow = 1;
	int argMinKb = 64;
	if (PE_parse_boot_argn("rmbgttminkb", &argMinKb, sizeof(argMinKb)) && argMinKb >= 0)
		gGttMinKb = argMinKb;
	int argWsDisp = 0;
	if (PE_parse_boot_argn("rmbgttwsdisp", &argWsDisp, sizeof(argWsDisp)))
		gGttWsDisp = argWsDisp ? 1 : 0;
	int argWsVram = 1;
	if (checkKernelArgument("-rmbnowsvram"))
		gGttWsVram = 0;
	else if (PE_parse_boot_argn("rmbgttwsvram", &argWsVram, sizeof(argWsVram)))
		gGttWsVram = argWsVram ? 1 : 0;
	int argWsCap = 180;
	if (PE_parse_boot_argn("rmbgttwscap", &argWsCap, sizeof(argWsCap)) && argWsCap >= 64 && argWsCap <= 448)
		gGttWsCapMb = argWsCap;
	int argFlag = 0;
	if (PE_parse_boot_argn("rmbgttpool", &argFlag, sizeof(argFlag)))
		gGttPool = argFlag ? 1 : 0;
	if (PE_parse_boot_argn("rmbgttmapreuse", &argFlag, sizeof(argFlag)))
		gGttMapReuse = argFlag ? 1 : 0;
	if (PE_parse_boot_argn("rmbgttkeepback", &argFlag, sizeof(argFlag)))
		gGttKeepBacking = argFlag ? 1 : 0;
	if (PE_parse_boot_argn("rmbgttcpuzero", &argFlag, sizeof(argFlag)))
		gGttCpuZero = argFlag ? 1 : 0;
	if (PE_parse_boot_argn("rmbgttprunemaps", &argFlag, sizeof(argFlag)) && argFlag >= 0 && argFlag <= 2)
		gGttPruneMaps = argFlag;
	if (PE_parse_boot_argn("rmbgttgpuzero", &argFlag, sizeof(argFlag)))
		gGttGpuZero = argFlag ? 1 : 0;
	if (PE_parse_boot_argn("rmbgttopts", &argFlag, sizeof(argFlag)) && argFlag > 0)
		gGttOpts = argFlag;
	if (PE_parse_boot_argn("rmbgttwire", &argFlag, sizeof(argFlag)))
		gGttWire = argFlag ? 1 : 0;
	static bool gttSysctlReg;
	if (!gttSysctlReg) {
		gttSysctlReg = true;
		sysctl_register_oid(&sysctl__debug_rmb_gttoverflow);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_min_kb);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_ws_disp);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_ws_vram);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_ws_cap_mb);
		sysctl_register_oid(&sysctl__debug_rmb_vram_free_mb);
		sysctl_register_oid(&sysctl__debug_rmb_vram_used_mb);
		sysctl_register_oid(&sysctl__debug_rmb_workingset_mb);
		sysctl_register_oid(&sysctl__debug_rmb_qcshim_hits);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_pool);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_mapreuse);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_keepback);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_cpuzero);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_prune_maps);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_gpuzero);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_opts);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_wire);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_hooked);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_flip_hooked);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_zero_hooked);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_routed);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_routed_mb);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_routed_c0);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_routed_disp);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_pool_hits);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_pool_misses);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skipped);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skip_disp);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skip_nofb);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skip_small);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skip_ws);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skip_ws_vram);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_skip_back);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_need_zero);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_cpu_zeroes);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_cpu_zero_fails);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_maps_pruned);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_gpu_zeroes);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_zero_skip);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_fails);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_flip_rej);
		sysctl_register_oid(&sysctl__debug_rmb_gtt_scanout_wh);
	}
	gSysMemWithOptions = patcher.solveSymbol(index,
		"__ZN16IOAccelSysMemory11withOptionsEP22IOGraphicsAccelerator2P4taskP14IOAccelShared2P16IOAccelResource2jyb",
		address, size);
	patcher.clearError();
	gSysMemFlushCache = patcher.solveSymbol(index,
		"__ZN16IOAccelSysMemory25flushProcessorCacheForOutEv",
		address, size);
	patcher.clearError();
	gPruneOrphanedMaps = patcher.solveSymbol(index,
		"__ZN13IOAccelMemory21pruneOrphanedMappingsEv",
		address, size);
	patcher.clearError();
	KernelPatcher::RouteRequest req {
		"__ZN16IOAccelResource211allocMemoryEP14IOAccelShared2",
		wrapIOAccelAllocMemory, orgIOAccelAllocMemory};
	bool ok = patcher.routeMultiple(index, &req, 1, address, size);
	patcher.clearError();
	gGttHooked = (ok && gSysMemWithOptions) ? 1 : 0;
	LOG("gttoverflow v2.5+: IOAccelResource2::allocMemory %s (sysMemWithOpts=%d, flush=%d, prune=%d, mode=%d, minKb=%d, wsDisp=%d, wsVram=%d/%dMB, pool=%d, mapReuse=%d, keepBack=%d, cpuZero=%d, pruneMaps=%d, gpuZero=%d, opts=%#x, wire=%d)",
	    ok ? "hooked" : "FAILED", gSysMemWithOptions != 0, gSysMemFlushCache != 0, gPruneOrphanedMaps != 0,
	    gGttOverflow, gGttMinKb, gGttWsDisp, gGttWsVram, gGttWsCapMb, gGttPool, gGttMapReuse, gGttKeepBacking,
	    gGttCpuZero, gGttPruneMaps, gGttGpuZero, gGttOpts, gGttWire);
}
