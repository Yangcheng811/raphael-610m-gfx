//
//  Userspace code-page patches via cs_validate_page / cs_validate_range:
//  1. pipeBankXor 0 (`HwlComputePipeBankXor` in AMDRadeonX6000MTLDriver & GLDriver): fixes >=72 px
//     texture XOR scramble on RDNA2 APUs for both Metal and OpenGL. Opt-out: `-rmbnoxor0`.
//  2. GE_PC_ALLOC 0x3ff -> 0x7e (`amdMtl_GFX10_InitStaticHwRegs`, ported from RLuf 610M patch 0035):
//     disables parameter-cache oversubscription (OVERSUB_EN=0, 64 lines like Mesa on <=2 CU RDNA2)
//     to prevent 2-CU Metal 3D wave-launch hangs. Opt-out: `-rmbnopcalloc7e`.
//  3. displaypolicyd GMUX platform-table bypass (`getPlatformDataForBoardID` & `getPlatformData`):
//     on MacBookPro15,1/15,3/16,1/16,4 SMBIOS, `/usr/libexec/displaypolicyd` matches its GMUX
//     board-id table (setting gHasMux=1) and spins forever waiting for `AppleMuxControl` without
//     ever bringing AMDRadeonX6000 FB[0] online (backlight-on black screen). NOPing the matched-
//     entry loads (`movq 0x18(%rcx),%r15` / `movq 0x18(%r14),%rbx`) makes both functions return
//     the stock default non-GMUX platform struct (identical to MacPro7,1) while keeping
//     MacBookPro16,1 SMBIOS, Battery Low Power Mode, and 240 Hz ProMotion eDP working.
//     Opt-out: `-rmbnodpdpatch`.
//

#include <Headers/kern_api.hpp>
#include <Headers/kern_mach.hpp>
#include "rmb.hpp"

namespace {

// 1. HwlComputePipeBankXor -> 0 (covers both AMDRadeonX6000MTLDriver and AMDRadeonX6000GLDriver)
// movslq (%rdi,%rax,4),%rax; add %rdi,%rax; mov 4(%rsi),%esi; and $7,%esi;
// [mov (%rax,%rsi,4),%eax; add $2,%cl; shl %cl,%eax] -> xor %eax,%eax + nops; mov %eax,4(%rdx)
const uint8_t xorPat[] {0x48, 0x63, 0x04, 0x87, 0x48, 0x01, 0xf8, 0x8b, 0x76, 0x04, 0x83, 0xe6, 0x07, 0x8b,
                        0x04, 0xb0, 0x80, 0xc1, 0x02, 0xd3, 0xe0, 0x89, 0x42, 0x04};
const uint8_t xorRep[] {0x31, 0xc0, 0x0f, 0x1f, 0x40, 0x00, 0x66, 0x90};
constexpr size_t xorRepOff = 13;

// 2. GE_PC_ALLOC 0x3ff -> 0x7e (2-CU wave-launch hang fix, RLuf patch 0035):
//    - AMDRadeonX6000MTLDriver: amdMtl_GFX10_InitStaticHwRegs (0x107ec3 on Tahoe 25G422): andl 0xac(%rdi),%eax
//    - AMDRadeonX6000GLDriver:  _glrAMD_GFX10_InitGfxHwRegs   (0x02badb on Tahoe 25G422): andl 0xac(%r14),%eax
const uint8_t pcAllocPat[] {0xb8, 0xff, 0x03, 0x00, 0x00, 0x23, 0x87, 0xac, 0x00,
                            0x00, 0x00, 0x8d, 0x04, 0x45, 0x01, 0x00, 0x00, 0x00};
const uint8_t pcAllocRep[] {0xb8, 0x3f, 0x00, 0x00, 0x00, 0x23, 0x87, 0xac, 0x00,
                            0x00, 0x00, 0x8d, 0x04, 0x45, 0x00, 0x00, 0x00, 0x00};
const uint8_t pcAllocGlPat[] {0xb8, 0xff, 0x03, 0x00, 0x00, 0x41, 0x23, 0x86, 0xac, 0x00,
                              0x00, 0x00, 0x8d, 0x04, 0x45, 0x01, 0x00, 0x00, 0x00};
const uint8_t pcAllocGlRep[] {0xb8, 0x3f, 0x00, 0x00, 0x00, 0x41, 0x23, 0x86, 0xac, 0x00,
                              0x00, 0x00, 0x8d, 0x04, 0x45, 0x00, 0x00, 0x00, 0x00};

// 3. displaypolicyd platformSupport.c GMUX bypass (both sites in __TEXT page 0x25000):
//    Site A (getPlatformDataForBoardID @ 0x25e96): NOP `movq 0x18(%rcx), %r15` (+14) -> returns default non-GMUX struct
const uint8_t dpdPatA[21] {
    0x48, 0x8b, 0x09, 0x48, 0x85, 0xc9, 0x74, 0x0a, 0x48, 0x3b, 0x41,
    0x10, 0x75, 0xf2, 0x4c, 0x8b, 0x79, 0x18, 0x4d, 0x85, 0xff,
};
constexpr size_t dpdNopOffA = 14;
//    Site B (getPlatformData @ 0x25fd3): NOP `movq 0x18(%r14), %rbx` (+4) -> returns default non-GMUX struct
const uint8_t dpdPatB[25] {
    0x85, 0xc0, 0x75, 0xdd, 0x49, 0x8b, 0x5e, 0x18, 0x48, 0x85, 0xdb, 0x4c, 0x8d,
    0x25, 0x83, 0x7f, 0x02, 0x00, 0x4c, 0x0f, 0x45, 0xe3, 0x4d, 0x89, 0x2c,
};
constexpr size_t dpdNopOffB = 4;
const uint8_t nop4[4] {0x90, 0x90, 0x90, 0x90};

// 4. About This Mac dual-GPU display (`System Information.app` & `AboutExtension.appex` SPInfoDisplayList init):
//    When a second GPU has no connected display (e.g. headless RTX 5060 alongside 610M eDP), macOS normally
//    only shows it on the second line (`altGfxDisplayName`) if `spdisplays_automatic_graphics_switching == supported`
//    AND `sppci_bus == spdisplays_builtin` AND `sppci_device_type == spdisplays_gpu`.
//    NOPing the first two `je` jumps (69 bytes apart on the same 4K page in both binaries; retain/release
//    counts remain balanced at the shared cleanup block) keeps the `spdisplays_gpu` check intact and shows
//    both GPUs natively in About This Mac and System Settings -> General -> About. Opt-out: `-rmbnoaboutdualgpu`.
const uint8_t aboutPat1[15] {
    0x84, 0xc0, 0x0f, 0x84, 0x32, 0x01, 0x00, 0x00, 0x48, 0x8b, 0xbd, 0xb0, 0xfe, 0xff, 0xff,
};
const uint8_t aboutPat2[15] {
    0x84, 0xc0, 0x0f, 0x84, 0xe4, 0x00, 0x00, 0x00, 0x48, 0x8b, 0xbd, 0xb0, 0xfe, 0xff, 0xff,
};
constexpr size_t aboutPatStride = 0x45;
const uint8_t nop6[6] {0x90, 0x90, 0x90, 0x90, 0x90, 0x90};

bool gDoXor, gDoPcAlloc, gDoDpd, gDoAboutDual;
mach_vm_address_t orgCsValidateRange;
mach_vm_address_t orgCsValidatePage;
uint32_t gXorPatched, gPcAllocPatched, gDpdPatched, gAboutDualPatched;

bool writeBytes(uint8_t *at, const uint8_t *rep, size_t len) {
	if (MachInfo::setKernelWriting(true, KernelPatcher::kernelWriteLock) != KERN_SUCCESS)
		return false;
	memcpy(at, rep, len);
	MachInfo::setKernelWriting(false, KernelPatcher::kernelWriteLock);
	return true;
}

void writeXor(uint8_t *at, const char *how, size_t off) {
	if (!writeBytes(at, xorRep, sizeof(xorRep))) {
		LOG("umd: no write access for pipeBankXor patch");
		return;
	}
	if (++gXorPatched <= 4)
		LOG("umd: HwlComputePipeBankXor patched -> pipeBankXor 0 (%s, page off 0x%lx, #%u)", how,
		    (unsigned long)off, gXorPatched);
}

void patchPage(memory_object_offset_t fileOff, const void *data, size_t size) {
	auto p = static_cast<uint8_t *>(const_cast<void *>(data));
	if (!p || size < 18)
		return;

	// 1. pipeBankXor 0 (supports 4K page-boundary split from Sequoia as well as whole match)
	if (gDoXor && size >= sizeof(xorPat)) {
		for (size_t k = 1; k <= xorRepOff; k++) {
			if (!memcmp(p, xorPat + k, sizeof(xorPat) - k)) {
				if (memcmp(p + xorRepOff - k, xorRep, sizeof(xorRep)))
					writeXor(p + xorRepOff - k, "split", xorRepOff - k);
				break;
			}
		}
		for (size_t o = 0, end = size - sizeof(xorPat); o <= end; o++) {
			if (p[o] != 0x48 || memcmp(p + o, xorPat, sizeof(xorPat)))
				continue;
			writeXor(p + o + xorRepOff, "whole", o + xorRepOff);
		}
	}

	// 2. GE_PC_ALLOC 0x3ff -> 0x7e (2-CU Metal + OpenGL 3D hang fix)
	if (gDoPcAlloc && size >= sizeof(pcAllocPat)) {
		for (size_t o = 0, end = size - sizeof(pcAllocPat); o <= end; o++) {
			if (p[o] != 0xb8 || memcmp(p + o, pcAllocPat, sizeof(pcAllocPat)))
				continue;
			if (writeBytes(p + o, pcAllocRep, sizeof(pcAllocRep)) && ++gPcAllocPatched <= 8)
				LOG("umd: MTLDriver InitStaticHwRegs GE_PC_ALLOC 0x3ff -> 0x7e (page off 0x%lx, #%u)",
				    (unsigned long)o, gPcAllocPatched);
		}
	}
	if (gDoPcAlloc && size >= sizeof(pcAllocGlPat)) {
		for (size_t o = 0, end = size - sizeof(pcAllocGlPat); o <= end; o++) {
			if (p[o] != 0xb8 || memcmp(p + o, pcAllocGlPat, sizeof(pcAllocGlPat)))
				continue;
			if (writeBytes(p + o, pcAllocGlRep, sizeof(pcAllocGlRep)) && ++gPcAllocPatched <= 8)
				LOG("umd: GLDriver InitGfxHwRegs GE_PC_ALLOC 0x3ff -> 0x7e (page off 0x%lx, #%u)",
				    (unsigned long)o, gPcAllocPatched);
		}
	}

	// 3. displaypolicyd GMUX platform-table bypass (fixes MacBookPro16,1 infinite AppleMuxControl wait / black screen)
	if (gDoDpd && size >= sizeof(dpdPatA)) {
		for (size_t o = 0, end = size - sizeof(dpdPatA); o <= end; o++) {
			if (p[o] != 0x48 || memcmp(p + o, dpdPatA, sizeof(dpdPatA)))
				continue;
			if (writeBytes(p + o + dpdNopOffA, nop4, sizeof(nop4)) && ++gDpdPatched <= 8)
				LOG("umd: displaypolicyd getPlatformDataForBoardID -> default non-GMUX (file off 0x%llx, #%u)",
				    (unsigned long long)(fileOff + o + dpdNopOffA), gDpdPatched);
		}
	}
	if (gDoDpd && size >= sizeof(dpdPatB)) {
		for (size_t o = 0, end = size - sizeof(dpdPatB); o <= end; o++) {
			if (p[o] != 0x85 || memcmp(p + o, dpdPatB, sizeof(dpdPatB)))
				continue;
			if (writeBytes(p + o + dpdNopOffB, nop4, sizeof(nop4)) && ++gDpdPatched <= 8)
				LOG("umd: displaypolicyd getPlatformData -> default non-GMUX (file off 0x%llx, #%u)",
				    (unsigned long long)(fileOff + o + dpdNopOffB), gDpdPatched);
		}
	}

	// 4. About This Mac dual-GPU display (System Information.app & AboutExtension.appex)
	if (gDoAboutDual && size >= aboutPatStride + sizeof(aboutPat2)) {
		for (size_t o = 0, end = size - (aboutPatStride + sizeof(aboutPat2)); o <= end; o++) {
			if (p[o] != 0x84 || memcmp(p + o, aboutPat1, sizeof(aboutPat1)) ||
			    memcmp(p + o + aboutPatStride, aboutPat2, sizeof(aboutPat2)))
				continue;
			if (writeBytes(p + o + 2, nop6, sizeof(nop6)) &&
			    writeBytes(p + o + aboutPatStride + 2, nop6, sizeof(nop6)) &&
			    ++gAboutDualPatched <= 8)
				LOG("umd: About This Mac SPInfoDisplayList -> show second GPU (file off 0x%llx, #%u)",
				    (unsigned long long)(fileOff + o), gAboutDualPatched);
		}
	}
}

boolean_t wrapCsValidateRange(void *vp, memory_object_t pager, memory_object_offset_t off, const void *data,
                              vm_size_t size, unsigned *tainted) {
	boolean_t res = FunctionCast(wrapCsValidateRange, orgCsValidateRange)(vp, pager, off, data, size, tainted);
	if (res)
		patchPage(off, data, size);
	return res;
}

// xnu-11215: void cs_validate_page(vp, pager, page_offset, data, int *validated_p, int *tainted_p, int *nx_p)
void wrapCsValidatePage(void *vp, memory_object_t pager, memory_object_offset_t off, const void *data,
                        int *validated, int *tainted, int *nx) {
	FunctionCast(wrapCsValidatePage, orgCsValidatePage)(vp, pager, off, data, validated, tainted, nx);
	if (validated && *validated && tainted && !*tainted)
		patchPage(off, data, PAGE_SIZE);
}

}  // namespace

void umdRoute(KernelPatcher &patcher) {
	gDoXor = !checkKernelArgument("-rmbnoxor0");
	gDoPcAlloc = !checkKernelArgument("-rmbnopcalloc7e");
	gDoDpd = !checkKernelArgument("-rmbnodpdpatch");
	gDoAboutDual = !checkKernelArgument("-rmbnoaboutdualgpu");
	if (!gDoXor && !gDoPcAlloc && !gDoDpd && !gDoAboutDual)
		return;
	KernelPatcher::RouteRequest req[] {
		{"_cs_validate_page", wrapCsValidatePage, orgCsValidatePage},
		{"_cs_validate_range", wrapCsValidateRange, orgCsValidateRange},
	};
	if (!patcher.routeMultipleLong(KernelPatcher::KernelID, req, arrsize(req)))
		LOG("umd: failed to route cs_validate_page/range (err %d)", patcher.getError());
	else
		LOG("umd: page patches installed (xor0=%u pcAlloc7e=%u dpdGmux=%u aboutDual=%u)",
		    gDoXor ? 1u : 0u, gDoPcAlloc ? 1u : 0u, gDoDpd ? 1u : 0u, gDoAboutDual ? 1u : 0u);
	patcher.clearError();
}
