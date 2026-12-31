//
//  GC firmware substitution. HWLibs embeds Navi 23's signed GC microcode and hands it to the PSP,
//  which rejects it on Rembrandt (status 0x8000030a). Point HWLibs' firmware descriptors at the
//  Rembrandt images instead. Descriptor layout (0x38 bytes): +0x0C u32 size, +0x20 data pointer.
//

#include "rmb.hpp"
#include "fw.hpp"
#include <IOKit/IOService.h>
#include <IOKit/IOMessage.h>
#include <IOKit/pwr_mgt/RootDomain.h>

volatile bool gInSleepDown;

namespace {

struct Substitution {
	const char *symbol;
	const uint8_t *data;
	uint32_t size;
};

// psp_tmr_init sends the TOC (psp+0x3588 data, psp+0x3580 size) with LOAD_TOC; the PSP answers
// with the TMR size it needs. Rembrandt's PSP rejects Navi 23's TOC, so give it yellow_carp_toc.
mach_vm_address_t orgPspTmrInit;
mach_vm_address_t gPspTmrUnload;
mach_vm_address_t gPspRingStop;
uint64_t gPsp;
IONotifier *gPowerNotifier;

// A VM restart (or guest S3 resume) can't re-init a PSP that still has the old run's TAs, TMR and
// rings: every KM command then times out. Apple never tears these down at shutdown, and
// psp_hw_exit's TMR destroy fails while TAs are still loaded (pexit1: psp_tmr_destroy failed; the
// next VM boot froze the host). Use Apple's own S3 sequence (psp_power_down_event's full branch,
// same order as Linux psp_suspend): unload the TAs, then the TMR, then stop the UM and KM rings
// (-rmbnopspexit: don't).
const char *const pspTeardown[] {"_psp_hdcp_unload", "_psp_hc_unload", "_psp_ras_unload", "_psp_dtm_unload",
	"_psp_asd_unload", "_psp_tmr_unload"};
mach_vm_address_t gPspTeardown[arrsize(pspTeardown)];
void pspTeardownSeq(uint64_t p, const char *tag) {
	for (size_t i = 0; i < arrsize(pspTeardown); i++) {
		if (!gPspTeardown[i])
			continue;
		auto r = reinterpret_cast<uint64_t (*)(uint64_t)>(gPspTeardown[i])(p);
		LOG("%s: %s = %llx, C2PMSG_64 %08x", tag, pspTeardown[i] + 1, r & 0xFFFFFFFF, mmioRead(0x16080));
	}
	for (uint64_t ring = 1; ring <= 2; ring++) {
		auto r = reinterpret_cast<uint64_t (*)(uint64_t, uint64_t)>(gPspRingStop)(p, ring);
		LOG("%s: psp_ring_stop(%llu) = %llx, C2PMSG_64 %08x", tag, ring, r & 0xFFFFFFFF, mmioRead(0x16080));
	}
}
IOReturn powerHandler(void *, void *, UInt32 type, IOService *, void *arg, vm_size_t) {
	if (type == kIOMessageSystemWillPowerOff || type == kIOMessageSystemWillRestart) {
		LOG("shutdown: %s received", type == kIOMessageSystemWillPowerOff ? "WillPowerOff" : "WillRestart");
		edpAllowPowerOff("shutdown");
		edpPowerOffNow("shutdown");
	}
	else if (sleepEntering(type, arg)) {
		if (type != kIOMessageSystemWillSleep)
			LOG("sleep: from dark wake (capability change drops CPU)");
		vramCrcStep("sleep");
		diskLogSleep(true);
		gInSleepDown = true;
		gKiqSleepSkip = true;
		backlightSetPower(false, "sleep");
		smuSleepGfxClk(true, "sleep");
		edpAllowPowerOff("sleep");
		gWakeWatchArmed = true;
		gWakePost = true;
		gEdpLinkPause = true;
	}
	else if (type == kIOMessageSystemWillPowerOn) {
		gInSleepDown = false;
		gKiqSleepSkip = false;
		edpAllowPowerOff(nullptr);  // block wake-training eDP POWER_OFF before FB0::doWake()
		backlightSetPower(true, "WillPowerOn");
		smuSleepGfxClk(false, "WillPowerOn");
		LOG("wake: WillPowerOn -> KIQ skip cleared, backlight & SMU clock restored");
	}
	else if (type == kIOMessageSystemHasPoweredOn) {
		diskLogSleep(false);
		gInSleepDown = false;
		gKiqSleepSkip = false;
		edpAllowPowerOff(nullptr);  // aborted or finished sleep: wake training OFFs must stay NULLed
		backlightSetPower(true, "HasPoweredOn");
		smuSleepGfxClk(false, "HasPoweredOn");
		panelWakeWatch();
		gEdpLinkPause = false;
		gEdpLinkKick = true;
		vramCrcStep("full wake");
	}
	else if (type == kIOMessageSystemCapabilityChange && arg) {
		auto *c = reinterpret_cast<const IOPMSystemCapabilityChangeParameters *>(arg);
		bool toCpu = (c->toCapabilities & kIOPMSystemCapabilityCPU) && !(c->fromCapabilities & kIOPMSystemCapabilityCPU);
		if (toCpu) {
			// Clear on both WillChange and DidChange (Dark Wake does not always fire WillPowerOn).
			gInSleepDown = false;
			gKiqSleepSkip = false;
			edpAllowPowerOff(nullptr);
			if (c->changeFlags & kIOPMSystemCapabilityDidChange) {
				LOG("wake: dark wake (capability change brings CPU back)");
				vramCrcStep("dark wake");
				diskLogSleep(false);
			}
		}
	}
	// Power off: skip the PSP teardown + SMU MODE2. They only existed so the next VM start in the same
	// host boot could re-init the PSP (dropped); on bare metal PSP/SMU are platform-wide and a MODE2
	// right before ACPI S5 is the suspect for the 10-31 Shut Down hang. Restart keeps them
	// (-rmbpspexitoff = old behaviour at power off too).
	if (type == kIOMessageSystemWillPowerOff && gPsp && !checkKernelArgument("-rmbpspexitoff")) {
		LOG("psp-exit: power off, PSP teardown + MODE2 skipped (bare metal)");
		gPsp = 0;
	}
	if ((type == kIOMessageSystemWillPowerOff || type == kIOMessageSystemWillRestart) && gPsp && gPspRingStop) {
		auto p = gPsp;
		gPsp = 0;
		LOG("psp-exit: %s, C2PMSG_64 %08x", type == kIOMessageSystemWillPowerOff ? "power off" : "restart",
		    mmioRead(0x16080));
		if (!checkKernelArgument("-rmbnohalt"))
			haltGfxEngines("at shutdown");
		pspTeardownSeq(p, "psp-exit");
		smuExitReset("psp-exit");
		quiesceIh("at shutdown");
	}
	if (type == kIOMessageSystemWillPowerOff || type == kIOMessageSystemWillRestart)
		LOG("shutdown: RembrandtGfx shutdown steps done");
	return kIOReturnSuccess;
}
uint32_t gCapIdx;
uint64_t wrapPspTmrInit(uint64_t psp, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	gCapIdx = 0;
	auto p = reinterpret_cast<uint8_t *>(psp);
	LOG("fw: TOC %#x bytes -> %#x", *reinterpret_cast<uint32_t *>(p + 0x3580), FW_SIZE(toc));
	*reinterpret_cast<const uint8_t **>(p + 0x3588) = fw_yc_toc;
	*reinterpret_cast<uint32_t *>(p + 0x3580) = FW_SIZE(toc);
	auto r = reinterpret_cast<Fn6>(orgPspTmrInit)(psp, b, c, d, e, f);
	LOG("fw: psp_tmr_init = %llx, TMR size %#llx", r & 0xFFFFFFFF, *reinterpret_cast<uint64_t *>(p + 0xaf8));
	// A previous VM run (or a guest S3 resume) leaves the PSP's TMR set up, so LOAD_TOC fails.
	// Linux destroys the TMR on suspend; do it here and retry (-rmbnotmrfix: don't).
	if ((r & 0xFFFFFFFF) && gPspTmrUnload && !checkKernelArgument("-rmbnotmrfix")) {
		auto u = reinterpret_cast<uint64_t (*)(uint64_t)>(gPspTmrUnload)(psp);
		r = reinterpret_cast<Fn6>(orgPspTmrInit)(psp, b, c, d, e, f);
		LOG("fw: stale TMR: psp_tmr_unload = %llx, retry psp_tmr_init = %llx, TMR size %#llx", u & 0xFFFFFFFF,
		    r & 0xFFFFFFFF, *reinterpret_cast<uint64_t *>(p + 0xaf8));
	}
	if (!(r & 0xFFFFFFFF) && !checkKernelArgument("-rmbnopspexit")) {
		gPsp = psp;
		if (!gPowerNotifier)
			gPowerNotifier = registerPrioritySleepWakeInterest(powerHandler, nullptr, nullptr);
		LOG("psp-exit: armed (notifier %s)", gPowerNotifier ? "ok" : "MISSING");
	}
	return r;
}

// psp_power_down_event(psp, flags*): with psp+0x28 bit 5 clear (dGPU BACO style, our case) a real
// power-down (*flags & 1) only saves np fw state and keeps the TAs, TMR and rings, assuming the
// PSP keeps its state. The guest's S3 wake re-inits the PSP from scratch (power_up_event calls
// psp_hardware_initialization), but the old TMR still holds DMUB, so its LOAD_IP_FW fails with
// 0x80000029/0x80000007 (s3wake4). Do the full branch's teardown too (-rmbnos3psp: don't).
mach_vm_address_t orgPspPowerDown;
uint64_t wrapPspPowerDown(uint64_t psp, uint64_t flags, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	bool light = !(*reinterpret_cast<uint64_t *>(psp + 0x28) & 0x20) && (*reinterpret_cast<uint8_t *>(flags) & 1);
	gartCensus("sleep entry");
	auto r = reinterpret_cast<Fn6>(orgPspPowerDown)(psp, flags, c, d, e, f);
	LOG("psp-sleep: power_down_event (%s branch), C2PMSG_64 %08x", light ? "light" : "full/none", mmioRead(0x16080));
	edpPanelPowerLost();
	if (light && gPspRingStop && !checkKernelArgument("-rmbnos3psp")) {
		pspTeardownSeq(psp, "psp-sleep");
		// Save before MODE2: it resets the GCVM context regs, so a later save sees no table (s3wake13).
		gartCensus("after psp-sleep");
		gartSave();
		// Guest S3 keeps the APU powered: the MEC that hung on Apple's sleep-entry UNMAP_QUEUES
		// (s3wake11: KIQ rptr 86/a0, MEC2 IP 4a1) is still hung on wake and never fetches the KIQ
		// ring again. Reset GFX like at shutdown (-rmbnos3mode2: don't).
		if (!checkKernelArgument("-rmbnos3mode2")) {
			haltGfxEngines("at sleep");
			smuExitReset("psp-sleep");
		}
	} else {
		gartCensus("after psp-sleep");
		gartSave();
	}
	vramCrcStep("psp-sleep");
	if (checkKernelArgument("-rmballowgfxoff"))
		smuAllowGfxOff("psp-sleep");
	return r;
}

// psp_np_fw_load walks HWLibs' firmware list and asks this which types to load (HWLibs' own type
// numbering; the PSP failure event tag is this type). Skip Navi 23-only images Rembrandt lacks.
bool skipFwType(uint32_t type) {
	switch (type) {
		case 9:   // CP_MES (_mes_10_3_4_ucode — Navi 23 only, absent on Raphael)
		case 10:  // MES_STACK (_mes_10_3_4_stack_data — Navi 23 only, absent on Raphael)
		case 22:  // RLC_P (_gc_10_3_4_rlcp_ucode — Navi 23 only, absent on Raphael)
		case 30:  // global tap delays (Navi 23 RLC v2.4 only)
		case 31:  // SE0 tap delays
		case 32:  // SE1 tap delays
			return true;
		default:
			return false;
	}
}

mach_vm_address_t orgPspCmdSubmit;
uint64_t wrapPspCmdSubmit(uint64_t psp, uint64_t cmd, uint64_t resp, uint64_t d, uint64_t e, uint64_t f) {
	auto c = reinterpret_cast<const uint32_t *>(cmd);
	uint32_t cid = c ? c[0] : 0;
	uint32_t a1 = c ? c[1] : 0, a2 = c ? c[2] : 0, a3 = c ? c[3] : 0, a4 = c ? c[4] : 0;
	auto r = reinterpret_cast<Fn6>(orgPspCmdSubmit)(psp, cmd, resp, d, e, f);
	uint32_t st = resp ? *reinterpret_cast<const uint32_t *>(resp) : 0;
	LOG("psp_submit: cmd=%#x args=[%08x %08x %08x %08x] ret=%llx resp0=%#x C2PMSG_64=%08x",
		cid, a1, a2, a3, a4, r & 0xFFFFFFFF, st, mmioRead(0x16080));
	return r;
}

mach_vm_address_t orgCapCheck;
uint64_t wrapCapCheck(uint64_t psp, uint64_t type, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	uint32_t idx = gCapIdx++;
	uint32_t t = type & 0xFFFFFFFF;
	auto r = skipFwType(t) ? 0 : reinterpret_cast<Fn6>(orgCapCheck)(psp, type, c, d, e, f) & 0xFF;
	if (r && t == 35)  // DMUB
		dmubResetForLoad();
	if (r && t == 12 && psp) {
		// type 12 (SDMA0) is the last loaded GC/SDMA fw since we skip Navi23-only type 9/10 (MES).
		// Retarget psp+0x3590 (AutoLoadFwIndex) to this index so GFX_CMD_ID_AUTOLOAD_RLC (0x0d) fires!
		auto &autoIdx = *reinterpret_cast<uint32_t *>(psp + 0x3590);
		LOG("fw: retarget AutoLoadFwIndex %u -> %u (at type 12 SDMA0)", autoIdx, idx);
		autoIdx = idx;
	}
	LOG("fw: np_fw_load[%u] type %u -> %s", idx, t, r ? "load" : "skip");
	return r;
}

// DMCUB: dmcub_set_fw_entry_info sends DCN 3.1.x to dmcub_dcn31_get_fw_constrant, which only
// records the version; HWLibs has no DCN 3.1 image, so the DMUB firmware is never handed to the
// PSP and DAL's DMUB never comes up. Queue Rembrandt's signed image the way the DCN 3.0.2 path
// queues atidmcub_0.dat: dmcub_load_fw(dmcub, name, data, size, fw entry list).
mach_vm_address_t orgDcn31FwConstraint, gDmcubLoadFw;
uint64_t wrapDcn31FwConstraint(uint64_t ver, uint64_t dmcub, uint64_t list, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgDcn31FwConstraint)(ver, dmcub, list, d, e, f);
	uint64_t ok = 0;
	if (gDmcubLoadFw)
		ok = reinterpret_cast<Fn6>(gDmcubLoadFw)(dmcub, reinterpret_cast<uint64_t>("atidmcub_0.dat"),
			reinterpret_cast<uint64_t>(fw_yc_dmcub), FW_SIZE(dmcub), list, 0) & 0xFF;
	LOG("fw: DCN %llx: queued yellow_carp DMCUB (%#x bytes) -> %llu", ver & 0xFFFFFFFF, FW_SIZE(dmcub), ok);
	return r;
}

}  // namespace


void firmwareRoute(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	const Substitution subs[] {
		{"_sdma_5_2_4_ucode", fw_yc_sdma, FW_SIZE(sdma)},
		{"_gc_10_3_4_me_ucode", fw_yc_me, FW_SIZE(me)},
		{"_gc_10_3_4_pfp_ucode", fw_yc_pfp, FW_SIZE(pfp)},
		{"_gc_10_3_4_ce_ucode", fw_yc_ce, FW_SIZE(ce)},
		{"_gc_10_3_4_mec_ucode", fw_yc_mec, FW_SIZE(mec)},
		{"_gc_10_3_4_mec_jt_ucode", fw_yc_mec_jt, FW_SIZE(mec_jt)},
		{"_gc_10_3_4_rlc_ucode", fw_yc_rlc, FW_SIZE(rlc)},
		{"_gc_10_3_4_rlc_srlist_cntl", fw_yc_srlist_cntl, FW_SIZE(srlist_cntl)},
		{"_gc_10_3_4_rlc_srlist_gpm_mem", fw_yc_srlist_gpm, FW_SIZE(srlist_gpm)},
		{"_gc_10_3_4_rlc_srlist_srm_mem", fw_yc_srlist_srm, FW_SIZE(srlist_srm)},
		{"_gc_10_3_4_rlc_lx6_iram_ucode", fw_yc_rlc_iram, FW_SIZE(rlc_iram)},
		{"_gc_10_3_4_rlc_lx6_dram_ucode", fw_yc_rlc_dram, FW_SIZE(rlc_dram)},
	};
	KernelPatcher::RouteRequest reqs[] {
		{"_psp_tmr_init", wrapPspTmrInit, orgPspTmrInit},
		{"_psp_np_fw_load_capability_check", wrapCapCheck, orgCapCheck},
		{"_psp_cmd_km_submit", wrapPspCmdSubmit, orgPspCmdSubmit},
		{"_dmcub_dcn31_get_fw_constrant", wrapDcn31FwConstraint, orgDcn31FwConstraint},
		{"_psp_power_down_event", wrapPspPowerDown, orgPspPowerDown},
	};
	gDmcubLoadFw = patcher.solveSymbol(index, "_dmcub_load_fw", address, size);
	patcher.clearError();
	gPspTmrUnload = patcher.solveSymbol(index, "_psp_tmr_unload", address, size);
	patcher.clearError();
	gPspRingStop = patcher.solveSymbol(index, "_psp_ring_stop", address, size);
	patcher.clearError();
	for (size_t i = 0; i < arrsize(pspTeardown); i++) {
		gPspTeardown[i] = patcher.solveSymbol(index, pspTeardown[i], address, size);
		patcher.clearError();
		if (!gPspTeardown[i])
			LOG("fw: %s not found", pspTeardown[i]);
	}
	if (!patcher.routeMultiple(index, reqs, address, size))
		LOG("fw: failed to route PSP firmware hooks (err %d)", patcher.getError());
	patcher.clearError();

	for (auto &s : subs) {
		auto desc = patcher.solveSymbol<uint8_t *>(index, s.symbol, address, size);
		patcher.clearError();
		if (!desc) {
			LOG("fw: %s not found", s.symbol);
			continue;
		}
		auto oldSize = *reinterpret_cast<uint32_t *>(desc + 0x0C);
		*reinterpret_cast<uint32_t *>(desc + 0x0C) = s.size;
		*reinterpret_cast<const uint8_t **>(desc + 0x20) = s.data;
		LOG("fw: %s %#x -> %#x bytes", s.symbol + 11, oldSize, s.size);
	}
	// Substitute Raphael SDMA 5.2.6 firmware into HWLibs' _sdma_5_2_3_ucode (0x30-byte header + 0x8400 image)
	if (auto sdmaDesc = patcher.solveSymbol<uint8_t *>(index, "_sdma_5_2_3_ucode", address, size)) {
		uint32_t oldSz = *reinterpret_cast<uint32_t *>(sdmaDesc + 0x08);
		if (oldSz == FW_SIZE(sdma)) {
			memcpy(sdmaDesc + 0x30, fw_yc_sdma, FW_SIZE(sdma));
			LOG("fw: sdma_5_2_3_ucode replaced with Raphael sdma_5_2_6 (%#x bytes)", FW_SIZE(sdma));
		} else {
			LOG("fw: sdma_5_2_3_ucode size mismatch (%#x vs %#x)", oldSz, FW_SIZE(sdma));
		}
	}
	patcher.clearError();
}
