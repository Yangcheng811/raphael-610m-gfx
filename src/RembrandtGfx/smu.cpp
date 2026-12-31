//
//  SMU shim. HWLibs' SMU SWIP only knows SMU 9.0/11.0 (dGPU PowerPlay, VBIOS pptables). The 680M
//  has SMU 13.0.1, which already runs and manages clocks/power on its own. We replace the SWIP
//  entry points: init succeeds, the ops table is logging stubs that report success, and we send
//  the few PMFW messages that matter ourselves (message IDs: Linux smu_v13_0_1_ppsmc.h, MIT).
//

#include "rmb.hpp"
#include <IOKit/IOLib.h>
#include <IOKit/IOLocks.h>
#include <libkern/sysctl.h>
#include <pexpert/pexpert.h>
#include <sys/sysctl.h>

namespace {

// MP1 mailbox:
//   - SMU 13.0.5 (Raphael 610M, 0x164e): Linux smu_v13_0_5_ppt.c SMN mailbox:
//       C2PMSG_2  (msg)  = 0x03b10508 (dword 0xec4142)
//       C2PMSG_33 (resp) = 0x03b10984 (dword 0xec4261)
//       C2PMSG_34 (arg)  = 0x03b10988 (dword 0xec4262)
//   - SMU 13.0.1 (Rembrandt 680M, 0x1681): MP1 seg0 0x16000 + C2PMSG_66/82/90 (0x282/0x292/0x29a)
constexpr uint32_t MP1Base = 0x16000;
uint32_t RegMsg = MP1Base + 0xeae142, RegArg = MP1Base + 0xeae262, RegResp = MP1Base + 0xeae261;
bool gUseSmn = true;  // Raphael SMN mailbox accessed via PCIE_INDEX2/PCIE_DATA2
IOLock *gSmuLock;
volatile bool gSmuReady;
int gSmuSoftMinClk, gSmuHardMinClk;

// Raphael SMU 13.0.5 message IDs (Linux smu_v13_0_5_ppsmc.h); updated if fallback to 13.0.1 triggers.
uint32_t PPSMC_MSG_TestMessage = 0x01;
uint32_t PPSMC_MSG_GetSmuVersion = 0x02;
uint32_t PPSMC_MSG_SetSoftMinGfxclk = 0x08;
uint32_t PPSMC_MSG_GfxDeviceDriverReset = 0x0A;
uint32_t PPSMC_MSG_GetGfxclkFrequency = 0x0F;
uint32_t PPSMC_MSG_SetSoftMaxGfxClk = 0x14;
uint32_t PPSMC_MSG_SetHardMinGfxClk = 0x15;
uint32_t PPSMC_MSG_AllowGfxOff = 0x16;
uint32_t PPSMC_MSG_DisallowGfxOff = 0x17;
volatile bool gSmuSleepDropped;
volatile uint32_t gSmuSleepDrops, gSmuWakeRestores;

static uint32_t smuRead(uint32_t reg) {
	return gUseSmn ? smnRead(reg << 2) : mmioRead(reg);
}

static void smuWrite(uint32_t reg, uint32_t val) {
	if (gUseSmn)
		smnWrite(reg << 2, val);
	else
		mmioWrite(reg, val);
}

bool waitResp(uint32_t &resp, int ms = 1000) {
	for (int i = 0; i < ms * 100; i++) {
		resp = smuRead(RegResp);
		if (resp)
			return true;
		IODelay(10);
	}
	return false;
}

// Returns the PMFW response (1 = OK); the result argument is read back into arg.
uint32_t sendMsgLocked(uint32_t msg, uint32_t &arg, int ms = 1000) {
	uint32_t resp;
	if (!waitResp(resp, ms)) {
		LOG("smu: mailbox busy before msg %#x", msg);
		return 0;
	}
	smuWrite(RegResp, 0);
	smuWrite(RegArg, arg);
	smuWrite(RegMsg, msg);
	if (!waitResp(resp, ms)) {
		LOG("smu: msg %#x timed out after %d ms", msg, ms);
		return 0;
	}
	arg = smuRead(RegArg);
	return resp;
}

uint32_t sendMsg(uint32_t msg, uint32_t &arg, int ms = 1000) {
	if (gSmuLock)
		IOLockLock(gSmuLock);
	uint32_t resp = sendMsgLocked(msg, arg, ms);
	if (gSmuLock)
		IOLockUnlock(gSmuLock);
	return resp;
}

int sysctlGfxClk(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
	int mhz = -1;
	if (gSmuReady && gUseSmn && !diskLogSleeping()) {
		uint32_t arg = 0;
		if (sendMsg(PPSMC_MSG_GetGfxclkFrequency, arg, 100) == 1)
			mhz = static_cast<int>(arg);
	}
	return sysctl_handle_int(oidp, &mhz, 0, req);
}

int sysctlSetMinClk(struct sysctl_oid *oidp, void *arg1, int arg2, struct sysctl_req *req) {
	bool hard = arg2 != 0;
	int val = hard ? gSmuHardMinClk : gSmuSoftMinClk;
	int err = sysctl_handle_int(oidp, &val, 0, req);
	if (err || !req->newptr)
		return err;
	if (val != 0 && (val < 400 || val > 2200))
		return EINVAL;
	if (!gSmuReady || !gUseSmn || diskLogSleeping())
		return EAGAIN;
	uint32_t msg = hard ? PPSMC_MSG_SetHardMinGfxClk : PPSMC_MSG_SetSoftMinGfxclk;
	uint32_t arg = static_cast<uint32_t>(val);
	uint32_t resp = sendMsg(msg, arg, 200);
	uint32_t cur = 0;
	uint32_t rcur = sendMsg(PPSMC_MSG_GetGfxclkFrequency, cur, 100);
	LOG("smu: %s(%d MHz) resp=%u arg=%#x; gfxclk now %u MHz (resp=%u)",
	    hard ? "SetHardMinGfxClk" : "SetSoftMinGfxclk", val, resp, arg, cur, rcur);
	if (resp != 1)
		return EIO;
	if (hard)
		gSmuHardMinClk = val;
	else
		gSmuSoftMinClk = val;
	__atomic_store_n(&gSmuSleepDropped, false, __ATOMIC_RELEASE);
	return 0;
}

SYSCTL_PROC(_debug, OID_AUTO, rmb_gfxclk, CTLTYPE_INT | CTLFLAG_RD | CTLFLAG_KERN,
            nullptr, 0, sysctlGfxClk, "I", "RembrandtGfx live SMU GFXCLK (MHz)");
SYSCTL_PROC(_debug, OID_AUTO, rmb_min_gfxclk, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_KERN,
            nullptr, 0, sysctlSetMinClk, "I", "RembrandtGfx SMU SetSoftMinGfxclk (0 or 400..2200 MHz)");
SYSCTL_PROC(_debug, OID_AUTO, rmb_hardmin_gfxclk, CTLTYPE_INT | CTLFLAG_RW | CTLFLAG_KERN,
            nullptr, 1, sysctlSetMinClk, "I", "RembrandtGfx SMU SetHardMinGfxClk (0 or 400..2200 MHz)");
SYSCTL_UINT(_debug, OID_AUTO, rmb_smu_sleep_drops, CTLFLAG_RD | CTLFLAG_KERN,
            const_cast<uint32_t *>(&gSmuSleepDrops), 0,
            "RembrandtGfx SMU sleep 400 MHz downclock count");
SYSCTL_UINT(_debug, OID_AUTO, rmb_smu_wake_restores, CTLFLAG_RD | CTLFLAG_KERN,
            const_cast<uint32_t *>(&gSmuWakeRestores), 0,
            "RembrandtGfx SMU wake min-gfxclk restore count");

uint8_t gContext[0x100];  // opaque handle handed back to TTL

const char *const opNames[] {
	"event_notify", "full_asic_reset", "per_engine_reset", "pp_table_control", "overdrive_control",
	"fan_control", "thermal_control", "fullscreen_event", "dpm_control", "power_control",
	"ips_control", "azalia_control", "ulv_control", "gfx_off_control", "system_features_control",
	"i2c_control", "power_feature_caps", "pm_log", "query_ras_status", "notify_number_of_displays",
	"push_to_stb",
};
constexpr size_t OpCount = arrsize(opNames);

// Op argument shapes vary (some take an enum/int, not a struct pointer), so log raw values only.
template <size_t I>
uint64_t opStub(uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t, uint64_t) {
	LOG("smu op %s(%llx, %llx, %llx, %llx)", opNames[I], a, b, c, d);
	return 0;
}

#define OPS4(n) opStub<n>, opStub<n + 1>, opStub<n + 2>, opStub<n + 3>
const Fn6 ops[] {OPS4(0), OPS4(4), OPS4(8), OPS4(12), OPS4(16), opStub<20>};
static_assert(arrsize(ops) == OpCount, "one stub per op");

static void disableGfxOff(const char *when) {
	uint32_t arg = 0;
	auto resp = sendMsg(PPSMC_MSG_DisallowGfxOff, arg, 1000);
	LOG("%s: DisallowGfxOff(0x%x) resp %u arg %#x", when, PPSMC_MSG_DisallowGfxOff, resp, arg);
}

uint64_t smuSwInit(uint64_t in, uint64_t out, uint64_t, uint64_t, uint64_t, uint64_t) {
	auto i = reinterpret_cast<uint32_t *>(in);
	auto o = reinterpret_cast<uint8_t *>(out);
	if (!i || !o || i[0] != 0x2c0 || *reinterpret_cast<uint32_t *>(o) != 0x50) {
		LOG("smu_sw_init: unexpected structs");
		return 1;
	}
	*reinterpret_cast<void **>(o + 0x8) = gContext;

	LOG("smu_sw_init: probe C2PMSG_33 smn(0x03b10984)=%08x mmio(0xec4261)=%08x direct(0x1629a)=%08x",
		smnRead(RegResp << 2), mmioRead(RegResp), mmioRead(MP1Base + 0x29a));

	uint32_t arg = 0;
	gUseSmn = true;
	auto resp = sendMsg(PPSMC_MSG_GetSmuVersion, arg);
	if (resp != 1) {
		LOG("smu_sw_init: SMU 13.0.5 SMN (0x03b10508) resp %u, trying MM_INDEX", resp);
		gUseSmn = false;
		arg = 0;
		resp = sendMsg(PPSMC_MSG_GetSmuVersion, arg);
	}
	if (resp != 1) {
		LOG("smu_sw_init: SMU 13.0.5 MM_INDEX resp %u, trying 13.0.1 direct (282/292/29a)", resp);
		gUseSmn = false;
		RegMsg = MP1Base + 0x282;
		RegArg = MP1Base + 0x292;
		RegResp = MP1Base + 0x29a;
		PPSMC_MSG_GfxDeviceDriverReset = 0x11;
		PPSMC_MSG_AllowGfxOff = 0x19;
		PPSMC_MSG_DisallowGfxOff = 0x1A;
		arg = 0;
		resp = sendMsg(PPSMC_MSG_GetSmuVersion, arg);
	}
	LOG("smu_sw_init: PMFW version %u.%u.%u (resp %u, smn=%d, msg=%#x)",
		(arg >> 16) & 0xFF, (arg >> 8) & 0xFF, arg & 0xFF, resp, gUseSmn ? 1 : 0, RegMsg);
	if (resp == 1)
		gSmuReady = true;

	// The APU keeps GC/SDMA/CP state across VM runs (and from the host driver): active HQDs, a wedged
	// KIQ, latched errors. Reset the GFX engines the way Linux does on Rembrandt (yellow_carp_mode2_reset)
	// before PSP/RLC bring-up reloads their firmware. PSP and PMFW keep running.
	constexpr uint32_t GrbmStatus = 0x1260 + 0x0da4, MecIp = 0x1260 + 0x0f48;
	LOG("smu_sw_init: before MODE2 reset: GRBM_STATUS %x MEC1 IP %x", mmioRead(GrbmStatus), mmioRead(MecIp));
	// A previous VM run leaves the CP/SDMA running (restart1: GRBM a0003028, MEC1 IP 453); PMFW then
	// never finishes MODE2 and the PSP ignores every ring command afterwards. Halt them first.
	if (!checkKernelArgument("-rmbnohalt"))
		haltGfxEngines("before MODE2");
	if (checkKernelArgument("-rmbnomode2")) {  // experiment: rely on the previous run's exit MODE2
		LOG("smu_sw_init: MODE2 skipped (-rmbnomode2)");
		if (gUseSmn)
			disableGfxOff("smu_sw_init");
		return 0;
	}
	arg = 2;  // SMU_RESET_MODE_2
	resp = sendMsg(PPSMC_MSG_GfxDeviceDriverReset, arg, 5000);
	IOSleep(100);
	LOG("smu_sw_init: MODE2 reset resp %u; GRBM_STATUS %x MEC1 IP %x", resp, mmioRead(GrbmStatus), mmioRead(MecIp));
	return 0;
}

uint64_t smuHwInit(uint64_t handle, uint64_t in, uint64_t out, uint64_t, uint64_t, uint64_t) {
	if (!handle || !in || !out)
		return 1;
	// Keep GFX powered while the PSP/RLC/GC bring-up below us pokes its registers.
	disableGfxOff("smu_hw_init");
	if (gSmuReady && gUseSmn) {
		int bootMin = 0;
		if (PE_parse_boot_argn("rmbmingfxclk", &bootMin, sizeof(bootMin)) && bootMin >= 400 && bootMin <= 2200) {
			uint32_t arg = static_cast<uint32_t>(bootMin);
			auto resp = sendMsg(PPSMC_MSG_SetSoftMinGfxclk, arg, 200);
			if (resp == 1)
				gSmuSoftMinClk = bootMin;
			LOG("smu_hw_init: rmbmingfxclk=%d MHz -> SetSoftMinGfxclk resp=%u arg=%#x", bootMin, resp, arg);
		}
		// Game-5040 alias: rmbgfxclk=<MHz> sets HardMin + SoftMax(2200) for Fire Range / Raphael.
		int bootHard = 0;
		if (PE_parse_boot_argn("rmbgfxclk", &bootHard, sizeof(bootHard)) && bootHard >= 400 && bootHard <= 2200) {
			uint32_t maxArg = 2200u;
			sendMsg(PPSMC_MSG_SetSoftMaxGfxClk, maxArg, 200);
			uint32_t arg = static_cast<uint32_t>(bootHard);
			auto resp = sendMsg(PPSMC_MSG_SetHardMinGfxClk, arg, 200);
			if (resp == 1)
				gSmuHardMinClk = bootHard;
			LOG("smu_hw_init: rmbgfxclk=%d MHz -> SetHardMinGfxClk resp=%u arg=%#x", bootHard, resp, arg);
		}
	}
	applyGcGolden();
	startGoldenGuard();
	dmubPollerStart();

	auto table = reinterpret_cast<Fn6 *>(out + 0x8);  // smu_hw_init fills out+0x8..0xa8
	for (size_t i = 0; i < OpCount; i++)
		table[i] = ops[i];
	return 0;
}

uint64_t smuHwExit(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {
	LOG("smu_hw_exit");
	return 0;
}

uint64_t smuSwExit(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t) {
	LOG("smu_sw_exit");
	return 0;
}

}  // namespace

// Stop the command processors and SDMA the way Linux gfx/sdma hw_fini do (cp_enable/sdma_enable
// false), then wait for the GUI to go idle.
void haltGfxEngines(const char *why) {
	constexpr uint32_t GC0 = 0x1260;
	constexpr uint32_t GrbmStatus = GC0 + 0x0da4, MecCntl = GC0 + 0x0f55, MeCntl = GC0 + 0x0f56,
	                   Sdma0F32Cntl = GC0 + 0x002a;
	auto before = mmioRead(GrbmStatus);
	mmioWrite(MecCntl, (1u << 30) | (1u << 28));                              // MEC_ME1/ME2_HALT
	mmioWrite(MeCntl, mmioRead(MeCntl) | (1u << 28) | (1u << 26) | (1u << 24));  // ME/PFP/CE_HALT
	mmioWrite(Sdma0F32Cntl, mmioRead(Sdma0F32Cntl) | 1);                         // HALT
	int ms = 0;
	while ((mmioRead(GrbmStatus) & (1u << 31)) && ms < 200) {
		IODelay(1000);
		ms++;
	}
	LOG("halt %s: GRBM_STATUS %x -> %x after %d ms, MEC_CNTL %x ME_CNTL %x SDMA0_F32_CNTL %x", why, before,
	    mmioRead(GrbmStatus), ms, mmioRead(MecCntl), mmioRead(MeCntl), mmioRead(Sdma0F32Cntl));
}

// Linux resets the APU's GFX (yellow_carp_mode2_reset) only after psp_suspend; doing it at the next
// VM start instead finds the CP running again (QEMU's device reset clears our halt) and PMFW never
// answers (restart2). Called at guest shutdown after the PSP teardown (-rmbnoexitreset: don't).
void smuExitReset(const char *tag) {
	if (checkKernelArgument("-rmbnoexitreset"))
		return;
	uint32_t arg = 2;  // SMU_RESET_MODE_2
	auto resp = sendMsg(PPSMC_MSG_GfxDeviceDriverReset, arg, 5000);
	IOSleep(100);
	LOG("%s: MODE2 reset resp %u; GRBM_STATUS %x MEC1 IP %x, SMU resp now %x", tag, resp,
	    mmioRead(0x1260 + 0x0da4), mmioRead(0x1260 + 0x0f48), smuRead(RegResp));
}

// Sleep 400 MHz downclock & wake restore (credit: Game-5040/gpumux-610m-macos, GPL-2.0).
// Drops configured SoftMin/HardMin floor back to 400 MHz during sleep and restores on wake.
// Opt-out: -rmbnosleepclk.
void smuSleepGfxClk(bool sleeping, const char *why) {
	if (checkKernelArgument("-rmbnosleepclk") || !gSmuReady || !gUseSmn || !mmioAvailable())
		return;
	int softWant = gSmuSoftMinClk;
	int hardWant = gSmuHardMinClk;
	if (softWant <= 400 && hardWant <= 400)
		return;
	if (sleeping) {
		if (__atomic_exchange_n(&gSmuSleepDropped, true, __ATOMIC_ACQ_REL))
			return;
		bool ok = true;
		if (softWant > 400) {
			uint32_t arg = 400u;
			uint32_t r = sendMsg(PPSMC_MSG_SetSoftMinGfxclk, arg, 200);
			LOG("smuclk(%s): sleep SetSoftMinGfxclk(400 MHz) resp=%u", why ? why : "?", r);
			ok &= (r == 1);
		}
		if (hardWant > 400) {
			uint32_t arg = 400u;
			uint32_t r = sendMsg(PPSMC_MSG_SetHardMinGfxClk, arg, 200);
			LOG("smuclk(%s): sleep SetHardMinGfxClk(400 MHz) resp=%u", why ? why : "?", r);
			ok &= (r == 1);
		}
		if (ok)
			__atomic_add_fetch(&gSmuSleepDrops, 1u, __ATOMIC_RELAXED);
		else
			__atomic_store_n(&gSmuSleepDropped, false, __ATOMIC_RELEASE);
	} else {
		if (!__atomic_exchange_n(&gSmuSleepDropped, false, __ATOMIC_ACQ_REL))
			return;
		bool ok = true;
		if (softWant > 400) {
			uint32_t arg = static_cast<uint32_t>(softWant);
			uint32_t r = sendMsg(PPSMC_MSG_SetSoftMinGfxclk, arg, 200);
			LOG("smuclk(%s): wake SetSoftMinGfxclk(%d MHz) resp=%u", why ? why : "?", softWant, r);
			ok &= (r == 1);
		}
		if (hardWant > 400) {
			uint32_t maxArg = 2200u;
			sendMsg(PPSMC_MSG_SetSoftMaxGfxClk, maxArg, 200);
			uint32_t arg = static_cast<uint32_t>(hardWant);
			uint32_t r = sendMsg(PPSMC_MSG_SetHardMinGfxClk, arg, 200);
			LOG("smuclk(%s): wake SetHardMinGfxClk(%d MHz) resp=%u", why ? why : "?", hardWant, r);
			ok &= (r == 1);
		}
		if (ok)
			__atomic_add_fetch(&gSmuWakeRestores, 1u, __ATOMIC_RELAXED);
		else
			__atomic_store_n(&gSmuSleepDropped, true, __ATOMIC_RELEASE);
	}
}

void smuAllowGfxOff(const char *when) {
	smuSleepGfxClk(true, "pre-sleep");
	uint32_t arg = 0;
	auto resp = sendMsg(PPSMC_MSG_AllowGfxOff, arg, 1000);
	LOG("%s: AllowGfxOff(0x%x) resp %u arg %#x", when, PPSMC_MSG_AllowGfxOff, resp, arg);
}

void smuDisallowGfxOff(const char *when) {
	disableGfxOff(when);
	smuSleepGfxClk(false, "wake");
}

void smuRoute(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	if (!gSmuLock)
		gSmuLock = IOLockAlloc();
	static bool sysctlReg;
	if (!sysctlReg) {
		sysctlReg = true;
		sysctl_register_oid(&sysctl__debug_rmb_gfxclk);
		sysctl_register_oid(&sysctl__debug_rmb_min_gfxclk);
		sysctl_register_oid(&sysctl__debug_rmb_hardmin_gfxclk);
		sysctl_register_oid(&sysctl__debug_rmb_smu_sleep_drops);
		sysctl_register_oid(&sysctl__debug_rmb_smu_wake_restores);
	}
	KernelPatcher::RouteRequest requests[] {
		{"_smu_sw_init", smuSwInit},
		{"_smu_hw_init", smuHwInit},
		{"_smu_hw_exit", smuHwExit},
		{"_smu_sw_exit", smuSwExit},
	};
	if (!patcher.routeMultiple(index, requests, address, size))
		LOG("smu: failed to route SWIP entry points (err %d)", patcher.getError());
	else
		LOG("smu: SWIP entry points replaced");
	patcher.clearError();
}
