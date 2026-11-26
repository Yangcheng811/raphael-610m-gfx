//
//  Guest system sleep: the QEMU vmware-svga is driven by IONDRVFramebuffer ("Display_boot"), whose
//  power states carry kIOPMPreventSystemSleep, so IOPMrootDomain refuses every system sleep
//  ("System sleep prevented by kPMChildPreventSystemSleep"). Drop that veto; the svga is reset by
//  QEMU on S3 resume anyway. `-rmbsvgaveto` keeps Apple's behaviour.
//

#include <IOKit/IOService.h>
#include <Headers/kern_api.hpp>
#include "rmb.hpp"

static mach_vm_address_t orgUpdatePreventSystemSleepList;
static mach_vm_address_t orgCheckSystemSleepEnabled;
static mach_vm_address_t orgCheckSystemSleepAllowed;
static mach_vm_address_t orgStartIdleSleepTimer;
static mach_vm_address_t orgPmSetAggressiveness;
static mach_vm_address_t orgSetClamShellSleepDisable;

static bool gNoSysSleep, gNoDispSleep;

static void wrapUpdatePreventSystemSleepList(void *root, IOService *svc, bool add) {
	if (add && svc && svc->metaCast("IONDRVFramebuffer")) {
		LOG("sleep: ignored system-sleep veto from %s (%s)", svc->getName(), svc->getMetaClass()->getClassName());
		return;
	}
	FunctionCast(wrapUpdatePreventSystemSleepList, orgUpdatePreventSystemSleepList)(root, svc, add);
}

static bool wrapCheckSystemSleepEnabled(void *root) {
	if (gNoSysSleep)
		return false;
	return FunctionCast(wrapCheckSystemSleepEnabled, orgCheckSystemSleepEnabled)(root);
}

static bool wrapCheckSystemSleepAllowed(void *root, uint32_t a, uint32_t b) {
	if (gNoSysSleep)
		return false;
	return FunctionCast(wrapCheckSystemSleepAllowed, orgCheckSystemSleepAllowed)(root, a, b);
}

static uint32_t wrapStartIdleSleepTimer(void *root, uint32_t delay) {
	if (gNoSysSleep)
		return 0;
	return FunctionCast(wrapStartIdleSleepTimer, orgStartIdleSleepTimer)(root, delay);
}

static IOReturn wrapPmSetAggressiveness(void *root, unsigned long type, unsigned long newLevel, unsigned int options) {
	// kPMMinutesToSleep = 0, kPMMinutesToDim = 1
	if ((gNoSysSleep && type == 0 && newLevel != 0) || (gNoDispSleep && type == 1 && newLevel != 0)) {
		static uint32_t logged;
		if (logged++ < 32)
			LOG("sleep: clamped %s timer %lu -> 0", type == 0 ? "system-sleep" : "display-sleep", newLevel);
		newLevel = 0;
	}
	return FunctionCast(wrapPmSetAggressiveness, orgPmSetAggressiveness)(root, type, newLevel, options);
}

static bool wrapShouldSleepOnClamshellClosed(void *) {
	return false;
}

static void wrapSetClamShellSleepDisable(void *root, bool disable, uint32_t bitmask) {
	if (gNoSysSleep && !disable) {
		static uint32_t logged;
		if (logged++ < 16)
			LOG("sleep: blocked clamshell-sleep re-enable (mask 0x%x)", bitmask);
		return;
	}
	FunctionCast(wrapSetClamShellSleepDisable, orgSetClamShellSleepDisable)(root, disable, bitmask);
}

void sleepRoute(KernelPatcher &patcher) {
	if (!checkKernelArgument("-rmbsvgaveto")) {
		KernelPatcher::RouteRequest req {"__ZN14IOPMrootDomain28updatePreventSystemSleepListEP9IOServiceb",
		                                 wrapUpdatePreventSystemSleepList, orgUpdatePreventSystemSleepList};
		if (!patcher.routeMultiple(KernelPatcher::KernelID, &req, 1))
			LOG("sleep: failed to route updatePreventSystemSleepList (err %d)", patcher.getError());
		else
			LOG("sleep: svga sleep veto filter installed");
		patcher.clearError();
	}

	gNoSysSleep = checkKernelArgument("-rmbnosleep");
	gNoDispSleep = checkKernelArgument("-rmbnodispsleep");
	if (!gNoSysSleep && !gNoDispSleep)
		return;

	KernelPatcher::RouteRequest noSleepReqs[] {
		{"__ZN14IOPMrootDomain23checkSystemSleepEnabledEv", wrapCheckSystemSleepEnabled, orgCheckSystemSleepEnabled},
		{"__ZN14IOPMrootDomain23checkSystemSleepAllowedEjj", wrapCheckSystemSleepAllowed, orgCheckSystemSleepAllowed},
		{"__ZN14IOPMrootDomain19startIdleSleepTimerEj", wrapStartIdleSleepTimer, orgStartIdleSleepTimer},
		{"__ZN14IOPMrootDomain17setAggressivenessEmmj", wrapPmSetAggressiveness, orgPmSetAggressiveness},
	};
	if (!patcher.routeMultiple(KernelPatcher::KernelID, noSleepReqs, arrsize(noSleepReqs)))
		LOG("sleep: failed to route no-sleep hooks (err %d)", patcher.getError());
	else
		LOG("sleep: kernel sleep block active (sys=%d disp=%d)", gNoSysSleep, gNoDispSleep);
	patcher.clearError();

	if (gNoSysSleep) {
		KernelPatcher::RouteRequest clamReqs[] {
			{"__ZN14IOPMrootDomain28shouldSleepOnClamshellClosedEv", wrapShouldSleepOnClamshellClosed},
			{"__ZN14IOPMrootDomain24setClamShellSleepDisableEbj", wrapSetClamShellSleepDisable, orgSetClamShellSleepDisable},
		};
		if (!patcher.routeMultiple(KernelPatcher::KernelID, clamReqs, arrsize(clamReqs)))
			LOG("sleep: failed to route clamshell hooks (err %d)", patcher.getError());
		else
			LOG("sleep: clamshell-sleep block active");
		patcher.clearError();
	}
}
