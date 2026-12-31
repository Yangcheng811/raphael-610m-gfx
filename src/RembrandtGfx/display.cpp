//
//  DCN 3.1.2 under DAL's DCN 3.0.2 code: DAL reaches registers only through AmdDalHelper's
//  dalAtomRead/WriteRegister32 callbacks. Remap every 3.0.2 address whose register moved in 3.1.2
//  (dcnremap.hpp, generated from the Linux headers by scripts/dcn-remap.py).
//

#include "rmb.hpp"
#include "dcnremap.hpp"
#include "phyvalid.hpp"
#include <string.h>
#include <stdarg.h>
#include <IOKit/IOLib.h>
#include <IOKit/IOService.h>
#include <kern/thread.h>
#include <libkern/sysctl.h>
#include <sys/sysctl.h>

namespace {

const DcnRemap *find(uint32_t reg) {
	size_t lo = 0, hi = sizeof(kDcnRemap) / sizeof(kDcnRemap[0]);
	while (lo < hi) {
		size_t mid = (lo + hi) / 2;
		if (kDcnRemap[mid].from == reg)
			return &kDcnRemap[mid];
		if (kDcnRemap[mid].from < reg)
			lo = mid + 1;
		else
			hi = mid;
	}
	return nullptr;
}

// Backlight PWM: DCN 3.0.2 BL_PWM_CNTL/CNTL2/PERIOD_CNTL/GRP1_REG_LOCK (seg2 0x2888-0x288b) are holes on
// 3.1.2, where they live in PWRSEQ0 (seg2 0x2f19-0x2f1c). Not in dcnremap.hpp: the names differ, so
// scripts/dcn-remap.py can't pair them. LVTMA_PWRSEQ_CNTL/STATE stay unmapped on purpose (eDP power
// sequencing works as is). -rmbabm: no remap.
bool gKeepAbm;

uint32_t remap(uint32_t reg, bool write) {
	if (!gKeepAbm && reg >= 0x34C0 + 0x2888 && reg <= 0x34C0 + 0x288b) {
		static uint32_t loggedBl;
		if (loggedBl++ < 20)
			LOG("bl: DAL %s BL_PWM reg %x -> %x", write ? "write" : "read", reg, reg + 0x2f19 - 0x2888);
		return reg + 0x2f19 - 0x2888;
	}
	auto m = find(reg);
	if (!m)
		return reg;
	static uint32_t logged;
	if (logged < 60) {
		logged++;
		LOG("dcn: %s %s %x -> %x", write ? "write" : "read", m->name, reg, m->to);
	}
	return m->to;
}

// Registers at the same address whose fields moved (scripts/dcn-fielddiff.py). ODMn
// OPTC_DATA_SOURCE_SELECT: 3.0.2 NUM_OF_OUTPUT_SEGMENT 3:2, SEG0-3_SRC_SEL 23:8; 3.1.2 9:8, 31:16 (left
// as reset 0xf, the OTG gets no OPP and scans out black). HUBPRETn_CONTROL: PACK_3TO2_ELEMENT_DISABLE
// bit 12 -> 15; DET_BUF_PLANE1_BASE_ADDRESS has other units on 3.1.2 (Linux never sets it), kept as is.
enum class Fields { None, OdmSrc, HubpRet };

Fields fieldKind(uint32_t hw) {
	if (hw >= 0x4f8b && hw <= 0x4fbb && (hw & 0xf) == 0xb)
		return Fields::OdmSrc;
	if (hw >= 0x3b2c && hw <= 0x3b2c + 3 * 0xdc && (hw - 0x3b2c) % 0xdc == 0)
		return Fields::HubpRet;
	return Fields::None;
}

uint32_t fieldsToDal(Fields k, uint32_t h) {
	if (k == Fields::OdmSrc)
		return (h & 3) | ((h >> 8 & 3) << 2) | ((h >> 16) << 8);
	return (h & 0xffff0000) | ((h >> 15 & 1) << 12);
}

uint32_t fieldsToHw(Fields k, uint32_t hw, uint32_t v, uint32_t old) {
	uint32_t h = k == Fields::OdmSrc ? (v & 3) | ((v >> 2 & 3) << 8) | ((v >> 8 & 0xffff) << 16)
									 : (v & 0xffff0000) | (old & 0x1ff0) | ((v >> 12 & 1) << 15);
	static uint32_t logged;
	if (logged++ < 40)
		LOG("dcn: field remap write %x: DAL %x -> hw %x", hw, v, h);
	return h;
}

// Power gating. DCN 3.0.2: HUBP pipe n = DOMAIN(2n), DPP pipe n = DOMAIN(2n+1) (0..9), DSC =
// DOMAIN16..20; DOMAINx_PG_STATUS follows its PG_CONFIG. DCN 3.1.2 has one domain per pipe
// (DOMAIN0..3) and DSC DOMAIN16..18 at other offsets, so DAL's gating lands on the wrong domains
// and its status waits time out. DAL gets a shadow PG block (status mirrors the requested state)
// and the real domains are held on with DOMAIN_POWER_FORCEON.
constexpr uint32_t Seg2 = 0x34C0, PgFirst = Seg2 + 0x80, PgLast = Seg2 + 0xaa;
uint32_t gPgShadow[PgLast - PgFirst + 1];
bool gPgForced;

bool isPgStatus(uint32_t off) {  // seg2 offset, DCN 3.0.2 numbering
	return (off >= 0x81 && off <= 0x93 && (off & 1)) || (off >= 0xa2 && off <= 0xaa && !(off & 1));
}

void forceDomainsOn() {
	if (gPgForced)
		return;
	gPgForced = true;
	static const uint32_t domains[] {0x80, 0x82, 0x84, 0x86, 0x89, 0x8b, 0x8d};  // DCN 3.1.2 DOMAIN0-3, 16-18 PG_CONFIG
	for (uint32_t d : domains) {
		uint32_t v = mmioRead(Seg2 + d);
		mmioWrite(Seg2 + d, (v | 1u) & ~(1u << 8));  // FORCEON, not POWER_GATE
		LOG("dcn: PG domain cfg %x: %x -> %x, status %x", Seg2 + d, v, mmioRead(Seg2 + d), mmioRead(Seg2 + d + 1));
	}
}

constexpr uint32_t CcDcPipeDis = Seg2 + 0xca;

constexpr uint32_t TraceLen = 256;
struct TraceEnt {
	uint64_t t;
	uint32_t reg, hw, val;
	bool rd;
};
TraceEnt gTrace[TraceLen];
uint32_t gTraceN;

uint64_t nowUs() {
	uint64_t ns;
	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	return ns / 1000;
}

void traceAccess(bool rd, uint32_t reg, uint32_t hw, uint32_t val) {
	uint32_t idx = __atomic_fetch_add(&gTraceN, 1, __ATOMIC_RELAXED);
	auto &e = gTrace[idx % TraceLen];
	e = {nowUs(), reg, hw, val, rd};
}

// USB-C (DP-alt) DAL side of link training (the DMUB TX cmds, logTxDiag below, already match Linux):
// raw bytes of DAL's native AUX transactions on AUX1-3 (request from AUX_SW_DATA writes, reply from
// AUX_SW_DATA reads, logged at the next AUX_SW_GO; I2C-over-AUX/EDID skipped) and every DAL write to
// DIG2/DP2, to diff against Linux logs/linux-usbc-{dpcd,replug}.txt. Part of -rmbnousbclog.
bool gUsbcLog = true;
constexpr uint32_t AuxTrFirst = Seg2 + 0x1f6c, AuxTrLast = Seg2 + 0x1fbf, AuxTrStride = 0x1c,
				   Dig2Dp2First = Seg2 + 0x2280, Dig2Dp2Last = Seg2 + 0x237f;
struct AuxTr {
	uint8_t cur[20], req[20], rep[20];
	uint32_t pos, nCur, nReq, nRep;
	uint64_t goUs;
	bool live;
};
AuxTr gAuxTr[3];
uint32_t gAuxTrLines, gDigTrLines;

void hexBytes(char *out, size_t size, const uint8_t *b, uint32_t n) {
	size_t o = 0;
	out[0] = 0;
	for (uint32_t i = 0; i < n && o + 4 < size; i++)
		o += snprintf(out + o, size - o, " %02x", b[i]);
}

void auxTrFlush(uint32_t ch) {
	auto &t = gAuxTr[ch];
	if (!t.live)
		return;
	t.live = false;
	if (!t.nReq || ((t.req[0] >> 4) < 8 && (t.nReq < 2 || (t.req[1] >> 4) < 8)) || gAuxTrLines >= 1500)
		return;
	gAuxTrLines++;
	char q[64], p[64];
	hexBytes(q, sizeof(q), t.req, t.nReq);
	hexBytes(p, sizeof(p), t.rep, t.nRep);
	LOG("usbc: aux%u @%llu us req%s -> rep%s", ch + 1, t.goUs, q, p);
}

void retimerGo(uint32_t ch, const uint8_t *req, uint32_t n);
void retimerPattern(uint32_t ch, uint32_t v);
void usbcTrainingEnd(uint32_t ch);

// The AUX request capture also feeds retimerGo (fixed VS/PE retimer, below), so it runs without the log.
void usbcTraceWrite(uint32_t hw, uint32_t v) {
	if ((hw == Seg2 + 0x2318 || hw == Seg2 + 0x2418) && v)	// DP2/DP3_DP_DPHY_TRAINING_PATTERN_SEL: TPS2+
		retimerPattern((hw - Seg2 - 0x2118) / 0x100 - 1, v);
	if ((hw == Seg2 + 0x2308 || hw == Seg2 + 0x2408) && (v & 0x10))  // DP2/DP3_DP_LINK_CNTL TRAINING_COMPLETE
		usbcTrainingEnd((hw - Seg2 - 0x2108) / 0x100 - 1);
	if (gUsbcLog && hw >= Dig2Dp2First && hw <= Dig2Dp2Last && gDigTrLines < 600) {
		gDigTrLines++;
		LOG("usbc: dig2 wr %x = %x", hw - Seg2, v);
		return;
	}
	if (hw < AuxTrFirst || hw > AuxTrLast)
		return;
	uint32_t ch = (hw - AuxTrFirst) / AuxTrStride, off = (hw - AuxTrFirst) % AuxTrStride;
	auto &t = gAuxTr[ch];
	if (off == 6 && !(v & 1)) {	 // AUX_SW_DATA, write mode
		if (v & 0x80000000u)  // AUX_SW_AUTOINCREMENT_DISABLE: index given
			t.pos = (v >> 16) & 0x1f;
		if (t.pos < sizeof(t.cur)) {
			t.cur[t.pos++] = v >> 8;
			t.nCur = t.pos > t.nCur ? t.pos : t.nCur;
		}
		if (!t.pos || (v & 0x80000000u && !((v >> 16) & 0x1f)))
			t.nCur = t.pos;
	} else if (off == 1 && (v & 1)) {  // AUX_SW_GO
		retimerGo(ch, t.cur, t.nCur);
		auxTrFlush(ch);
		memcpy(t.req, t.cur, sizeof(t.req));
		t.nReq = t.nCur;
		t.nRep = 0;
		t.nCur = t.pos = 0;
		t.goUs = nowUs();
		t.live = gUsbcLog;
	}
}

// USB-C 4-lane links train (CR+EQ+align at HBR2 x4) but lose EQ on lanes 0/3 as soon as video starts:
// sink IRQ -> AGDC retrains -> loop every ~150 ms, both screens blank (usbc run 10-27 16:30). Linux on the
// same port never gets EQ on lane 3 at x4 and settles at HBR2 x2. Report MAX_LANE_COUNT (DPCD 0x002 and
// the extended 0x2202) as 2 on the USB-C AUX channels so DAL trains x2 too. -rmbusbc4lane: off.
bool gUsbc4Lane;

// HBR2 x2 trains (CR + EQ + interlane align) but lane 0 drops lock ~1 ms after TPS off, retrain loop =
// flashy picture with one ~100 s stable window (usbc run 10-27 17:15). Test for signal integrity: also
// report MAX_LINK_RATE (DPCD 0x001 / 0x2201) as HBR (0x0a) on the USB-C AUX channels. Result: same lane 0
// loss at HBR x2 (usbc run 10-27 17:30) = not signal integrity, so now opt-in: -rmbusbchbr.
bool gUsbcHbr;

// At HBR2 x1 the USB-C link trains (202 = 07, 204 = 81) and still drops within ~1 ms of DP_VID_STREAM_ENABLE
// (sink IRQ, 0x200C = 01: CR only), every retrain (usbc run 10-27 16:40). The DP2 stream writes differ from
// Linux (logs/linux-usbc-replug.txt) only in DP_SEC_CNTL GSP3_ENABLE (bit 23: Navi DAL's HDR metadata SDP,
// Linux never sends it) and AFMT_MEM_PWR = 0x100 (Linux 0x101/0x1: MEM_PWR_DIS, audio SRAM kept powered).
// Do it like Linux on DIG2/DIG3 (the USB-C ones). -rmbusbcsdp: off.
bool gUsbcSdp;
uint64_t usbcSdpFix(uint32_t hw, uint64_t val) {
	if (gUsbcSdp)
		return val;
	uint64_t v = val;
	if (hw == Seg2 + 0x232b || hw == Seg2 + 0x242b)  // DP2/DP3_DP_SEC_CNTL
		v &= ~0x00800000ull;
	else if (hw == Seg2 + 0x2287 || hw == Seg2 + 0x2387)  // AFMT2/AFMT3_AFMT_MEM_PWR
		v |= 1;
	static uint32_t logged;
	if (v != val && logged++ < 20)
		LOG("usbc: %s %x: %llx -> %llx (like Linux)", (hw & 0xff) == 0x2b ? "DP_SEC_CNTL GSP3 off" : "AFMT_MEM_PWR_DIS",
			hw - Seg2, val & 0xFFFFFFFF, v & 0xFFFFFFFF);
	return v;
}

// DAL's AUX_SW_DATA reads after a native read: [0] stale, [1] reply cmd, [2 + i] = DPCD addr + i.
uint32_t usbcLaneCap(uint32_t ch, const AuxTr &t, uint32_t i, uint32_t v) {
	if (ch == 0 || t.nReq < 4 || (t.req[0] >> 4) != 9 || i < 2)
		return v;
	uint32_t addr = (t.req[0] & 0xFu) << 16 | t.req[1] << 8 | t.req[2], len = t.req[3] + 1u;
	static const uint32_t rates[] {0x00001, 0x02201};
	for (uint32_t cap : rates) {
		if (!gUsbcHbr || cap < addr || cap - addr >= len || i - 2 != cap - addr)
			continue;
		uint32_t b = (v >> 8) & 0xFF;
		if (b <= 0x0a)
			return v;
		static uint32_t logged;
		if (logged++ < 20)
			LOG("usbc: aux%u DPCD %x MAX_LINK_RATE %x -> a (HBR cap)", ch + 1, cap, b);
		return (v & ~0xFF00u) | 0x0a << 8;
	}
	static const uint32_t caps[] {0x00002, 0x02202};
	for (uint32_t cap : caps) {
		if (gUsbc4Lane || cap < addr || cap - addr >= len || i - 2 != cap - addr)
			continue;
		uint32_t b = (v >> 8) & 0xFF;
		if ((b & 0x1F) <= 2)
			return v;
		static uint32_t logged;
		if (logged++ < 20)
			LOG("usbc: aux%u DPCD %x MAX_LANE_COUNT %x -> %x (x2 like Linux)", ch + 1, cap, b, (b & 0xE0) | 2);
		return (v & ~0xFF00u) | ((b & 0xE0) | 2) << 8;
	}
	return v;
}

uint32_t usbcTraceRead(uint32_t hw, uint32_t v) {
	if (hw < AuxTrFirst || hw > AuxTrLast || (hw - AuxTrFirst) % AuxTrStride != 6)
		return v;
	uint32_t ch = (hw - AuxTrFirst) / AuxTrStride;
	auto &t = gAuxTr[ch];
	v = usbcLaneCap(ch, t, t.nRep, v);
	if (t.nRep < sizeof(t.rep))
		t.rep[t.nRep++] = v >> 8;
	return v;
}

// RDPCSTX0 liveness around every DAL register access: shows whether PHY A dies on a DAL access
// or between two of them (another agent: DMUB firmware, PMFW).
bool gPhyAlive;
uint64_t gLastAccessUs;
uint32_t gLastReg;
bool gLastRd;

void phyEnter(bool rd, uint32_t r) {
	if (!phyPollOn())
		return;
	bool alive = mmioRead(PhyA) != 0;
	static uint32_t logged;
	if (gPhyAlive && !alive && logged++ < 5) {
		LOG("phy: RDPCSTX0 died between DAL accesses: after %s %x (%llu us ago), before %s %x", gLastRd ? "read" : "write",
			gLastReg, nowUs() - gLastAccessUs, rd ? "read" : "write", r);
		traceDump("died between DAL accesses");
	}
	gPhyAlive = alive;
}

void phyExit(bool rd, uint32_t r, uint32_t hw, uint32_t val) {
	if (!phyPollOn())
		return;
	bool alive = mmioRead(PhyA) != 0;
	static uint32_t logged;
	if (gPhyAlive && !alive && logged++ < 5) {
		LOG("phy: RDPCSTX0 died right after DAL %s reg %x (hw %x) val %x", rd ? "read" : "write", r, hw, val);
		traceDump("died on a DAL access");
	}
	gPhyAlive = alive;
	gLastAccessUs = nowUs();
	gLastReg = r;
	gLastRd = rd;
}

extern bool gKeepPhyWrites;

// HUBPREQn_DCSURF_SURFACE_CONTROL (pipe stride 0xdc): with DCC decode on, the scanout is scrambled
// (Sequoia wallpaper recognizable only by color); with it cleared the image is clean, so the
// framebuffer content is not actually DCC-compressed the way HUBP expects. Clear all DCC enables /
// independent-block bits. -rmbdcc keeps them.
bool gKeepDcc;
constexpr uint32_t SurfCtl0 = 0x3ada, SurfCtlDcc = 0x2626;
bool isSurfCtl(uint32_t hw) { return hw >= SurfCtl0 && hw <= SurfCtl0 + 3 * 0xdc && (hw - SurfCtl0) % 0xdc == 0; }
bool isPhyHole(uint32_t hw);

// HUBPREQn_DCN_VM_SYSTEM_APERTURE_LOW/HIGH_ADDR: on the APU the framebuffer (MC 0xf4xxxxxxxx) is only
// reachable through the system aperture. The GOP sets it for HUBP0 only and Navi23 DAL (dGPU, no
// vm_pa_config) never writes it, so any other pipe fetches nothing: HUBP underflow, the screen shows
// the MPCC background (0,0,0 = pure green on a YCbCr HDMI stream). Program it like Linux
// hubp21_set_vm_system_aperture_settings from DCN_VM_FB_LOCATION before each surface address write.
// -rmbnoaperture leaves it.
bool gNoAperture;
constexpr uint32_t SurfAddr0 = 0x3aca, AptLow0 = 0x3af5, AptHigh0 = 0x3af6, FbLocBase = 0x3935, FbLocTop = 0x3936;
bool isSurfAddr(uint32_t hw) { return hw >= SurfAddr0 && hw <= SurfAddr0 + 3 * 0xdc && (hw - SurfAddr0) % 0xdc == 0; }
void fixAperture(uint32_t pipe) {
	uint32_t base = mmioRead(FbLocBase) & 0xFFFFFF, top = mmioRead(FbLocTop) & 0xFFFFFF;
	if (!base || top < base)
		return;
	uint32_t lo = base << 6, hi = ((top + 1) << 6) - 1;  // 16 MB units -> 256 KB units
	uint32_t off = pipe * 0xdc;
	if (mmioRead(AptLow0 + off) == lo && mmioRead(AptHigh0 + off) == hi)
		return;
	static uint32_t logged;
	if (logged++ < 8)
		LOG("dcn: HUBP%u system aperture %x-%x -> %x-%x", pipe, mmioRead(AptLow0 + off), mmioRead(AptHigh0 + off), lo, hi);
	mmioWrite(AptLow0 + off, lo);
	mmioWrite(AptHigh0 + off, hi);
}

// DCHUBBUB_DETn_CTRL: DCN 3.1.5 splits the 1024 KB return buffer (16 x 64 KB segments) between per-pipe
// detile buffers and the compressed buffer; Navi23 (DCN 3.0, fixed DET) DAL never sizes it. The GOP
// gives DET0 3 segments and every other pipe 0 -> that HUBP can't fetch at all (HUBP_UNDERFLOW, same
// green screen). Give an unsized pipe Linux's DCN 3.1.5 default 192 KB (3 segments) if the buffer has room.
// -rmbnodet leaves it.
bool gNoDet;
constexpr uint32_t CompbufCtl = 0x398b, Det0Ctl = 0x398c, CrbSegs = 16, DefaultDetSegs = 3;
void fixDet(uint32_t pipe) {
	if (mmioRead(Det0Ctl + pipe) & 7)
		return;
	uint32_t used = mmioRead(CompbufCtl) & 0x1f;
	for (uint32_t i = 0; i < 4; i++)
		used += mmioRead(Det0Ctl + i) & 7;
	uint32_t segs = used >= CrbSegs ? 0 : CrbSegs - used < DefaultDetSegs ? CrbSegs - used : DefaultDetSegs;
	LOG("dcn: HUBP%u DET size 0 -> %u segments (%u in use)", pipe, segs, used);
	if (segs)
		mmioWrite(Det0Ctl + pipe, segs);
}

// DP_DTOn_MODULO (DCCG, seg1 0xC0 + 0x82 + 4n): pixel clock = DTO ref * PHASE / MODULO, and DAL
// writes MODULO = its idea of the DTO ref (Navi23: 730 MHz). Rembrandt's DP DTO ref is dprefclk =
// 600 MHz (Linux dcn31_clk_mgr), so the panel ran at 49.3 Hz instead of 60 and flashed white on
// static screens. Rescale MODULO to the real ref. -rmbdto keeps DAL's value.
bool gKeepDto;
constexpr uint32_t DpDto0Modulo = 0xC0 + 0x82, NaviDtoRefKhz = 730000, RmbDtoRefKhz = 600000;
bool isDtoModulo(uint32_t hw) { return hw >= DpDto0Modulo && hw <= DpDto0Modulo + 3 * 4 && (hw - DpDto0Modulo) % 4 == 0; }
// DCHUBBUB_ARB_DRAM_STATE_CNTL: with self-refresh (stutter) allowed, DCN runs on Navi23's SR
// watermarks and the panel shows random-height grey/white/yellow/blue bands below the menu bar,
// much more often with 16 vCPUs (DRAM contention). Force SR disallowed (FORCE_ENABLE=1, VALUE=0),
// as Linux does with disable_stutter. -rmbstutter keeps DAL's value.
bool gKeepStutter;
// Navi23 DAL's dcn30 SMU mailbox (msg 0x1628a / arg 0x16273 / resp 0x16274) has no PMFW behind it on
// Rembrandt. After every S3 wake DAL sends GetSmuVersion (msg 2) and busy-polls resp twice (before + after
// the send) until timeout: ~60k reads/s for ~6.4 s = the slow wake (found 11-15). Answer resp reads with
// DALSMC_Result_Failed (0xFF): same outcome as the timeout (smu_present stays false), without the wait.
// Never answer OK: DAL would then read the DPM table from a PMFW that doesn't exist. -rmbdalsmcwait = old.
bool gDalSmcWait;
constexpr uint32_t DalSmcResp = 0x16274, DalSmcFailed = 0xFF;
constexpr uint32_t DramStateCntl = 0x39bc, SrForceEnable = 2, SrForceValue = 1;
constexpr uint32_t DmcubInbox1Wptr = Seg2 + 0x1d6, DmcubInbox1Rptr = Seg2 + 0x1d7, DmcubCntl = Seg2 + 0x1f6,
				   DmcubCntl2 = Seg2 + 0x200, DmcubScratch0 = Seg2 + 0x1e3, DmcubCw4OffLo = Seg2 + 0x1bd,
				   DmcubCw4OffHi = Seg2 + 0x1be;
bool inboxHeld();
extern uint32_t gDalWptr;

mach_vm_address_t orgRead, orgWrite;
constexpr uint32_t DalSlots = 16;
thread_t gDalThreads[DalSlots];

int dalEnter() {
	thread_t self = current_thread();
	for (uint32_t i = 0; i < DalSlots; i++) {
		thread_t expected = nullptr;
		if (__atomic_compare_exchange_n(&gDalThreads[i], &expected, self, false, __ATOMIC_ACQ_REL, __ATOMIC_RELAXED))
			return static_cast<int>(i);
	}
	return -1;
}

void dalLeave(int slot) {
	if (slot >= 0)
		__atomic_store_n(&gDalThreads[slot], nullptr, __ATOMIC_RELEASE);
}

bool inDal() {
	thread_t self = current_thread();
	for (uint32_t i = 0; i < DalSlots; i++)
		if (__atomic_load_n(&gDalThreads[i], __ATOMIC_ACQUIRE) == self)
			return true;
	return false;
}

uint64_t wrapRead(uint64_t helper, uint64_t reg, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	uint32_t r = reg & 0xFFFFFFFF;
	if (r >= PgFirst && r <= PgLast) {
		uint32_t off = r - Seg2;
		if (isPgStatus(off))
			return (gPgShadow[r - 1 - PgFirst] & (1u << 8)) ? (2u << 30 | 2u << 28) : 0;
		return gPgShadow[r - PgFirst];
	}
	if ((r == DmcubInbox1Wptr || r == DmcubInbox1Rptr) && inboxHeld()) {
		uint32_t hwW = mmioRead(DmcubInbox1Wptr);
		if (r == DmcubInbox1Wptr || mmioRead(DmcubInbox1Rptr) == hwW)
			return gDalWptr;
	}
	uint32_t hw = remap(r, false);
	if (!gDalSmcWait && hw == DalSmcResp)
		return DalSmcFailed;
	auxDalTouch(hw);
	if (!gKeepPhyWrites && isPhyHole(hw)) {
		static uint32_t logged;
		if (logged++ < 60 && rmbVerbose())
			LOG("phy: skipped DAL read of undefined reg %x (hw %x)", r, hw);
		return 0;
	}
	phyEnter(true, r);
	int dalSlot = dalEnter();
	auto v = reinterpret_cast<Fn6>(orgRead)(helper, hw, c, d, e, f);
	dalLeave(dalSlot);
	if (auto k = fieldKind(hw); k != Fields::None)
		v = fieldsToDal(k, v & 0xFFFFFFFF);
	traceAccess(true, r, hw, v & 0xFFFFFFFF);
	v = (v & ~0xFFFFFFFFull) | usbcTraceRead(hw, v & 0xFFFFFFFF);
	phyExit(true, r, hw, v & 0xFFFFFFFF);
	if (r == CcDcPipeDis) {
		static bool logged;
		if (!logged) {
			logged = true;
			LOG("dcn: CC_DC_PIPE_DIS %llx -> %llx (pipe 4 absent on DCN 3.1.2)", v & 0xFFFFFFFF, (v | 0x10) & 0xFFFFFFFF);
		}
		v |= 0x10;
	}
	return v;
}

// DMCUB inbox 1: log every command DAL submits (slots between the old and new WPTR) with the
// DMCUB run state, to see what reaches the firmware and when. The ring lives at code window 4
// (VRAM offset = CW4 offset - GCMC FB base).

// Linux DCN3.x hooks enable_display_power_gating to a dummy and never sends
// DMUB_CMD__VBIOS_ENABLE_DISP_POWER_GATING; Navi23 DAL does, and RDPCSTX0 dies right after.
// Turn those commands into DMUB_CMD__NULL before the firmware sees them (-rmbpwrgate: keep them).
bool gKeepPwrGate;

// Linux dcn31_init_hw does send them via bios_golden_init (global PIPE_INIT + per-pipe DISABLE)
// when the VBIOS isn't in accelerated mode, i.e. a cold DCN after S3. GOP-trained boots don't need
// them, but after an S3 sleep the PHY died ~10 ms into wake training with them NULLed (s3wake6).
// Pass them through after a power loss until the first transmitter cmd (-rmbnocoldpg: never).
bool gDcnCold, gNoColdPg;

// Navi23 DAL's dce110_edp_power_control decides on/off from PWRSEQ_STATE, which on DCN3.1 stays "on"
// after the DMUB firmware cuts panel VDD: every link-training attempt sends LVTMA POWER_OFF (VBIOS
// sub 0xf, action 0x0d) + transmitter POWER_OFF (sub 1, action 0x0d), then skips POWER_ON, so the
// panel trains unpowered (CR 0 on all lanes). Turn the power-offs into NULL cmds (-rmbedpoff: keep).
bool gKeepEdpOff;

// With the power-offs gone the panel keeps VDD, so every later POWER_ON (sub 0xf / sub 1, action
// 0x0c) is redundant, and the firmware sometimes kills RDPCSTX0 processing one (s3wake5: display went
// offline right after the wake modeset, DISABLE then POWER_ON 530 ms later, PHY 0, DMUB wedged).
// Let one through after boot and after each S3 sleep (VDD really off then), NULL the rest
// (-rmbedpon: keep them all).
bool gKeepEdpOn;
bool gEdpPowered;
// A POWER_OFF really reached DMUB since the last passed POWER_ON. gEdpPowered alone can't say "panel
// is off": a GOP-lit boot never sends a POWER_ON (auto-1024-0745: replay skipped, shutdown lines).
bool gEdpOffDone;

// With VDD kept on, shutdown and sleep left the panel lit with no stream: vertical lines crept in
// instead of black (auto-1017-1943/2000). Between a system shutdown/sleep notice and the next eDP
// power-up, let DAL's POWER_OFF through (-rmbedpoffkeep: keep NULLing them); the following POWER_ON
// then goes through too, since the panel really is off.
bool gPanelOffOk, gKeepEdpOffAlways;

// But kIOMessageSystemWillPowerOff only arrives after "CPU halted", long after DAL's last POWER_OFF
// (sent at display sleep / WindowServer exit) was NULLed, so nothing turned the panel off and the
// lines stayed (auto-1017-2023). Keep a copy of the last dropped pair and replay it at shutdown.
uint64_t gEdpOffCmd[2][8];  // [0] = sub 0xf, [1] = sub 1
uint32_t gEdpOffSaved;
// With no display sleep before shutdown nothing was dropped, so there's no pair to replay and
// DAL's own POWER_OFF only comes after our MODE2 (DMUB stuck, lines again: auto-1024-0631).
// The passed POWER_ON pair is the same command with action 0x0c, so keep it and flip it to 0x0d.
uint64_t gEdpOnCmd[2][8];
uint32_t gEdpOnSaved;

// RDPCSTX1 (PHY B, HDMI) CNTL / PHY_CNTL0 / PHY_CNTL6 and RDPCSTX0_CNTL, for the HDMI logs.
// PHY B is never read from the CPU (see isPhyHole): logs 0xdead for it unless -rmbphybcpu.
uint32_t phyRead(uint32_t hw);
#define PHYB_REGS phyRead(Seg2 + 0x2a08), phyRead(Seg2 + 0x2a18), phyRead(Seg2 + 0x2a1e), mmioRead(Seg2 + 0x2930)

// When the stream goes away Navi23 DAL powers down every COMBO-PHY PLL (VBIOS SET_PIXEL_CLOCK, sub 2,
// pixclk 0, pll_id ATOM_COMBOPHY_PLL0-5 = 20-25). Linux DCN3.1 drives DP from the DP DTO and never
// does that; afterwards RDPCSTX0 reads 0 and the firmware hangs in the next transmitter ENABLE.
// NULL those power-downs (-rmbpllpd: keep).
// Only PLL 20 (PHY A, eDP) though: Linux does power the other PHY PLLs down (cs_power_down, FORCE
// program), and with PHY B's dropped the first HDMI SET_PIXEL_CLOCK (PLL 21) hung DMUB for good with
// the whole RDPCSTX1 block reading 0 (auto-1019-1248). -rmbpllpdall: NULL all of 20-25 again.
bool gKeepPllPd, gDropAllPllPd, gUsbcPllPd;
// Bare-metal Linux (logs/linux-hdmi-dmub.txt) powers PLL 20-24 down 1.5 ms before the HDMI SET_PIXEL_CLOCK
// on PLL 21; ours never reach DMUB (sent at init with no OTG on). Keep the PLL 21-25 ones and send them
// later in a slot we NULL anyway (dropped eDP POWER_ON etc.) once an OTG runs. -rmbnopllpdlate: don't.
bool gNoPllPdLate;
uint64_t gPllPdCmd[5][8];
uint32_t gPllPdPend;
struct StreamInfo {
	uint32_t pixKhz, enc, depth;
};
StreamInfo gPendStream, gExtStream;
uint32_t gExtLink;

// Navi23 DAL sends a type 0x4c cmd after the watermarks in every commit (payload 0, pixclk 100 Hz, 1).
// In the yellow_carp firmware 0x4c is DMUB_CMD__FW_ASSISTED_MCLK_SWITCH, which Linux DCN3.1 never sends.
// DMUB hung on one in auto-1017-1852, and the HDMI SET_PIXEL_CLOCK right after one hangs every time.
// NULL them (-rmbfams: keep).
bool gKeepFams;

// DMUB ABM SET_BACKLIGHT (type 0x42 sub 2): Navi23 DAL's ABM was never set up for this panel in the
// Rembrandt firmware (no ABM SET_PIPE), so program the PWM like Linux dce_driver_set_backlight and
// NULL the cmd (-rmbabm: pass it). level = u16.16 duty, 0x10000 = full; kept >= 10% (>= 5.5% with
// -rmblowpwm) so high-cutoff panels like CSOT 0x1659 never turn off the backlight at min slider.
constexpr uint32_t BlPwmCntl = 0x34C0 + 0x2f19, BlPwmPeriod = BlPwmCntl + 2, BlPwmLock = BlPwmCntl + 3;

// After S3 the DMUB firmware owns PWRSEQ0 (auto-1022-1102: the whole block reads 0 and ignores CPU and
// host writes; PWRSEQ1 stays writable), the DCN3.1 way: Linux always drives the panel PWM through DMUB
// PANEL_CNTL HW_INIT (hands the saved PWM regs to the fw, which restores them) + ABM SET_BACKLIGHT.
// The regs are saved while the CPU still owned the PWM. -rmbnofwbl: just skip like before.
struct BlRegs {
	uint32_t cntl, period, refDiv1, refDiv2;
};
BlRegs gBlSaved;
bool gNoFwBl, gPanelCntlInit, gLowPwm, gNoBlOff;
volatile bool gBlOff;
bool cpuOwnsPwm() { return mmioRead(BlPwmPeriod) & 0xffff; }
void dmubBacklight(uint32_t level);

// Correction (auto-1022-1212): PWRSEQ0 is not fw-owned, it is DEAD. It died between display sleep
// (+139 s) and the next modeset (+142 s), long before S3, with no ABM SET_PIPE passed. Then the whole
// block times out on the register bus (RBBMIF_INT_STATUS timeout addr 0x63e1), reads 0 and drops
// writes, the fw too (PANEL_CNTL replies current_backlight 0), and the PWM keeps its last duty (the 2%
// display-sleep dim -> "super dark"). Host test, VM off: one DCIO_SOFT_RESET.PWRSEQ0_SOFT_RESET pulse
// brings it back at reset defaults, then the CPU lock/write/unlock works; hole reads/writes at the Navi
// LVTMA_PWRSEQ addresses (0x5d43-0x5d47), zero REF_DIVs, CNTL2/LOCK writes do NOT kill it. So revive it
// and restore everything saved while it lived, REF_DIV1 + PANEL_PWRSEQ_CNTL (DIGON override = panel
// VDD) first. -rmbnorevive: the DMUB PANEL_CNTL path above.
constexpr uint32_t DcioSoftReset = Seg2 + 0x289e, Pwrseq0SoftReset = 1u << 16, PsCntl = Seg2 + 0x2f14,
				   PsDelay1 = PsCntl + 2, PsDelay2 = PsCntl + 3, PsRefDiv1 = PsCntl + 4, BlPwmCntl2 = BlPwmCntl + 1,
				   PsRefDiv2 = PsCntl + 9;
struct PwrseqRegs {
	uint32_t cntl, delay1, delay2, refDiv1, blCntl, blCntl2, period, lock, refDiv2;
};
PwrseqRegs gPs;
bool gNoRevive;
uint32_t gRevives;

// Alive but at reset defaults (PERIOD 1, BL_PWM_EN off) is not a state to save or to write a duty into.
bool pwrseqProgrammed(uint32_t period, uint32_t blCntl) { return (period & 0xffff) > 1 && (blCntl & 0x80000000); }

// Who kills PWRSEQ0? Every death so far came at a display off whose DMUB cmds were all NULLed, so check
// it around every CPU write (DAL, raw AmdRegisterAccess, VBIOS tables) while it lives. Only while alive:
// a dead block costs a 33 us bus timeout per read.
bool gPsAlive;
bool gPsWatchOn;
void pwrseqWatch(bool before, const char *what, uint32_t reg, uint32_t val) {
	if (!gPsWatchOn || !gPsAlive || (mmioRead(BlPwmPeriod) & 0xffff))
		return;
	gPsAlive = false;
	static uint32_t logged;
	if (logged++ < 6) {
		LOG("bl: PWRSEQ0 died %s %s %x = %x", before ? "BEFORE (async, not this write)" : "right after", what, reg, val);
		// 256 trace lines hold the display-off path ~6 s at the serial cap (slows every sleep); -rmbpsdump.
		static int dump = -1;
		if (dump < 0)
			dump = checkKernelArgument("-rmbpsdump");
		if (dump && logged <= 2)
			traceDump("PWRSEQ0 died");
	}
}

void psDiagBoot();

void savePwrseq0() {
	PwrseqRegs p = {mmioRead(PsCntl),	 mmioRead(PsDelay1),   mmioRead(PsDelay2),
					mmioRead(PsRefDiv1), mmioRead(BlPwmCntl),  mmioRead(BlPwmCntl2),
					mmioRead(BlPwmPeriod), mmioRead(BlPwmLock), mmioRead(PsRefDiv2)};
	// auto-1022-1743: after S3 the block came back by itself at reset defaults (PERIOD 1, BL_PWM_CNTL 0);
	// saving that made the next revive "restore" duty 0 -> panel lit but backlight off after wake.
	if (!pwrseqProgrammed(p.period, p.blCntl))
		return;
	gPsAlive = true;
	// Never overwrite the saved ON snapshot with panel-off, BLON-off, or zero-duty state (credit: Game-5040).
	if (gPs.period && (!(p.cntl & 0x10) || !(p.cntl & 1u) || !(p.blCntl & 0xffffu)))
		return;
	if (!gPs.period)
		psDiagBoot();
	if (!gPs.period)
		LOG("bl: PWRSEQ0 saved: CNTL %x DELAY1 %x DELAY2 %x REF_DIV1 %x BL_PWM_CNTL %x CNTL2 %x PERIOD %x LOCK %x REF_DIV2 %x",
			p.cntl, p.delay1, p.delay2, p.refDiv1, p.blCntl, p.blCntl2, p.period, p.lock, p.refDiv2);
	gPs = p;
}

// auto-1022-1243: revive #10 came back at reset defaults (CNTL 0 STATE 14 PERIOD 1) with every restore
// write lost (written 2 us after the reset) -> PANEL_PWRSEQ off -> eDP retrain failed after wake, panel
// dark for good. So hold the reset longer, wait until the block answers, restore, read back and retry.
void restorePwrseq0() {
	mmioWrite(PsRefDiv1, gPs.refDiv1);
	mmioWrite(PsCntl, gPs.cntl);
	mmioWrite(PsDelay1, gPs.delay1);
	mmioWrite(PsDelay2, gPs.delay2);
	mmioWrite(PsRefDiv2, gPs.refDiv2);
	mmioWrite(BlPwmPeriod, gPs.period);
	mmioWrite(BlPwmCntl2, gPs.blCntl2);
	mmioWrite(BlPwmCntl, gPs.blCntl);
	mmioWrite(BlPwmLock, gPs.lock & ~0x101u);
}

bool revivePwrseq0(uint32_t level) {
	if (gNoRevive || !gPs.period)
		return false;
	uint32_t sr = mmioRead(DcioSoftReset);
	mmioWrite(DcioSoftReset, sr | Pwrseq0SoftReset);
	IODelay(50);
	mmioWrite(DcioSoftReset, sr & ~Pwrseq0SoftReset);
	uint32_t waitUs = 0;
	while (!(mmioRead(BlPwmPeriod) & 0xffff) && waitUs < 1000) {
		IODelay(10);
		waitUs += 10;
	}
	uint32_t tries = 0, cntl = 0, per = 0;
	if (mmioRead(BlPwmPeriod) & 0xffff) {
		for (; tries < 5; tries++) {
			if (tries)
				IODelay(100);
			restorePwrseq0();
			cntl = mmioRead(PsCntl);
			per = mmioRead(BlPwmPeriod);
			if (cntl == gPs.cntl && (per & 0xffff) == (gPs.period & 0xffff))
				break;
		}
	}
	bool ok = cntl == gPs.cntl && pwrseqProgrammed(per, mmioRead(BlPwmCntl));
	// auto-1022-1755: after revive #8 every reg was right (STATE 41f, PWM toggling on the pin, OTG + PHY
	// lit) yet the panel was black with no glow: the death dropped DIGON (panel VDD), the panel reset and
	// lost the eDP link trained before. Retrain it.
	if (ok) {
		gPsAlive = true;
		panelRetrain();
	}
	if (gRevives++ < 40)
		LOG("bl: PWRSEQ0 revived #%u for level %x (DCIO_SOFT_RESET %x, alive after %u us, %u restores): CNTL %x STATE %x "
			"BL_PWM_CNTL %x PERIOD %x LOCK %x%s",
			gRevives, level, sr, waitUs, tries + 1, mmioRead(PsCntl), mmioRead(PsCntl + 1), mmioRead(BlPwmCntl),
			mmioRead(BlPwmPeriod), mmioRead(BlPwmLock),
			ok ? "" : (mmioRead(BlPwmPeriod) & 0xffff) ? " - RESTORE FAILED" : " - STILL DEAD");
	return ok;
}

// Long-S3 dark panel (BM 10-28..30): right after the wake vbs_post PWRSEQ0 is alive at reset defaults
// (PERIOD 1), ~8 s later (DMUB reload + VBIOSSMC votes in between) it reads all 0 and the DCIO soft reset
// no longer brings it back (revive STILL DEAD for minutes; panel VDD/HPD never return). Which clock or
// power gate takes it is unknown, so: snapshot the DCCG/DMU/PG/RBBMIF/DCIO regs while it works at boot,
// poll it every 10 ms after wake (dmub poller) logging the death moment + changes of a few gate/status
// regs, diff everything at death, then try one gate at a time (each followed by the normal reset+restore)
// and log which one revives it. -rmbnopsdiag: off.
struct PsDiagReg {
	uint32_t hw;
	const char *name;
};
constexpr uint32_t DcSeg1 = 0xC0;
constexpr PsDiagReg PsDiagRegs[] = {
	{DcSeg1 + 0x48, "DPREFCLK_CGTT_BLK_CTRL"}, {DcSeg1 + 0x49, "DCCG_GATE_DISABLE_CNTL4"},
	{DcSeg1 + 0x4b, "REFCLK_CGTT_BLK_CTRL"}, {DcSeg1 + 0x55, "DCCG_DS_CNTL"}, {DcSeg1 + 0x58, "DPREFCLK_CNTL"},
	{DcSeg1 + 0x71, "DISPCLK_FREQ_CHANGE_CNTL"}, {DcSeg1 + 0x72, "DC_MEM_GLOBAL_PWR_REQ_CNTL"},
	{DcSeg1 + 0x74, "DCCG_GATE_DISABLE_CNTL"}, {DcSeg1 + 0x75, "DISPCLK_CGTT_BLK_CTRL"},
	{DcSeg1 + 0x76, "SOCCLK_CGTT_BLK_CTRL"}, {DcSeg1 + 0x7c, "DCCG_GATE_DISABLE_CNTL2"},
	{DcSeg1 + 0x7d, "SYMCLK_CGTT_BLK_CTRL"}, {DcSeg1 + 0x7f, "DCCG_DISP_CNTL"}, {DcSeg1 + 0xa6, "DCCG_SOFT_RESET"},
	{Seg2 + 0x5a, "DCCG_GATE_DISABLE_CNTL3"}, {Seg2 + 0x80, "DOMAIN0_PG_CONFIG"}, {Seg2 + 0x81, "DOMAIN0_PG_STATUS"},
	{Seg2 + 0x83, "DOMAIN1_PG_STATUS"}, {Seg2 + 0x85, "DOMAIN2_PG_STATUS"}, {Seg2 + 0x87, "DOMAIN3_PG_STATUS"},
	{Seg2 + 0x8a, "DOMAIN16_PG_STATUS"}, {Seg2 + 0x8c, "DOMAIN17_PG_STATUS"}, {Seg2 + 0x8e, "DOMAIN18_PG_STATUS"},
	{Seg2 + 0x93, "DC_IP_REQUEST_CNTL"}, {Seg2 + 0xca, "CC_DC_PIPE_DIS"}, {Seg2 + 0xcb, "DMU_CLK_CNTL"},
	{Seg2 + 0xcc, "DMU_MEM_PWR_CNTL"}, {Seg2 + 0xcf, "ZSC_CNTL"}, {Seg2 + 0xd0, "ZSC_CNTL2"},
	{Seg2 + 0xd6, "DMU_MISC_ALLOW_DS_FORCE"}, {Seg2 + 0xd7, "ZSC_STATUS"}, {Seg2 + 0x17a, "DMCUB_RBBMIF_SEC_CNTL"},
	{Seg2 + 0x17f, "RBBMIF_TIMEOUT"}, {Seg2 + 0x180, "RBBMIF_STATUS"}, {Seg2 + 0x181, "RBBMIF_STATUS_2"},
	{Seg2 + 0x182, "RBBMIF_INT_STATUS"}, {Seg2 + 0x185, "RBBMIF_STATUS_FLAG"}, {Seg2 + 0x2880, "DC_PINSTRAPS"},
	{Seg2 + 0x2884, "INTERCEPT_STATE"}, {Seg2 + 0x289e, "DCIO_SOFT_RESET"}, {Seg2 + 0x2f10, "PWRSEQ0_GPIO_EN"},
	{Seg2 + 0x2f11, "PWRSEQ0_GPIO_CTRL"}, {Seg2 + 0x2f13, "PWRSEQ0_GPIO_A_Y"}, {Seg2 + 0x2f14, "PWRSEQ0_CNTL"},
	{Seg2 + 0x2f15, "PWRSEQ0_STATE"}, {Seg2 + 0x2f18, "PWRSEQ0_REF_DIV1"}, {Seg2 + 0x2f19, "PWRSEQ0_BL_PWM_CNTL"},
	{Seg2 + 0x2f1b, "PWRSEQ0_BL_PWM_PERIOD"}, {Seg2 + 0x2f1c, "PWRSEQ0_BL_PWM_LOCK"}};
constexpr uint32_t PsDiagN = sizeof(PsDiagRegs) / sizeof(PsDiagRegs[0]);
// Cheap set polled every 10 ms after wake (none in PWRSEQ0: a dead block costs a 33 us timeout per read).
constexpr uint32_t PsWatchIdx[] = {7, 25, 27, 30, 35, 20, 21, 22};  // GATE_DISABLE_CNTL, DMU_CLK, ZSC_CNTL/STATUS, RBBMIF_INT, PG16-18
uint32_t gPsBoot[PsDiagN];
bool gPsBootSnap, gPsDiagOff;
uint64_t gPsWakeUs;  // nonzero: armed by the wake vbs_post
bool gPsWakeAlive;
uint32_t gPsWatch[sizeof(PsWatchIdx) / sizeof(PsWatchIdx[0])];

void psSnap(uint32_t *v) {
	for (uint32_t i = 0; i < PsDiagN; i++)
		v[i] = mmioRead(PsDiagRegs[i].hw);
}

void psDiff(const char *tag) {
	uint32_t now[PsDiagN];
	psSnap(now);
	char buf[200];
	uint32_t len = 0, lines = 0;
	for (uint32_t i = 0; i < PsDiagN; i++) {
		if (gPsBootSnap && now[i] == gPsBoot[i])
			continue;
		int n = snprintf(buf + len, sizeof(buf) - len, " %s %x->%x", PsDiagRegs[i].name, gPsBootSnap ? gPsBoot[i] : 0, now[i]);
		if (n < 0 || len + n >= sizeof(buf) - 1) {
			buf[len] = 0;
			LOG("psdiag: %s vs boot:%s", tag, buf);
			lines++;
			len = 0;
			n = snprintf(buf, sizeof(buf), " %s %x->%x", PsDiagRegs[i].name, gPsBootSnap ? gPsBoot[i] : 0, now[i]);
		}
		len += n;
	}
	buf[len] = 0;
	LOG("psdiag: %s vs boot:%s%s", tag, buf, len || lines ? "" : " (no difference)");
}

bool psAlive() { return mmioRead(BlPwmPeriod) & 0xffff; }

// One gate at a time, each followed by revivePwrseq0 (DCIO soft reset + restore + retrain).
void psTryRevive() {
	static const struct { uint32_t hw, set; const char *what; } Steps[] = {
		{DcSeg1 + 0x74, 0x7c4e1f5f, "DCCG_GATE_DISABLE_CNTL all gates off"},
		{DcSeg1 + 0x49, 0x2001f, "DCCG_GATE_DISABLE_CNTL4 refclk root gates off"},
		{Seg2 + 0x5a, 0xf0ffff, "DCCG_GATE_DISABLE_CNTL3 all gates off"},
		{Seg2 + 0xcb, 0x70, "DMU_CLK_CNTL DMU/DMCU/RBBMIF gates off"},
		{DcSeg1 + 0x72, 0x1, "DC_MEM_GLOBAL_PWR_REQ_DIS"},
		{0, 0, "VBIOSSMC DisallowZstatesEntry + IdleOpt(0) again"}};
	for (auto &s : Steps) {
		if (s.hw) {
			uint32_t b = mmioRead(s.hw);
			mmioWrite(s.hw, b | s.set);
			LOG("psdiag: try %s: %x -> %x", s.what, b, mmioRead(s.hw));
		} else {
			uint32_t r1 = vbiosSmcSend(0x16, 0), r2 = vbiosSmcSend(0x12, 0);
			LOG("psdiag: try %s: resp %x %x", s.what, r1, r2);
		}
		IODelay(1000);
		bool before = psAlive();
		bool ok = revivePwrseq0(0);
		LOG("psdiag: after \"%s\": PWRSEQ0 %s before revive, revive %s", s.what, before ? "ALIVE" : "dead", ok ? "OK" : "failed");
		if (ok) {
			psDiff("revived");
			return;
		}
	}
}

void psDiagBoot() {
	if (gPsBootSnap)
		return;
	gPsDiagOff = !checkKernelArgument("-rmbpsdiag");
	if (gPsDiagOff)
		return;
	psSnap(gPsBoot);
	gPsBootSnap = true;
	char buf[200];
	uint32_t len = 0;
	for (uint32_t i = 0; i < PsDiagN; i++) {
		int n = snprintf(buf + len, sizeof(buf) - len, " %s %x", PsDiagRegs[i].name, gPsBoot[i]);
		if (n < 0 || len + n >= sizeof(buf) - 1) {
			buf[len] = 0;
			LOG("psdiag: boot:%s", buf);
			len = 0;
			n = snprintf(buf, sizeof(buf), " %s %x", PsDiagRegs[i].name, gPsBoot[i]);
		}
		len += n;
	}
	buf[len] = 0;
	LOG("psdiag: boot:%s", buf);
}

void psWakeArm() {
	if (gPsDiagOff || !checkKernelArgument("-rmbpsdiag"))
		return;
	gPsWakeAlive = psAlive();
	for (uint32_t i = 0; i < sizeof(PsWatchIdx) / sizeof(PsWatchIdx[0]); i++)
		gPsWatch[i] = mmioRead(PsDiagRegs[PsWatchIdx[i]].hw);
	gPsWakeUs = nowUs();
	LOG("psdiag: wake armed, PWRSEQ0 %s", gPsWakeAlive ? "alive" : "dead");
	psDiff("wake start");
}

// dmub poller, every 1-10 ms.
void psWakeTick() {
	if (!gPsWakeUs)
		return;
	uint64_t ms = (nowUs() - gPsWakeUs) / 1000;
	if (ms > 300000) {
		LOG("psdiag: wake watch done, PWRSEQ0 %s", psAlive() ? "alive" : "dead");
		gPsWakeUs = 0;
		return;
	}
	static uint32_t lines;
	for (uint32_t i = 0; i < sizeof(PsWatchIdx) / sizeof(PsWatchIdx[0]); i++) {
		auto &r = PsDiagRegs[PsWatchIdx[i]];
		uint32_t v = mmioRead(r.hw);
		if (v != gPsWatch[i] && lines < 120) {
			lines++;
			LOG("psdiag: +%llu ms %s %x -> %x (PWRSEQ0 %s)", ms, r.name, gPsWatch[i], v, gPsWakeAlive ? "alive" : "dead");
		}
		gPsWatch[i] = v;
	}
	// Alive: a cheap read. Dead: check every 100 ms only (each dead read = 33 us bus timeout).
	if (!gPsWakeAlive && ms % 100 >= 10)
		return;
	bool a = psAlive();
	if (a == gPsWakeAlive)
		return;
	gPsWakeAlive = a;
	static uint32_t flips;
	if (flips++ >= 12)
		return;
	LOG("psdiag: +%llu ms PWRSEQ0 %s", ms, a ? "CAME BACK" : "DIED");
	psDiff(a ? "came back" : "died");
	if (!a && flips <= 2)
		psTryRevive();
}

void setBacklight(uint32_t level) {
	gBlOff = false;
	if (level > 0x10000)
		level = 0x10000;
	uint32_t minLevel = gLowPwm ? (0x10000 / 18) : (0x10000 / 10);
	if (level < minLevel)
		level = minLevel;
	uint32_t per = mmioRead(BlPwmPeriod), bits = per >> 16 & 0x1f, cntl = mmioRead(BlPwmCntl);
	if (!(per & 0xffff) && revivePwrseq0(level)) {
		per = mmioRead(BlPwmPeriod);
		bits = per >> 16 & 0x1f;
		cntl = mmioRead(BlPwmCntl);
	}
	if ((per & 0xffff) && !pwrseqProgrammed(per, cntl) && gPs.period && !gNoRevive) {
		restorePwrseq0();
		static uint32_t restores;
		if (restores++ < 20)
			LOG("bl: PWRSEQ0 at reset defaults (BL_PWM_CNTL %x PERIOD %x) -> restored saved regs: CNTL %x BL_PWM_CNTL %x PERIOD %x",
				cntl, per, mmioRead(PsCntl), mmioRead(BlPwmCntl), mmioRead(BlPwmPeriod));
		per = mmioRead(BlPwmPeriod);
		bits = per >> 16 & 0x1f;
		cntl = mmioRead(BlPwmCntl);
	}
	// auto-1021-1528: during a modeset both read 0 (block not readable); writing would set duty 0.
	if (!(per & 0xffff) || !(cntl & 0x80000000)) {
		// only when PERIOD is unreadable: the ring handler (inbox lock held) calls us only when it reads
		if (!gNoFwBl && gBlSaved.period && !(per & 0xffff)) {
			dmubBacklight(level);
			return;
		}
		LOG("bl: level %x skipped: BL_PWM_CNTL %x PERIOD %x unreadable (PWRSEQ0 CNTL %x REF_DIV1 %x, PWRSEQ1 BL %x, "
			"RBBMIF_SEC %x)", level, cntl, per, mmioRead(Seg2 + 0x2f14), mmioRead(Seg2 + 0x2f18), mmioRead(0x6445),
			mmioRead(Seg2 + 0x17a));
		return;
	}
	if (!bits || bits > 16)
		bits = 16;
	uint32_t period = per & ((1u << bits) - 1);
	uint32_t active = ((uint64_t)period * level >> 16) << (16 - bits);
	if (active > 0xffff)
		active = 0xffff;
	mmioWrite(BlPwmLock, mmioRead(BlPwmLock) | 1);
	mmioWrite(BlPwmCntl, (cntl & ~0xffffu) | active);
	mmioWrite(BlPwmLock, mmioRead(BlPwmLock) & ~1u);
	uint32_t n = 0;
	while ((mmioRead(BlPwmLock) & 0x100) && n++ < 1000)  // BL_PWM_GRP1_REG_UPDATE_PENDING
		IODelay(10);
	// Mirror to PWRSEQ1 (+0x6c) if programmed and enabled (some eDP panels follow PWRSEQ1 or dual PWM).
	constexpr uint32_t Pwrseq1Off = 0x6c;
	uint32_t per1 = mmioRead(BlPwmPeriod + Pwrseq1Off), cntl1 = mmioRead(BlPwmCntl + Pwrseq1Off);
	if (pwrseqProgrammed(per1, cntl1)) {
		uint32_t bits1 = per1 >> 16 & 0x1f;
		if (!bits1 || bits1 > 16)
			bits1 = 16;
		uint32_t period1 = per1 & ((1u << bits1) - 1);
		uint32_t active1 = ((uint64_t)period1 * level >> 16) << (16 - bits1);
		if (active1 > 0xffff)
			active1 = 0xffff;
		mmioWrite(BlPwmLock + Pwrseq1Off, mmioRead(BlPwmLock + Pwrseq1Off) | 1);
		mmioWrite(BlPwmCntl + Pwrseq1Off, (cntl1 & ~0xffffu) | active1);
		mmioWrite(BlPwmLock + Pwrseq1Off, mmioRead(BlPwmLock + Pwrseq1Off) & ~1u);
	}
	// Keep PANEL_BLON (PsCntl bit 0) enabled so dragging brightness to minimum never cuts backlight power.
	uint32_t psCntl = mmioRead(PsCntl);
	if (psCntl != 0 && (psCntl & 1u) == 0)
		mmioWrite(PsCntl, psCntl | 1u);
	gBlSaved = {mmioRead(BlPwmCntl), per, mmioRead(Seg2 + 0x2f18), mmioRead(Seg2 + 0x2f1d)};
	savePwrseq0();
	static uint32_t logged, lastLevel = ~0u;
	if (level != lastLevel && logged++ < 1000) {
		lastLevel = level;
		LOG("bl: level %x: BL_PWM_CNTL %x -> %x (period %x bits %u, pending polls %u, PsCntl %x)", level, cntl,
		    mmioRead(BlPwmCntl), period, bits, n, mmioRead(PsCntl));
	}
}

// True display/sleep backlight power-off (credit: Game-5040/gpumux-610m-macos, GPL-2.0):
// Zero BL_PWM_CNTL duty + clear PANEL_BLON (PsCntl bit 0) while keeping bit 4 (panel VDD) on
// so eDP link and instant wake stay intact. Opt-out: -rmbnobloff.
void setBacklightOff(const char *why) {
	if (gNoBlOff || !mmioAvailable())
		return;
	uint32_t per = mmioRead(BlPwmPeriod), cntl = mmioRead(BlPwmCntl), psBefore = mmioRead(PsCntl);
	if (pwrseqProgrammed(per, cntl)) {
		savePwrseq0();  // capture last ON state before zeroing duty/BLON
		mmioWrite(BlPwmLock, mmioRead(BlPwmLock) | 1);
		mmioWrite(BlPwmCntl, cntl & ~0xffffu);
		mmioWrite(BlPwmLock, mmioRead(BlPwmLock) & ~1u);
		uint32_t n = 0;
		while ((mmioRead(BlPwmLock) & 0x100) && n++ < 1000)
			IODelay(10);
		constexpr uint32_t Pwrseq1Off = 0x6c;
		uint32_t per1 = mmioRead(BlPwmPeriod + Pwrseq1Off), cntl1 = mmioRead(BlPwmCntl + Pwrseq1Off);
		if (pwrseqProgrammed(per1, cntl1)) {
			mmioWrite(BlPwmLock + Pwrseq1Off, mmioRead(BlPwmLock + Pwrseq1Off) | 1);
			mmioWrite(BlPwmCntl + Pwrseq1Off, cntl1 & ~0xffffu);
			mmioWrite(BlPwmLock + Pwrseq1Off, mmioRead(BlPwmLock + Pwrseq1Off) & ~1u);
		}
	}
	if (psBefore != 0 && (psBefore & 1u))
		mmioWrite(PsCntl, psBefore & ~1u);  // clear PANEL_BLON (bit 0) only; keep VDD (bit 4)
	bool wasOff = gBlOff;
	gBlOff = true;
	if (!wasOff || (psBefore & 1u) || (cntl & 0xffffu))
		LOG("bl: OFF (%s): BL_PWM_CNTL %x -> %x, PsCntl %x -> %x", why ? why : "?",
		    cntl, mmioRead(BlPwmCntl), psBefore, mmioRead(PsCntl));
}

static bool anyOtgOn() {
	bool on = false;
	for (uint32_t i = 0; i < 4; i++)
		on |= mmioRead(Seg2 + 0x1b41 + i * 0x80) & 1;  // OTGn_OTG_CONTROL.OTG_MASTER_EN
	return on;
}

// Linux sends DMUB_CMD__CLK_MGR NOTIFY_CLOCKS (type 0x49: dispclk, dppclk kHz) before every HDMI
// SET_PIXEL_CLOCK, in both its working and its hanging enable; Navi23 DAL never sends one. auto-1019-1557:
// with the PLL 21 power-down sent in the 0-stream commit before, DMUB still hung on the pixclk. So wait
// for the commit that carries the ext stream, then use its NULLed slots for CLK_MGR first and the PLL
// power-downs after, as close to the pixclk as we have slots. -rmbnoclkmgr: no CLK_MGR.
bool gNoClkMgr;
bool gClkMgrSent;

static void enableFwTrace();

// Put CLK_MGR or one saved PLL power-down into slot s (being NULLed). True if it did.
static bool sendLatePllPd(uint64_t ring, uint32_t s) {
	if (!gExtStream.pixKhz || !anyOtgOn())
		return false;
	enableFwTrace();  // before the PLL 21 power-down: does it run the PHY B reset path (trace d0/e2) like Linux?
	if (!gNoClkMgr && !gClkMgrSent) {
		gClkMgrSent = true;
		const uint32_t cmd[4] = {0x49, 600000, 100000, 0};  // header type 0x49 sub 0, dispclk, dppclk (Linux: 640000/100000)
		for (uint32_t k = 15; k >= 1; k--)
			vramWrite32(ring + s + k * 4, k < 4 ? cmd[k] : 0);
		vramWrite32(ring + s, cmd[0]);
		LOG("dmub-cmd: CLK_MGR notify clocks (dispclk %u dppclk %u) at [%x]", cmd[1], cmd[2], s);
		return true;
	}
	if (!gPllPdPend)
		return false;
	// Linux DP never sends a PLL power-down. On the USB-C links (2/3) the PLL 21/24 ones landed ~1 ms
	// after video on and the sink lost CR on its x1 lane every time (usbc run 10-27 16:50). HDMI only.
	if (!gUsbcPllPd && gExtLink >= 2) {
		static bool logged;
		if (!logged) {
			logged = true;
			LOG("usbc: late PLL power-downs %x not sent (DP on link %u, like Linux)", gPllPdPend, gExtLink);
		}
		return false;
	}
	uint32_t i = __builtin_ctz(gPllPdPend);
	gPllPdPend &= ~(1u << i);
	for (uint32_t k = 1; k < 16; k++)
		vramWrite32(ring + s + k * 4, (uint32_t)(gPllPdCmd[i][k / 2] >> (k % 2 * 32)));
	vramWrite32(ring + s, (uint32_t)gPllPdCmd[i][0]);  // header last
	LOG("dmub-cmd: late PHY PLL %u power-down at [%x] (%08llx %08llx); PHY B CNTL %x PHY_CNTL0 %x PHY_CNTL6 %x, PHY A CNTL %x",
		21 + i, s, gPllPdCmd[i][1] & 0xFFFFFFFF, gPllPdCmd[i][1] >> 32, PHYB_REGS);
	return true;
}


// DPCS/RDPCS PHY + DCIO UNIPHY macro registers (dpcs_4_2_0, seg2 0x2928-0x2d8e). On DCN3.1 the
// DMUB firmware owns them; Linux only reads them. Navi23 DAL writes RDPCSTX_CNTL = 0x400000 and
// DPCSTX_DEBUG_CONFIG during link-encoder init, which resets PHY A. Drop those (-rmbphywr: keep).
constexpr uint32_t PhyFirst = Seg2 + 0x2928, PhyLast = Seg2 + 0x2d8e;
bool gKeepPhyWrites;

// Navi23 DAL also READS dpcs_3_0_0 offsets that don't exist on DCN 3.1.2 (e.g. DPCSTX_DEBUG_CONFIG
// 0x292e); RDPCSTX0 dies on that read and its block then reads 0 / drops writes. Never touch them.
// UNIPHY1-4 (PHY B-E, seg2 0x2a00-0x2d8e) don't answer the CPU at all, even on bare-metal Linux while
// HDMI is lit: every read takes a 33 us bus timeout and returns 0. Our CPU reads there (DAL init,
// "now" of dropped writes, incl. UNIPHY1 RESERVED6 = PHY B's DEBUG_CONFIG hole) left PHY B dead for
// DMUB too: its PHY B steps ran 10-40x slower than Linux and SRAM_INIT_DONE never came
// (auto-1019-1647). Treat the whole block as a hole (-rmbphybcpu: old behaviour).
constexpr uint32_t PhyBFirst = Seg2 + 0x2a00;
bool gPhyBCpu;
bool isPhyHole(uint32_t hw) {
	if (hw < PhyFirst || hw > PhyLast)
		return false;
	if (hw >= PhyBFirst && !gPhyBCpu)
		return true;
	uint32_t i = hw - PhyFirst;
	return !(gPhyValid[i / 32] & (1u << (i % 32)));
}

uint32_t phyRead(uint32_t hw) { return isPhyHole(hw) ? 0xdeadu : mmioRead(hw); }

// HDMI SET_PIXEL_CLOCK (VBIOS sub 2, encoder_mode 3): Navi23 DAL (dce112_program_pix_clk) sends the
// deep-color-adjusted clock with deep_color_ratio 0 and no YUV420 misc bit; Linux dcn31_program_pix_clk
// sends the ratio and YUV420 flag too ("Make sure we send the correct color depth to DMUB for HDMI").
// DMUB hung for good on the first HDMI one (auto-1019-1231: 371.25 MHz, PLL 21, 4K60 4:2:0 10 bpc).
// Fill both in from the stream DAL committed for the non-eDP link (-rmbpixclk: leave as DAL sent it).
bool gKeepPixClk;

uint32_t hdmiClk100Hz(const StreamInfo &st) {
	uint64_t c = (uint64_t)st.pixKhz * 10;
	if (st.enc == 4)  // PIXEL_ENCODING_YCBCR420
		c /= 2;
	switch (st.depth) {  // COLOR_DEPTH_101010 / 121212 / 161616
	case 3: return (uint32_t)(c * 5 / 4);
	case 4: return (uint32_t)(c * 6 / 4);
	case 6: return (uint32_t)(c * 2);
	default: return (uint32_t)c;
	}
}

// DMUB also hangs on an HDMI SET_PIXEL_CLOCK when the target OTG's clock isn't running. Bare-metal Linux
// (2026-10-19): first HDMI enable on OTG0 still clocked from the GOP's eDP DP DTO worked (OTG_CLOCK_ON
// set, DMUB done in 20 ms); a re-enable right after KWin stopped OTG0's clock hung DMUB the same way
// as ours (OTG1 never clocked, OTG1_PIXEL_RATE_CNTL 0). So start the OTG on its DP DTO first and let
// the firmware switch it to the PHY PLL (-rmbotgclk: don't).
bool gNoOtgClk;

void startOtgClock(uint32_t crtc, uint32_t clk100Hz) {
	constexpr uint32_t Seg1 = 0xC0;
	if (gNoOtgClk || crtc > 3)
		return;
	uint32_t otgClk = Seg2 + 0x1b86 + crtc * 0x80, odmClk = Seg2 + 0x1acf + crtc * 0x10;
	uint32_t rate = Seg1 + 0x80 + crtc * 4;  // OTGn_PIXEL_RATE_CNTL, DP_DTOn_PHASE +1, _MODULO +2
	uint32_t before = mmioRead(otgClk), rateBefore = mmioRead(rate);
	// auto-1019-1415: OTG1 clock "on" (103) but PIXEL_RATE_CNTL 8000c000 = no DP/DTB DTO, i.e. fed by the
	// unstarted PHY PLL B, and DMUB still hung. Only a DTO-fed OTG clock counts as running.
	if ((before & (1u << 8)) && (rateBefore & 0x18)) {  // OTG_CLOCK_ON, DP_DTO/DTBCLK_DTO_ENABLE
		LOG("dmub-cmd: OTG%u clock already on (%x), PIXEL_RATE_CNTL %x", crtc, before, rateBefore);
		return;
	}
	uint32_t i = 0;
	if (before & 1) {  // gate the dead-sourced clock off before switching the source
		mmioWrite(otgClk, before & ~1u);
		while ((mmioRead(otgClk) & (1u << 8)) && i++ < 1000)
			IODelay(10);
	}
	uint32_t hz = clk100Hz * 100 < 600000000u ? clk100Hz * 100 : 600000000u;  // dprefclk 600 MHz
	mmioWrite(rate + 1, hz);
	mmioWrite(rate + 2, 600000000u);
	mmioWrite(rate, mmioRead(rate) | 0x10);  // DP_DTOn_ENABLE
	uint32_t j = 0;
	while (!(mmioRead(rate) & 0x80) && j++ < 1000)  // DPDTOn_ENABLE_STATUS
		IODelay(10);
	mmioWrite(odmClk, mmioRead(odmClk) | 3);  // OPTC_INPUT_CLK_GATE_DIS | _EN
	mmioWrite(otgClk, mmioRead(otgClk) | 3);  // OTG_CLOCK_EN | _GATE_DIS
	uint32_t k = 0;
	while (!(mmioRead(otgClk) & (1u << 8)) && k++ < 1000)
		IODelay(10);
	LOG("dmub-cmd: OTG%u clock started on DP DTO %u Hz: OTG_CLOCK_CONTROL %x -> %x, ODM %x, PIXEL_RATE_CNTL %x -> %x (polls off %u dto %u on %u)",
		crtc, hz, before, mmioRead(otgClk), mmioRead(odmClk), rateBefore, mmioRead(rate), i, j, k);
}

// DMUB firmware trace buffer (CW5, read by checkDmubStall): turn every trace class on before the first
// HDMI pixclk so the stall dump shows what the firmware did last. GPINT = DMCUB_GPINT_DATAIN1
// (status 1 << 28 | code << 16 | param), acked when the status bits clear. -rmbnofwtrace: don't.
bool gNoFwTrace;
constexpr uint32_t DmcubGpintDatain1 = Seg2 + 0x1f8;

static bool dmubGpint(uint32_t code, uint32_t param) {
	uint32_t v = code << 16 | param;
	mmioWrite(DmcubGpintDatain1, 1u << 28 | v);
	for (uint32_t i = 0; i < 1000; i++) {
		if (mmioRead(DmcubGpintDatain1) == v)
			return true;
		IODelay(10);
	}
	return false;
}

// yellow_carp fw 0x400004c keeps one 0x3c-byte state record per PHY at CW6 + 0x2130 (fw pointer 0x60008024 ->
// 0x66000300, + 0x1e30). The SET_PIXEL_CLOCK handler skips the RDPCS SRAM_INIT_DONE wait (0x6000d244, spins
// forever on timeout) when bit 16 of the dword at +8 is set; dump them all to compare with Linux fw_state.
static void dumpFwPhyState(const char *why) {
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t cw6 = ((uint64_t)mmioRead(Seg2 + 0x1c2) << 32 | mmioRead(Seg2 + 0x1c1)) - fbBase;
	LOG("fwstate: %s: CW6 off %llx base %x", why, cw6, mmioRead(Seg2 + 0x1ab));
	for (uint32_t phy = 0; phy < 5; phy++) {
		uint64_t r = cw6 + 0x2130 + phy * 0x3c;
		uint32_t w[15];
		for (uint32_t i = 0; i < 15; i++)
			w[i] = vramRead64(r + i * 4) & 0xFFFFFFFF;
		LOG("fwstate:   phy%u %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x %08x", phy, w[0],
			w[1], w[2], w[3], w[4], w[5], w[6], w[7], w[8], w[9], w[10], w[11], w[12], w[13], w[14]);
	}
}

static uint32_t gFwTraceStartW = ~0u;  // OUTBOX0 WPTR when the mask went on (stall dump starts there)

static void enableFwTrace() {
	static bool done;
	if (done || gNoFwTrace)
		return;
	done = true;
	dumpFwPhyState("before late slots / first HDMI pixclk");
	gFwTraceStartW = mmioRead(Seg2 + 0x1da);
	bool a = dmubGpint(102, 0xFFFF), b = dmubGpint(103, 0xFFFF), c = dmubGpint(101, 0);  // MASK_WORD0/1, UPDATE
	LOG("dmub-cmd: fw trace mask all on: acks %d %d %d, SCRATCH7 %x, OUTBOX0 WPTR %x", a, b, c, mmioRead(Seg2 + 0x1ea),
		mmioRead(Seg2 + 0x1da));
}

// Navi23 DAL's clock requests never reach the Rembrandt PMFW, so dispclk/dppclk stay at the boot vote
// (600 MHz, DPPCLK DTOs 1:1). 4K120 4:2:0 (1188 MHz pixel rate) starved the pipe = green flashes on the LG
// (auto-1020-1138). Vote the ext stream's pixel rate + 1% (PMFW max 1200 MHz), never below 600
// (-rmbnodispclk: keep 600).
bool gNoDispClk;

static void voteDispClk(uint32_t pixKhz) {
	static uint32_t cur = 600;
	uint32_t mhz = (uint32_t)(((uint64_t)pixKhz * 101 + 99999) / 100000);
	mhz = mhz < 600 ? 600 : mhz > 1200 ? 1200 : mhz;
	if (gNoDispClk || mhz == cur)
		return;
	uint32_t r1 = vbiosSmcSend(0x4, mhz), g1 = vbiosSmcLastArg();  // SetDispclkFreq
	uint32_t r2 = vbiosSmcSend(0x6, mhz), g2 = vbiosSmcLastArg();  // SetDppclkFreq
	LOG("dmub-cmd: ext stream %u kHz: dispclk %u -> %u MHz (resp %x granted %u), dppclk (resp %x granted %u)", pixKhz,
		cur, mhz, r1, g1, r2, g2);
	cur = mhz;
}

void fixHdmiPixClk(uint64_t ring, uint32_t s, uint32_t clk) {
	uint32_t w2 = vramRead64(ring + s + 8) & 0xFFFFFFFF, w3 = vramRead64(ring + s + 8) >> 32;
	if (((w2 >> 16) & 0xFF) != 3)  // ATOM_ENCODER_MODE_HDMI
		return;
	enableFwTrace();
	startOtgClock(w3 & 0xFF, clk);
	auto &st = gExtStream;
	if (!st.pixKhz || hdmiClk100Hz(st) != clk) {
		LOG("dmub-cmd: HDMI pixclk %u at [%x] matches no ext stream (last %u kHz enc %u depth %u), left alone", clk, s,
			st.pixKhz, st.enc, st.depth);
		return;
	}
	voteDispClk(st.pixKhz);
	uint32_t ratio = st.depth == 3 ? 1 : st.depth == 4 ? 2 : st.depth == 6 ? 3 : 0;
	uint32_t n2 = w2 | (st.enc == 4 ? 0x04u << 24 : 0), n3 = (w3 & ~0xFF00u) | ratio << 8;
	if (gKeepPixClk) {
		LOG("dmub-cmd: HDMI pixclk %u at [%x] enc %u depth %u (kept: %08x %08x)", clk, s, st.enc, st.depth, w2, w3);
		return;
	}
	vramWrite32(ring + s + 8, n2);
	vramWrite32(ring + s + 12, n3);
	LOG("dmub-cmd: HDMI pixclk %u at [%x] enc %u depth %u: %08x %08x -> %08x %08x", clk, s, st.enc, st.depth, w2, w3, n2, n3);
	LOG("dmub-cmd:   before: PHY B CNTL %x PHY_CNTL0 %x PHY_CNTL6 %x, PHY A CNTL %x", PHYB_REGS);
	if (gPllPdPend)
		LOG("dmub-cmd:   late PLL power-downs never sent (mask %x)", gPllPdPend);
}

// Returns the number of non-NULL commands in DAL's batch [old, newWptr).
uint32_t dropPowerGating(uint32_t old, uint32_t newWptr) {
	if (gKeepPwrGate && gKeepEdpOff && gKeepPllPd && gKeepPixClk && gKeepFams && gKeepAbm)
		return (newWptr - old) % 0x2000 / 64;
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t ring = ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
	// Who kills PWRSEQ0 (see revivePwrseq0)? Check it before every DAL batch and name the previous one.
	static uint64_t prevCmds[8];
	static uint32_t prevN, prevOld, prevNew, deaths;
	static bool wasAlive;
	bool alive = cpuOwnsPwm();
	if (wasAlive && !alive && deaths++ < 20) {
		LOG("bl: PWRSEQ0 died before DAL batch [%x, %x); previous batch [%x, %x) had %u cmds:", old, newWptr, prevOld,
			prevNew, prevN);
		for (uint32_t i = 0; i < prevN && i < 8; i++)
			LOG("bl:   cmd %u: %016llx", i, prevCmds[i]);
	}
	if (alive)
		savePwrseq0();
	wasAlive = alive;
	prevOld = old;
	prevNew = newWptr;
	prevN = 0;
	uint32_t real = 0;
	for (uint32_t s = old; s != newWptr; s = (s + 64) % 0x2000) {
		uint32_t hdr = vramRead64(ring + s) & 0xFFFFFFFF;
		uint64_t q = vramRead64(ring + s);
		if (prevN < 8)
			prevCmds[prevN] = q;
		prevN++;
		bool edpOff = !gKeepEdpOff && (((hdr & 0xFFFF) == 0x0f80 && ((q >> 32) & 0xFF) == 0x0d) ||
									   ((hdr & 0xFFFF) == 0x0180 && ((q >> 40) & 0xFF) == 0x0d));
		bool edpOn = ((hdr & 0xFFFF) == 0x0f80 && ((q >> 32) & 0xFF) == 0x0c) ||
					 ((hdr & 0xFFFF) == 0x0180 && ((q >> 40) & 0xFF) == 0x0c);
		if (edpOn && !gKeepEdpOn && !gKeepEdpOff) {
			if (gEdpPowered) {
				vramWrite32(ring + s, hdr & ~0xFFFFu);
				static uint32_t loggedOn;
				if (loggedOn++ < 20)
					LOG("dmub-cmd: dropped eDP POWER_ON (sub %x) at [%x] payload %08llx, panel kept powered", (hdr >> 8) & 0xFF, s,
						q >> 32);
				if (sendLatePllPd(ring, s))
					real++;
				continue;
			}
			uint32_t k = (hdr & 0xFFFF) == 0x0f80 ? 0 : 1;
			for (uint32_t i = 0; i < 8; i++)
				gEdpOnCmd[k][i] = vramRead64(ring + s + i * 8);
			gEdpOnSaved |= 1u << k;
			if ((hdr & 0xFFFF) == 0x0180)  // the LVTMA one (sub 0xf) comes first; both make up one power-up
				gEdpPowered = true;
			gEdpOffDone = false;
			gPanelOffOk = false;
		}
		if (!gKeepFams && (hdr & 0xFF) == 0x4c) {
			vramWrite32(ring + s, hdr & ~0xFFFFu);
			static uint32_t loggedFams;
			if (loggedFams++ < 20)
				LOG("dmub-cmd: dropped type 4c (FAMS) at [%x] payload %08llx %08llx", s, q >> 32, vramRead64(ring + s + 8));
			if (sendLatePllPd(ring, s))
				real++;
			continue;
		}
		if ((hdr & 0xFF) == 0x42) {
			static uint32_t loggedAbm;
			if (loggedAbm++ < 40)
				LOG("bl: DMUB ABM sub %x at [%x] payload %08llx %08llx%s", (hdr >> 8) & 0xFF, s, q >> 32, vramRead64(ring + s + 8),
					gKeepAbm ? " (passed)" : "");
			// No revive here: this runs inside DAL's display power-down/up sequence (auto-1022-1243 #10).
			bool fwPwm = !gNoFwBl && !cpuOwnsPwm();
			if (fwPwm && ((hdr & 0xFFFF) == 0x0242 || (hdr & 0xFFFF) == 0x0142)) {
				static uint32_t loggedFw;
				if (loggedFw++ < 10)
					LOG("bl: passed ABM sub %x at [%x] (firmware owns the PWM)", (hdr >> 8) & 0xFF, s);
			} else if (!gKeepAbm && (hdr & 0xFFFF) == 0x0242) {
				vramWrite32(ring + s, hdr & ~0xFFFFu);
				uint32_t abmLvl = vramRead64(ring + s + 8) & 0xFFFFFFFF;
				if (!gNoBlOff && (abmLvl == 0 || gInSleepDown))
					setBacklightOff("abm=0");
				else
					setBacklight(abmLvl);
				if (sendLatePllPd(ring, s))
					real++;
				continue;
			}
			// ABM SET_PIPE (sub 1) hands the panel to the firmware: from then on the whole PWRSEQ0 block
			// reads 0 and setBacklight can't work (auto-1021-1540: OK at +100 s, SET_PIPE at +101 s;
			// auto-1021-1621: the 0xff disable alone passed and still 0 ever after). Drop every option.
			uint32_t pipeOpt = (q >> 48) & 0xFF;
			if (!fwPwm && !gKeepAbm && (hdr & 0xFFFF) == 0x0142) {
				vramWrite32(ring + s, hdr & ~0xFFFFu);
				static uint32_t loggedPipe;
				if (loggedPipe++ < 10)
					LOG("bl: dropped ABM SET_PIPE option %x at [%x], PWM stays with the CPU", pipeOpt, s);
				if (sendLatePllPd(ring, s))
					real++;
				continue;
			}
		}
		if ((hdr & 0xFFFF) == 0x0280 && (q >> 32) != 0)
			fixHdmiPixClk(ring, s, q >> 32);
		if (!gKeepPllPd && (hdr & 0xFFFF) == 0x0280 && (q >> 32) == 0) {
			uint32_t pll = vramRead64(ring + s + 8) & 0xFF;
			// Waking DMCUB with every OTG off kills PHY A (see the hold below), so only while one runs.
			bool otgOn = anyOtgOn();
			// PLL 22/23 = COMBOPHY_PLL2/3 = PHY C/D, which this B0 part muxes to F/G = the USB-C ports. The
			// late replay of the PLL 22 power-down landed 23 ms after the USB-C stream went on and the sink
			// lost CR on lane 0 at once (usbc run 10-27 16:40). Drop them for good. -rmbusbcpllpd: old way (also
			// replays the others on USB-C, see sendLatePllPd).
			bool usbcPll = !gUsbcPllPd && (pll == 22 || pll == 23);
			if (pll == 20 || usbcPll || !otgOn || (gDropAllPllPd && pll >= 20 && pll <= 25)) {
				if (!gNoPllPdLate && !gDropAllPllPd && !usbcPll && pll > 20 && pll <= 25) {
					for (uint32_t k = 0; k < 8; k++)
						gPllPdCmd[pll - 21][k] = vramRead64(ring + s + k * 8);
					gPllPdPend |= 1u << (pll - 21);
				}
				vramWrite32(ring + s, hdr & ~0xFFFFu);
				static uint32_t loggedPll;
				if (loggedPll++ < 20)
					LOG("dmub-cmd: dropped PHY PLL %u power-down at [%x]%s", pll, s, otgOn ? "" : " (no OTG on)");
				continue;
			}
			if (pll > 20 && pll <= 25) {
				static uint32_t loggedPass;
				if (loggedPass++ < 20)
					LOG("dmub-cmd: passed PHY PLL %u power-down at [%x] (%08llx %08llx); PHY B CNTL %x PHY_CNTL0 %x PHY_CNTL6 %x, PHY A CNTL %x",
						pll, s, vramRead64(ring + s + 8) & 0xFFFFFFFF, vramRead64(ring + s + 8) >> 32, PHYB_REGS);
			}
		}
		if (edpOff && gPanelOffOk) {
			gEdpPowered = false;
			gEdpOffDone = true;
			LOG("dmub-cmd: passed eDP POWER_OFF (sub %x) at [%x] payload %08llx (shutdown/sleep)", (hdr >> 8) & 0xFF, s, q >> 32);
			real++;
			continue;
		}
		if (edpOff) {
			uint32_t k = (hdr & 0xFFFF) == 0x0f80 ? 0 : 1;
			for (uint32_t i = 0; i < 8; i++)
				gEdpOffCmd[k][i] = vramRead64(ring + s + i * 8);
			gEdpOffSaved |= 1u << k;
			vramWrite32(ring + s, hdr & ~0xFFFFu);
			static uint32_t loggedOff;
			if (loggedOff++ < 20)
				LOG("dmub-cmd: dropped eDP POWER_OFF (sub %x) at [%x] payload %08llx", (hdr >> 8) & 0xFF, s, q >> 32);
			continue;
		}
		if ((hdr & 0xFFFF) == 0x0180 && gDcnCold) {
			gDcnCold = false;
			LOG("dmub-cmd: first transmitter cmd after power loss at [%x], PG filter back on", s);
		}
		if (!gKeepPwrGate && (hdr & 0xFFFF) == 0x0380 && gDcnCold) {
			LOG("dmub-cmd: passed ENABLE_DISP_POWER_GATING at [%x] payload %08llx (cold DCN)", s, q >> 32);
		} else if (!gKeepPwrGate && (hdr & 0xFFFF) == 0x0380) {
			vramWrite32(ring + s, hdr & ~0xFFFFu);
			static uint32_t logged;
			if (logged++ < 20)
				LOG("dmub-cmd: dropped ENABLE_DISP_POWER_GATING at [%x] payload %08llx", s, vramRead64(ring + s) >> 32);
			continue;
		}
		if (hdr & 0xFF)
			real++;
	}
	return real;
}

// The PHY still dies while the firmware is processing one of the NULLed PLL power-downs in
// commit_streams (odmsrc2 at [940], raw1/dcc1 at [980]): with every OTG off, waking DMCUB at all
// lets it power PHY A down. So don't ring the doorbell for NULL-only batches: keep the hardware
// WPTR where it is, remember DAL's, and report DAL's WPTR as RPTR once the firmware has caught up.
// The held NULLs go out with the next real command. -rmbnohold: always submit.
bool gNoHold;
uint32_t gDalWptr = ~0u;

bool inboxHeld() { return gDalWptr != ~0u && gDalWptr != mmioRead(DmcubInbox1Wptr); }

// Our own DMUB commands (dmubInject). DAL's dmub_srv keeps its WPTR in software, so it can't learn
// about them: held (hardware WPTR behind DAL's, the slots between are all NULL) → the cmd takes the
// first held slot; else it goes at the hardware WPTR and the hardware runs gAhead slots ahead of
// DAL. DAL's next batch then starts on top of those consumed slots: realignInbox moves its real cmds
// up behind them (wrapRead keeps reporting DAL's own WPTR). gInboxLock serializes with DAL's WPTR
// writes; DMCUB reload resets the state (inboxReset).
IOLock *gInboxLock;
uint32_t gAhead;
uint64_t gRealign[128][8];

uint64_t inboxRing() {
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	return ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
}

bool gStallDumped;
uint32_t gStallLastRp = ~0u;

void inboxResetState() {
	gAhead = 0;
	gPanelCntlInit = false;
	gDalWptr = ~0u;
	gStallDumped = false;
	gStallLastRp = ~0u;
}

bool dmubInject(const uint32_t *cmd, uint32_t *reply) {
	if (!gInboxLock || !mmioAvailable())
		return false;
	IOLockLock(gInboxLock);
	uint64_t ring = inboxRing();
	uint32_t w = mmioRead(DmcubInbox1Wptr), nw = (w + 64) % 0x2000;
	bool held = !gAhead && inboxHeld();
	for (uint32_t i = 0; i < 16; i++)
		vramWrite32(ring + w + i * 4, cmd[i]);
	if (!held) {
		if (gDalWptr == ~0u)
			gDalWptr = w;
		gAhead++;
	}
	mmioWrite(DmcubInbox1Wptr, nw);
	uint32_t ms = 0;
	while (mmioRead(DmcubInbox1Rptr) != nw && ms < 100) {
		IODelay(1000);
		ms++;
	}
	bool ok = mmioRead(DmcubInbox1Rptr) == nw;
	if (reply)
		for (uint32_t i = 0; i < 16; i += 2) {
			uint64_t q = vramRead64(ring + w + i * 4);
			reply[i] = q & 0xFFFFFFFF;
			reply[i + 1] = q >> 32;
		}
	static uint32_t logged;
	if (logged++ < 20 || !ok)
		LOG("dmub-inject: type %x sub %x at [%x]%s, rptr %x after %u ms, ahead %u", cmd[0] & 0xFF, (cmd[0] >> 8) & 0xFF, w,
			held ? " (held slot)" : "", mmioRead(DmcubInbox1Rptr), ms, gAhead);
	IOLockUnlock(gInboxLock);
	return ok;
}

// Panel PWM owned by the fw (see gBlSaved): PANEL_CNTL HW_INIT with the saved PERIOD/REF_DIVs and a
// BL_PWM_CNTL duty computed for this level, on every set (the fw writes the regs it is given). auto-1022-1140:
// one HW_INIT with the saved (display-sleep dimmed, 2%) duty + ABM SET_BACKLIGHT 0x75ae left the panel at 2%
// = SET_BACKLIGHT does nothing without ABM INIT_CONFIG (Linux sends one, Navi DAL doesn't).
// -rmbfwabmset: also send ABM SET_BACKLIGHT (Linux dmub_abm_set_backlight: ramp 0, level u16.16, version 1,
// panel mask 1).
bool gFwAbmSet;
void dmubBacklight(uint32_t level) {
	uint32_t c[16] = {}, rep[16];
	uint32_t bits = gBlSaved.period >> 16 & 0x1f;
	if (!bits || bits > 16)
		bits = 16;
	uint32_t period = gBlSaved.period & ((1u << bits) - 1);
	uint32_t active = ((uint64_t)period * level >> 16) << (16 - bits);
	if (active > 0xffff)
		active = 0xffff;
	uint32_t cntl = (gBlSaved.cntl & ~0xffffu) | active | 0x80000000;
	c[0] = 0x2000004a;  // DMUB_CMD__PANEL_CNTL, HW_INIT, 32 payload bytes
	c[3] = cntl;
	c[4] = gBlSaved.period;
	c[5] = gBlSaved.refDiv1;
	c[6] = 3;  // is_backlight_on | is_powered_on
	c[7] = gBlSaved.refDiv2;
	bool ok = dmubInject(c, rep);
	if (ok)
		gBlSaved.cntl = cntl;
	static uint32_t logged, lastLevel = ~0u;
	bool diff = level != lastLevel;
	if (diff)
		lastLevel = level;
	if ((diff && logged++ < 1000) || !ok || !gPanelCntlInit)
		LOG("bl: level %x via panel-cntl HW_INIT %s: sent cntl %x period %x ref_div1 %x ref_div2 %x; reply cur %x cntl %x period %x "
			"ref_div1 %x flags %x",
			level, ok ? "ok" : "FAILED", c[3], c[4], c[5], c[7], rep[2], rep[3], rep[4], rep[5], rep[6] & 0xFF);
	gPanelCntlInit = true;
	if (!gFwAbmSet)
		return;
	for (uint32_t &x : c)
		x = 0;
	c[0] = 0x20000242;  // DMUB_CMD__ABM, SET_BACKLIGHT
	c[2] = level;
	c[3] = 0x101;
	ok = dmubInject(c, nullptr);
	if ((diff && logged < 1000) || !ok)
		LOG("bl: level %x via DMUB ABM SET_BACKLIGHT%s", level, ok ? "" : " FAILED");
}

// DAL wrote WPTR = v for its batch [gDalWptr, v) (already filtered in place), while the hardware is
// gAhead slots further. Copy the batch's real cmds to the hardware WPTR; pad with NULLs up to v if
// that ends behind it. Returns the hardware WPTR to write, or ~0u for "nothing to submit".
uint32_t realignInbox(uint32_t v) {
	uint64_t ring = inboxRing();
	uint32_t p = mmioRead(DmcubInbox1Wptr), n = 0, ahead0 = gAhead;
	for (uint32_t s = gDalWptr; s != v && n < 128; s = (s + 64) % 0x2000) {
		if (!(vramRead64(ring + s) & 0xFF))
			continue;
		for (uint32_t k = 0; k < 8; k++)
			gRealign[n][k] = vramRead64(ring + s + k * 8);
		n++;
	}
	uint32_t q = p;
	for (uint32_t i = 0; i < n; i++, q = (q + 64) % 0x2000)
		for (uint32_t k = 0; k < 16; k++)
			vramWrite32(ring + q + k * 4, (gRealign[i][k / 2] >> (k % 2 * 32)) & 0xFFFFFFFF);
	uint32_t ahead = (q - v + 0x2000) % 0x2000;
	if (ahead < 0x1000) {  // still at or past DAL's WPTR
		gAhead = ahead / 64;
	} else if (!n) {  // behind: only NULLs, which [q, v) already are → plain held state
		gAhead = 0;
	} else {
		for (; q != v; q = (q + 64) % 0x2000)
			for (uint32_t k = 0; k < 16; k++)
				vramWrite32(ring + q + k * 4, 0);
		gAhead = 0;
	}
	static uint32_t logged;
	if (logged++ < 20)
		LOG("dmub-inject: realigned DAL batch [%x, %x) (%u real) to hw [%x, %x), ahead %u -> %u", gDalWptr, v, n, p, q, ahead0,
			gAhead);
	return n ? q : ~0u;
}

// After the first DMUB transmitter ENABLE (VBIOS type 0x80 sub 1, action byte 1), log the next DAL
// register writes: shows how Navi23 DAL programs DIG/DP/DCCG around link training.
uint32_t gWriteLogLeft;

void logInboxWrite(uint32_t newWptr) {
	static uint32_t lines;
	static bool armed;
	uint32_t old = mmioRead(DmcubInbox1Wptr);
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t ring = ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
	if (lines >= 400)
		return;
	LOG("dmub-cmd: wptr %x -> %x (rptr %x) CNTL %x CNTL2 %x SCRATCH0 %x", old, newWptr, mmioRead(DmcubInbox1Rptr),
		mmioRead(DmcubCntl), mmioRead(DmcubCntl2), mmioRead(DmcubScratch0));
	lines++;
	for (uint32_t s = old; s != newWptr && lines < 400; s = (s + 64) % 0x2000, lines++) {
		uint64_t a = vramRead64(ring + s), b = vramRead64(ring + s + 8);
		if (!armed && mmioRead(DmcubCntl2) == 0 && (a & 0xFFFF) == 0x0180 && ((a >> 40) & 0xFF) == 1) {
			armed = true;
			gWriteLogLeft = 800;
			LOG("wlog: transmitter ENABLE at [%x], logging next %u DAL writes", s, gWriteLogLeft);
		}
		LOG("dmub-cmd:   [%x] type %llx sub %llx payload %08llx %08llx %08llx", s, a & 0xFF, (a >> 8) & 0xFF, a >> 32,
			b & 0xFFFFFFFF, b >> 32);
	}
}


// USB-C (DP-alt) link training diag: every DMUB VBIOS command (type 0x80) except eDP (phy 0)
// transmitter control, decoded like Linux logs/linux-usbc-dmub.txt (sub 1 = DIG transmitter
// control v1.7: phyid, action (1 ENABLE, 0xb SET_VOLTAGE_AND_PREEMPASIS), laneset, lanenum,
// symclk 10 kHz, hpdsel/digfe/connobj). Linux on the same port needs VS1 to get clock recovery.
// Always on (300 lines); -rmbnousbclog off (gUsbcLog, defined with usbcTraceWrite above).

void retimerTxEnable(uint32_t newWptr);

void logTxDiag(uint32_t newWptr) {
	static uint32_t lines;
	if (!gUsbcLog || lines >= 300)
		return;
	uint32_t old = mmioRead(DmcubInbox1Wptr);
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t ring = ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
	for (uint32_t s = old; s != newWptr && lines < 300; s = (s + 64) % 0x2000) {
		uint64_t a = vramRead64(ring + s), b = vramRead64(ring + s + 8), c = vramRead64(ring + s + 16);
		if ((a & 0xFF) != 0x80)
			continue;
		uint32_t c1 = a >> 32;
		if (((a >> 8) & 0xFF) == 1) {
			if ((c1 & 0xFF) == 0)
				continue;
			lines++;
			LOG("usbc: [%x] TX phy %u action %x laneset %02x lanes %u symclk %llu0 kHz c3 %08llx c4 %08llx", s, c1 & 0xFF,
				(c1 >> 8) & 0xFF, (c1 >> 16) & 0xFF, c1 >> 24, b & 0xFFFFFFFF, b >> 32, c & 0xFFFFFFFF);
		} else {
			lines++;
			LOG("usbc: [%x] vbios sub %llx payload %08x %08llx %08llx %08llx", s, (a >> 8) & 0xFF, c1, b & 0xFFFFFFFF,
				b >> 32, c & 0xFFFFFFFF);
		}
	}
}

// DAL waits for DMUB idle after each command, so a new submission while RPTR still trails the
// hardware WPTR means the firmware is stuck on an earlier one. Once per boot: dump the last DAL
// register accesses and the PHY A/B, DCCG, DIG1 and DMCUB state, to see what it is waiting for.
void checkDmubStall() {
	static uint64_t sinceUs;
	uint32_t cntl = mmioRead(DmcubCntl), cntl2 = mmioRead(DmcubCntl2);
	if (!(cntl & (1u << 16)) || (cntl & (1u << 17)) || (cntl2 & 1)) {
		gStallLastRp = ~0u;
		return;
	}
	uint32_t rp = mmioRead(DmcubInbox1Rptr), wp = mmioRead(DmcubInbox1Wptr);
	if (rp == wp) {
		gStallLastRp = ~0u;
		return;
	}
	if (gStallDumped)
		return;
	if (rp != gStallLastRp) {  // only a RPTR that hasn't moved for 200 ms counts (NO_WAIT cmds can trail)
		gStallLastRp = rp;
		sinceUs = nowUs();
		return;
	}
	if (nowUs() - sinceUs < 200000)
		return;
	gStallDumped = true;
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t ring = ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
	uint64_t a = vramRead64(ring + rp), b = vramRead64(ring + rp + 8);
	LOG("stall: DMUB stuck at [%x] (wptr %x) type %llx sub %llx payload %08llx %08llx %08llx", rp, wp, a & 0xFF, (a >> 8) & 0xFF,
		a >> 32, b & 0xFFFFFFFF, b >> 32);
	traceDump("DMUB stalled");
	constexpr uint32_t Seg1 = 0xC0;
	static const struct {
		const char *name;
		uint32_t reg;
	} regs[] = {
		{"DMCUB_CNTL", Seg2 + 0x1f6}, {"DMCUB_SCRATCH1", Seg2 + 0x1e4}, {"DMCUB_SCRATCH4", Seg2 + 0x1e7},
		{"DMCUB_TIMER_CURRENT", Seg2 + 0x1fd}, {"DMCUB_INST_FETCH_FAULT_ADDR", Seg2 + 0x1cc},
		{"DMCUB_DATA_WRITE_FAULT_ADDR", Seg2 + 0x1cd}, {"PHYASYMCLK_CLOCK_CNTL", Seg2 + 0x52},
		{"PHYBSYMCLK_CLOCK_CNTL", Seg2 + 0x53}, {"DCCG_GATE_DISABLE_CNTL", Seg1 + 0x74}, {"DCCG_GATE_DISABLE_CNTL2", Seg1 + 0x7c},
		{"OTG1_PIXEL_RATE_CNTL", Seg1 + 0x84}, {"SYMCLKB_CLOCK_ENABLE", Seg1 + 0xa1}, {"DIO_LINKB_CNTL", Seg2 + 0x1f05},
		{"DIG1_DIG_FE_CNTL", Seg2 + 0x218b}, {"DIG1_HDMI_CONTROL", Seg2 + 0x2193}, {"DIG1_DIG_BE_CNTL", Seg2 + 0x21b0},
		{"DOMAIN0_PG_STATUS", Seg2 + 0x81}, {"DOMAIN1_PG_STATUS", Seg2 + 0x83}, {"DOMAIN2_PG_STATUS", Seg2 + 0x85},
		{"DOMAIN3_PG_STATUS", Seg2 + 0x87},
	};
	for (auto &e : regs)
		LOG("stall:   %s (%x) = %x", e.name, e.reg, mmioRead(e.reg));
	for (uint32_t i = 0; i < 16; i += 4)
		LOG("stall:   SCRATCH%u-%u = %x %x %x %x", i, i + 3, mmioRead(Seg2 + 0x1e3 + i), mmioRead(Seg2 + 0x1e4 + i),
			mmioRead(Seg2 + 0x1e5 + i), mmioRead(Seg2 + 0x1e6 + i));
	// Trace buffer: CW5 = 16-byte header (entry_count) + ring of {code, tick, param0, param1}; OUTBOX0 = that ring.
	uint64_t tb = ((uint64_t)mmioRead(Seg2 + 0x1c0) << 32 | mmioRead(Seg2 + 0x1bf)) - fbBase;
	uint32_t cw5Size = (mmioRead(Seg2 + 0x1b2) & 0x1FFFFFFF) - mmioRead(Seg2 + 0x1aa), obSize = mmioRead(Seg2 + 0x1d9),
			 obW = mmioRead(Seg2 + 0x1da), count = vramRead64(tb) & 0xFFFFFFFF;
	LOG("stall:   CW5 off %llx size %x (TOP raw %x) OUTBOX0 base %x size %x wptr %x rptr %x, header %llx %llx", tb,
		cw5Size, mmioRead(Seg2 + 0x1b2), mmioRead(Seg2 + 0x1d8), obSize, obW, mmioRead(Seg2 + 0x1db), vramRead64(tb),
		vramRead64(tb + 8));
	uint32_t maxEnt = obSize >= 16 && obSize < 0x1000000 ? obSize / 16 : 0;
	if (maxEnt) {
		uint32_t last = obW / 16;  // next entry to be written
		uint32_t n = gFwTraceStartW == ~0u ? 48 : (obW + obSize - gFwTraceStartW) % obSize / 16;
		if (n > 256 || n == 0)
			n = n ? 256 : 48;
		for (uint32_t k = n; k >= 1; k--) {
			uint32_t idx = (last + maxEnt - k) % maxEnt;
			uint64_t lo = vramRead64(tb + 16 + idx * 16), hi = vramRead64(tb + 16 + idx * 16 + 8);
			if (lo || hi)
				LOG("stall:   trace[%u] code %08llx tick %08llx p0 %08llx p1 %08llx", idx, lo & 0xFFFFFFFF, lo >> 32,
					hi & 0xFFFFFFFF, hi >> 32);
		}
		LOG("stall:   (header entry_count %u)", count);
	}
	dumpFwPhyState("stall");
	if (phyPollOn()) {
		static const uint32_t phyBlocks[] = {Seg2 + 0x2928, Seg2 + 0x2a00};  // RDPCSTX0 / RDPCSTX1
		for (uint32_t base : phyBlocks)
			for (uint32_t r = base; r < base + 0x48; r++)
				if (!isPhyHole(r))
					LOG("stall:   phy %x = %x", r, mmioRead(r));
	}
}

uint64_t wrapWrite(uint64_t helper, uint64_t reg, uint64_t val, uint64_t d, uint64_t e, uint64_t f) {
	uint32_t r = reg & 0xFFFFFFFF;
	eoi0Note(r | 0x40000000, val & 0xFFFFFFFF);  // bit 30 = DAL write
	if (r >= PgFirst && r <= PgLast) {
		gPgShadow[r - PgFirst] = val & 0xFFFFFFFF;
		forceDomainsOn();
		return 0;
	}
	// DAL resets DMCUB DCN 3.0-style: synchronously mirror CNTL2/DMUIF reset before WPTR=0 (credit: Game-5040).
	if (r == DmcubCntl && (!(val & (1u << 16)) || (val & (1u << 17)))) {
		if (!(mmioRead(DmcubCntl2) & 1)) {
			if (gInboxLock)
				IOLockLock(gInboxLock);
			dmubResetForLoad();
			if (gInboxLock)
				IOLockUnlock(gInboxLock);
		}
	}
	bool inboxLocked = false;
	if (r == DmcubInbox1Wptr) {
		if (gInboxLock) {
			IOLockLock(gInboxLock);
			inboxLocked = true;
		}
		uint32_t v = val & 0xFFFFFFFF;
		uint32_t cntl = mmioRead(DmcubCntl), cntl2 = mmioRead(DmcubCntl2);
		if (!(cntl & (1u << 16)) || (cntl & (1u << 17)) || (cntl2 & 1)) {
			gDalWptr = v;
			gAhead = 0;
			gStallLastRp = ~0u;
		} else {
			checkDmubStall();
			uint32_t real = dropPowerGating(gAhead ? gDalWptr : mmioRead(DmcubInbox1Wptr), v);
			if (gAhead) {
				uint32_t hwW = realignInbox(v);
				gDalWptr = v;
				if (hwW != ~0u)
					mmioWrite(DmcubInbox1Wptr, hwW);
				if (inboxLocked)
					IOLockUnlock(gInboxLock);
				return 0;
			}
			gDalWptr = v;
			if (!gNoHold && real == 0) {
				static uint32_t logged;
				if (logged++ < 20)
					LOG("dmub-cmd: held NULL-only batch, DAL wptr %x, hw wptr %x", gDalWptr, mmioRead(DmcubInbox1Wptr));
				if (inboxLocked)
					IOLockUnlock(gInboxLock);
				return 0;
			}
			retimerTxEnable(v);
			logTxDiag(v);
			if (rmbVerbose())
				logInboxWrite(v);
		}
	}
	uint32_t hw = remap(r, true);
	auxDalTouch(hw);
	if (hw >= BlPwmCntl && hw <= BlPwmLock) {
		static uint32_t loggedBlWr;
		if (loggedBlWr++ < 60)
			LOG("bl: DAL write %x = %llx (PWRSEQ0 %s)", hw, val & 0xFFFFFFFF, cpuOwnsPwm() ? "alive" : "dead");
	}
	if (!gKeepPhyWrites && hw >= PhyFirst && hw <= PhyLast) {
		static uint32_t logged;
		if (logged++ < 60 && rmbVerbose())
			LOG("phy: dropped DAL write reg %x (hw %x) = %llx, now %x", r, hw, val & 0xFFFFFFFF,
				isPhyHole(hw) ? 0xdeadu : mmioRead(hw));
		else if (gUsbcLog && hw >= PhyBFirst && logged < 300)  // PHY B-E: no CPU read
			LOG("usbc: dropped DAL PHY write reg %x (hw %x) = %llx", r, hw, val & 0xFFFFFFFF);
		return 0;
	}
	if (gWriteLogLeft) {
		gWriteLogLeft--;
		auto m = find(r);
		LOG("wlog: %x (hw %x)%s%s = %llx (was %x)", r, hw, m ? " " : "", m ? m->name : "", val & 0xFFFFFFFF, mmioRead(hw));
	}
	if (auto k = fieldKind(hw); k != Fields::None)
		val = fieldsToHw(k, hw, val & 0xFFFFFFFF, mmioRead(hw));
	if (!gKeepDto && isDtoModulo(hw) && (val & 0xFFFFFFFF)) {
		uint32_t m = static_cast<uint32_t>((val & 0xFFFFFFFF) * RmbDtoRefKhz / NaviDtoRefKhz);
		static uint32_t logged;
		if (logged++ < 20)
			LOG("dcn: DP DTO modulo %x: %llu -> %u", hw, val & 0xFFFFFFFF, m);
		val = m;
	}
	if (!gKeepStutter && hw == DramStateCntl) {
		static uint32_t logged;
		if (logged++ < 5)
			LOG("dcn: self-refresh disallowed (DAL wrote %llx)", val & 0xFFFFFFFF);
		val = (val & ~static_cast<uint64_t>(SrForceValue)) | SrForceEnable;
	}
	if (!gNoAperture && isSurfAddr(hw))
		fixAperture((hw - SurfAddr0) / 0xdc);
	if (!gNoDet && isSurfAddr(hw))
		fixDet((hw - SurfAddr0) / 0xdc);
	if (!gKeepDcc && isSurfCtl(hw) && (val & SurfCtlDcc)) {
		static uint32_t logged;
		if (logged++ < 20)
			LOG("dcn: cleared DCC in surface control %x: %llx", hw, val & 0xFFFFFFFF);
		val &= ~static_cast<uint64_t>(SurfCtlDcc);
	}
	val = usbcSdpFix(hw, val);
	phyEnter(false, r);
	traceAccess(false, r, hw, val & 0xFFFFFFFF);
	usbcTraceWrite(hw, val & 0xFFFFFFFF);
	int dalSlot = dalEnter();
	pwrseqWatch(true, "DAL write", hw, val & 0xFFFFFFFF);
	auto ret = reinterpret_cast<Fn6>(orgWrite)(helper, hw, val, d, e, f);
	pwrseqWatch(false, "DAL write", hw, val & 0xFFFFFFFF);
	dalLeave(dalSlot);
	if (inboxLocked)
		IOLockUnlock(gInboxLock);
	phyExit(false, r, hw, val & 0xFFFFFFFF);
	return ret;
}

// Everything else in the framebuffer (IRQ/HPD handlers, link services, ...) reaches MMIO through
// AmdRegisterAccess::hwReadReg32 / readValidateReg32 / writeReg32 directly, with Navi23 offsets and
// no remap. PHY A still dies asynchronously during commit_streams (odmsrc2, dcc1) with no DAL access
// at fault; guard those paths too: never touch PHY holes, never write the PHY block, and check
// RDPCSTX0 around each access. Log the caller as an offset in the extracted kext (__TEXT 0xbf54000).
constexpr mach_vm_address_t FbTextBase = 0x0bf54000;
mach_vm_address_t gFbText, orgHwRead, orgValRead, orgRawWrite;

uint32_t callerOff(void *ra) { return static_cast<uint32_t>(reinterpret_cast<mach_vm_address_t>(ra) - gFbText + FbTextBase); }

// AmdRadeonControllerNavi2::setupBootWatermarks copies DCHUBBUB watermark set A to B/C/D with raw
// DCN 3.0.2 offsets (on 3.1.2 they hit other watermarks and DCHUBBUB_TEST_DEBUG_INDEX/DATA): remap.
// Located by symbol (Tahoe 26.7.3 0x0bf58496, 0x36a-byte body).
constexpr uint32_t BootWmSize = 0x36a;
uint32_t gBootWmFirst, gBootWmLast;
bool isNaviRawCaller(uint32_t caller) { return gBootWmFirst && caller >= gBootWmFirst && caller <= gBootWmLast; }

bool isDisplayReg(uint32_t r) { return (r >= 0xc0 && r < 0x200) || (r >= Seg2 && r < 0x8000); }

IOSimpleLock *gRawLogLock;

void logRawAccess(bool rd, uint32_t r, uint32_t val, uint32_t caller) {
	static uint64_t seen[256];
	static uint32_t n;
	uint64_t key = (uint64_t)r << 32 | caller;
	bool fresh = false;
	if (gRawLogLock)
		IOSimpleLockLock(gRawLogLock);
	uint32_t i = 0;
	for (; i < n; i++)
		if (seen[i] == key)
			break;
	if (i == n && n < 256) {
		seen[n++] = key;
		fresh = true;
	}
	if (gRawLogLock)
		IOSimpleLockUnlock(gRawLogLock);
	if (!fresh)
		return;
	auto m = find(r);
	LOG("raw: %s %x%s%s = %x from fb+%x", rd ? "rd" : "wr", r, m ? " " : "", m ? m->name : "", val, caller);
}

bool rawBlocked(bool rd, uint32_t r, uint32_t caller) {
	if (gKeepPhyWrites || !(rd ? isPhyHole(r) : (r >= PhyFirst && r <= PhyLast)))
		return false;
	static uint32_t logged;
	if (logged++ < 60)
		LOG("phy: skipped non-DAL %s of reg %x from fb+%x", rd ? "read" : "write", r, caller);
	return true;
}

void rawPhyCheck(bool before, bool rd, uint32_t r, uint32_t val, uint32_t caller) {
	if (!phyPollOn())
		return;
	bool alive = mmioRead(PhyA) != 0;
	static uint32_t logged;
	if (gPhyAlive && !alive && logged++ < 5) {
		LOG("phy: RDPCSTX0 died %s non-DAL %s reg %x val %x from fb+%x", before ? "before" : "right after", rd ? "read" : "write", r,
			val, caller);
		traceDump("died around a non-DAL access");
	}
	gPhyAlive = alive;
}

template <mach_vm_address_t &Org>
uint64_t wrapRawRead(uint64_t self, uint64_t reg) {
	uint32_t r = reg & 0xFFFFFFFF;
	if (inDal() || !isDisplayReg(r))
		return reinterpret_cast<uint64_t (*)(uint64_t, uint64_t)>(Org)(self, reg);
	uint32_t caller = callerOff(__builtin_return_address(0));
	if (isNaviRawCaller(caller))
		reg = r = remap(r, false);
	if (rawBlocked(true, r, caller))
		return 0;
	rawPhyCheck(true, true, r, 0, caller);
	uint64_t v = reinterpret_cast<uint64_t (*)(uint64_t, uint64_t)>(Org)(self, reg);
	traceAccess(true, r | 0x80000000, caller, v & 0xFFFFFFFF);
	rawPhyCheck(false, true, r, v & 0xFFFFFFFF, caller);
	logRawAccess(true, r, v & 0xFFFFFFFF, caller);
	return v;
}

uint64_t wrapRawWrite(uint64_t self, uint64_t reg, uint64_t val) {
	uint32_t r = reg & 0xFFFFFFFF;
	eoi0Note(r, val & 0xFFFFFFFF);
	if (inDal() || !isDisplayReg(r))
		return reinterpret_cast<uint64_t (*)(uint64_t, uint64_t, uint64_t)>(orgRawWrite)(self, reg, val);
	uint32_t caller = callerOff(__builtin_return_address(0));
	if (isNaviRawCaller(caller))
		reg = r = remap(r, true);
	if (rawBlocked(false, r, caller))
		return 0;
	rawPhyCheck(true, false, r, val & 0xFFFFFFFF, caller);
	traceAccess(false, r | 0x80000000, caller, val & 0xFFFFFFFF);
	pwrseqWatch(true, "raw write", r, val & 0xFFFFFFFF);
	auto ret = reinterpret_cast<uint64_t (*)(uint64_t, uint64_t, uint64_t)>(orgRawWrite)(self, reg, val);
	pwrseqWatch(false, "raw write", r, val & 0xFFFFFFFF);
	rawPhyCheck(false, false, r, val & 0xFFFFFFFF, caller);
	logRawAccess(false, r, val & 0xFFFFFFFF, caller);
	return ret;
}

// VBIOS command tables DAL runs through the CPU AtomBIOS interpreter (MMIO not seen by wrapWrite).
// Navi23 dcn10_link_encoder_hw_init sends DIG1TransmitterControl INIT; Linux DCN31 never does.
mach_vm_address_t orgExecTable;
bool gKeepTxInit;
constexpr uint32_t Dig1TransmitterControl = 77, TxActionInit = 7;

uint64_t wrapExecTable(uint64_t helper, uint64_t index, uint64_t params, uint64_t d, uint64_t e, uint64_t f) {
	uint32_t idx = index & 0xFFFFFFFF;
	auto p = reinterpret_cast<const uint8_t *>(params);
	uint32_t p0 = p ? *reinterpret_cast<const uint32_t *>(p) : 0, p1 = p ? *reinterpret_cast<const uint32_t *>(p + 4) : 0,
			 p2 = p ? *reinterpret_cast<const uint32_t *>(p + 8) : 0;
	if (!gKeepTxInit && idx == Dig1TransmitterControl && p && p[1] == TxActionInit) {
		LOG("atom: skipped table %u (DIG1TransmitterControl INIT) params %08x %08x %08x, PHY %x", idx, p0, p1, p2, phyPeek());
		return 1;
	}
	uint32_t before = phyPeek();
	static uint32_t preLogged;
	if (preLogged++ < 40) {
		LOG("atom: >> table %u params %08x %08x %08x", idx, p0, p1, p2);
		diskLogSync(50);
	}
	pwrseqWatch(true, "atom table", idx, p0);
	auto ret = reinterpret_cast<Fn6>(orgExecTable)(helper, index, params, d, e, f);
	pwrseqWatch(false, "atom table", idx, p0);
	LOG("atom: table %u params %08x %08x %08x = %llx, PHY %x -> %x", idx, p0, p1, p2, ret & 0xFF, before, phyPeek());
	return ret;
}

}  // namespace

void edpAllowPowerOff(const char *why) {
	if (gKeepEdpOffAlways || gKeepEdpOff)
		return;
	gPanelOffOk = why != nullptr;
	LOG("dmub-cmd: eDP POWER_OFF %s (%s)", why ? "allowed" : "blocked again", why ? why : "powered on");
}

void edpPowerOffNow(const char *why) {
	if (gKeepEdpOffAlways || gKeepEdpOff)
		return;
	if (gEdpOffDone) {
		LOG("dmub-cmd: eDP already powered off, no replay at %s", why);
		return;
	}
	bool synth = gEdpOffSaved != 3;
	if (synth) {
		if (gEdpOnSaved != 3) {
			LOG("dmub-cmd: no eDP POWER_OFF/ON pair saved, can't power the panel off at %s", why);
			return;
		}
		for (uint32_t k = 0; k < 2; k++)
			for (uint32_t i = 0; i < 8; i++)
				gEdpOffCmd[k][i] = gEdpOnCmd[k][i];
		gEdpOffCmd[0][0] = (gEdpOffCmd[0][0] & ~(0xFFull << 32)) | 0x0dull << 32;  // LVTMA action
		gEdpOffCmd[1][0] = (gEdpOffCmd[1][0] & ~(0xFFull << 40)) | 0x0dull << 40;  // transmitter action
	}
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t ring = ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
	uint32_t hwW = mmioRead(DmcubInbox1Wptr), w = gDalWptr != ~0u && !gAhead ? gDalWptr : hwW;
	for (uint32_t k = 0; k < 2; k++, w = (w + 64) % 0x2000)
		for (uint32_t i = 0; i < 16; i++)
			vramWrite32(ring + w + i * 4, (gEdpOffCmd[k][i / 2] >> (i % 2 * 32)) & 0xFFFFFFFF);
	mmioWrite(DmcubInbox1Wptr, w);
	if (gAhead)
		gAhead += 2;
	else
		gDalWptr = w;
	uint32_t ms = 0;
	while (mmioRead(DmcubInbox1Rptr) != w && ms < 500) {
		IODelay(1000);
		ms++;
	}
	gEdpPowered = false;
	gEdpOffDone = true;
	LOG("dmub-cmd: replayed eDP POWER_OFF%s at %s: wptr %x -> %x, rptr %x after %u ms", synth ? " (made from POWER_ON)" : "",
		why, hwW, w, mmioRead(DmcubInbox1Rptr), ms);
}

void inboxReset() { inboxResetState(); }

void edpPanelPowerLost() {
	gEdpPowered = false;
	gDcnCold = !gNoColdPg;
}

void traceWrite(uint32_t reg, uint32_t hw, uint32_t val) {
	traceAccess(false, reg, hw, val);
}

void traceDump(const char *why) {
	uint64_t now = nowUs();
	uint32_t n = __atomic_load_n(&gTraceN, __ATOMIC_RELAXED), first = n > TraceLen ? n - TraceLen : 0;
	LOG("trace: %s; last %u of %u DAL accesses (t = us before now):", why, n - first, n);
	for (uint32_t i = first; i < n; i++) {
		auto &e = gTrace[i % TraceLen];
		if (e.reg & 0x80000000) {
			auto m = find(e.reg & 0x7FFFFFFF);
			LOG("trace:   -%llu us %s %x%s%s = %x NON-DAL from fb+%x", now - e.t, e.rd ? "rd" : "wr", e.reg & 0x7FFFFFFF, m ? " " : "",
				m ? m->name : "", e.val, e.hw);
			continue;
		}
		auto m = find(e.reg);
		LOG("trace:   -%llu us %s %x (hw %x)%s%s = %x", now - e.t, e.rd ? "rd" : "wr", e.reg, e.hw, m ? " " : "", m ? m->name : "",
			e.val);
	}
	LOG("trace: DMUB inbox1 rptr %x wptr %x CNTL %x SCRATCH0 %x; MP1 C2PMSG 66/82/90 %x %x %x 67/83/91 %x %x %x 74/51/52 %x %x %x",
		mmioRead(DmcubInbox1Rptr), mmioRead(DmcubInbox1Wptr), mmioRead(DmcubCntl), mmioRead(DmcubScratch0),
		mmioRead(0x16282), mmioRead(0x16292), mmioRead(0x1629a), mmioRead(0x16283), mmioRead(0x16293), mmioRead(0x1629b),
		mmioRead(0x1628a), mmioRead(0x16273), mmioRead(0x16274));
}

namespace {

// DAL's generic_reg_wait (static C, no symbol): log the waits that time out, with the caller's
// function name and line. Located by offset from the kext's __TEXT (0xbfe6000 in the extracted
// binary), checked against its prologue bytes before routing.
using RegWaitFn = void (*)(void *, uint32_t, uint32_t, uint32_t, uint32_t, unsigned, unsigned, const char *, int);
mach_vm_address_t orgRegWait;
void wrapRegWait(void *ctx, uint32_t addr, uint32_t shift, uint32_t mask, uint32_t value, unsigned delay, unsigned tries,
	const char *fn, int line) {
	reinterpret_cast<RegWaitFn>(orgRegWait)(ctx, addr, shift, mask, value, delay, tries, fn, line);
	if (addr >= PgFirst && addr <= PgLast)
		return;  // shadowed: DAL saw the state it asked for
	auto m = find(addr);
	uint32_t real = m ? m->to : addr;
	uint32_t v = mmioRead(real);
	if (((v & mask) >> shift) != value) {
		static uint32_t logged;
		if (logged++ < 40)
			LOG("dcn: REG_WAIT timeout %s:%d reg %x%s%s (hw %x) = %x, want field(mask %x) == %x", fn ? fn : "?", line, addr,
				m ? " " : "", m ? m->name : "", real, v, mask, value);
	}
}

// DAL's dm_logger_write(logger, major, fmt, ...) drops messages whose major isn't enabled in the
// logger mask; print everything (first 6000 lines) to serial instead.
void wrapDalLog(void *, int major, const char *fmt, ...) {
	static uint32_t lines;
	if (!fmt)
		return;
	// dc_commit_streams logs each stream as "pix_clk_khz: .., pixelencoder:.., displaycolorDepth:.."
	// then "link: N"; keep the last non-eDP one for fixHdmiPixClk.
	bool streamLine = strstr(fmt, "pixelencoder") != nullptr, linkLine = !streamLine && strstr(fmt, "link: %d") != nullptr;
	if (!streamLine && !linkLine && (lines >= 6000 || !rmbVerbose()))
		return;
	char buf[400];
	va_list ap;
	va_start(ap, fmt);
	vsnprintf(buf, sizeof(buf), fmt, ap);
	va_end(ap);
	if (streamLine) {
		auto num = [&](const char *key) -> uint32_t {
			const char *p = strstr(buf, key);
			return p ? (uint32_t)strtoul(p + strlen(key), nullptr, 10) : 0;
		};
		gPendStream = {num("pix_clk_khz: "), num("pixelencoder:"), num("displaycolorDepth:")};
	} else if (linkLine) {
		const char *p = strstr(buf, "link: ");
		uint32_t link = p ? (uint32_t)strtoul(p + 6, nullptr, 10) : 0;
		if (link == 0 && gPendStream.pixKhz > 600000) {
			voteDispClk(gPendStream.pixKhz);
		} else if (link != 0 && gPendStream.pixKhz) {
			gExtStream = gPendStream;
			gExtLink = link;
		}
	}
	if (lines >= 6000 || !rmbVerbose())
		return;
	size_t n = strlen(buf);
	while (n && (buf[n - 1] == '\n' || buf[n - 1] == '\r'))
		buf[--n] = 0;
	lines++;
	LOG("dal[%d] %s", major, buf);
}

// AmdLogger: writeLog checks level (+0x30) >= severity and the type bit in mask (+0x28) inline.
// Open both up after init (framebuffer/link bring-up debugging).
mach_vm_address_t orgLoggerInit;
// -rmbamdlog: force Apple's AMD logger to all levels/categories. Off by default: it prints 2 serial
// lines per cursor move ([CUR:0] saveCursorPosition), and serial printf is synchronous -> laggy mouse.
bool gAmdLogAll;

uint64_t wrapLoggerInit(uint64_t logger, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgLoggerInit)(logger, b, c, d, e, f);
	if (!gAmdLogAll)
		return r;
	LOG("amdlog: logger %llx level %d mask %llx -> all", logger, *reinterpret_cast<int *>(logger + 0x30),
		*reinterpret_cast<uint64_t *>(logger + 0x28));
	*reinterpret_cast<int *>(logger + 0x30) = 100;
	*reinterpret_cast<uint64_t *>(logger + 0x28) = ~0ULL;
	return r;
}

// AmdLink::detectLink(reason, DetectedLinkStatus *): log result and the status it filled.
mach_vm_address_t orgDetectLink;
uint64_t wrapDetectLink(uint64_t link, uint64_t reason, uint64_t status, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgDetectLink)(link, reason, status, d, e, f);
	static uint32_t logged;
	if (logged++ < 24) {
		auto q = reinterpret_cast<const uint32_t *>(status);
		LOG("link %llx detect(reason %llu) = %llx status %08x %08x %08x %08x %08x %08x %08x %08x", link, reason & 0xFFFFFFFF,
			r, status ? q[0] : 0, status ? q[1] : 0, status ? q[2] : 0, status ? q[3] : 0, status ? q[4] : 0, status ? q[5] : 0,
			status ? q[6] : 0, status ? q[7] : 0);
	}
	return r;
}

#define DTRACE(name)                                                                              \
	mach_vm_address_t org_##name;                                                                  \
	uint64_t wrap_##name(uint64_t a, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) { \
		LOG(">> " #name "(%llx)", b);                                                              \
		auto r = reinterpret_cast<Fn6>(org_##name)(a, b, c, d, e, f);                             \
		LOG("<< " #name "(%llx) = %llx", b, r);                                                    \
		return r;                                                                                  \
	}
DTRACE(detectAllDisplays)
DTRACE(detectDisplayOnLink)

// establishBootDisplay adopts the firmware's boot display (start-up mode from the GOP/NVRAM);
// with no AMD GOP in the VM it returns NotFound and no framebuffer gets the eDP. Treat the eDP
// like a hotplug instead: detectDisplays(mask of link 0), the path used for displays attached
// after boot.
mach_vm_address_t org_establishBootDisplay, gGetLink, gResetConnected;
DTRACE(detectDisplays)

// Boot detection (during power-up, controller not yet enabled) sends link 0's connect event too
// early. Later, forget link 0's cached state (+0x494 connected, +0x4a0 1 KB EDID) so a hotplug-style
// detectDisplays sees a new connection and sends the event again.
// displaypolicyd (the AGDC policy engine that assigns links to framebuffers) polls
// AppleGraphicsDeviceControl::sWindowServerReady for 20 s, then exits and is respawned. WindowServer
// sets it only once it has a working display, which it never gets here, so set it ourselves.
// Offset from the extracted kext: sWindowServerReady 0x13e23914 - __TEXT 0x13e1d000.
mach_vm_address_t gAgdcBase;
constexpr mach_vm_address_t AgdcWsReady = 0x6914;

void replayConnect(uint64_t ctrl) {
	IOSleep(5000);
	if (gAgdcBase) {
		auto ready = reinterpret_cast<volatile int32_t *>(gAgdcBase + AgdcWsReady);
		int32_t cur = *ready;
		if (cur == 0) {
			*ready = 1;
			LOG("replay: AGDC sWindowServerReady 0 -> 1");
			IOSleep(25000);  // let displaypolicyd respawn, see it and start its policy engine
		} else {
			LOG("replay: AGDC sWindowServerReady already %d", cur);
			IOSleep(3000);
		}
	}
	auto link = reinterpret_cast<Fn6>(gGetLink)(ctrl, 0, 0, 0, 0, 0);
	bool otg = anyOtgOn();
	LOG("replay: link0 %llx cached connected %u, new %u, otg %u", link,
	    link ? *reinterpret_cast<uint8_t *>(link + 0x494) : 0,
	    link ? *reinterpret_cast<uint8_t *>(link + 0x54) : 0,
	    otg ? 1u : 0u);
	if (!link)
		return;
	// Since earlyOpen, link 0 is already connected here. detectDisplays re-detects EVERY link, and
	// re-detecting the HDMI link swapped its sink under WindowServer's validateDetailedTiming:
	// auto-1020-1205 panicked (stream from a sink with link NULL). Replay only if OTG is still off
	// or `-rmbreplayall` is set.
	if (*reinterpret_cast<uint8_t *>(link + 0x494) && otg && !checkKernelArgument("-rmbreplayall")) {
		LOG("replay: link0 already connected and OTG active, skipped");
		return;
	}
	*reinterpret_cast<uint8_t *>(link + 0x494) = 0;
	memset(reinterpret_cast<void *>(link + 0x4a0), 0, 0x400);
	auto d2 = reinterpret_cast<Fn6>(org_detectDisplays)(ctrl, 1, 0, 0, 0, 0);
	LOG("replay: detectDisplays(link 0) = %llx", d2);
}
uint64_t gCtrl;
uint64_t wrap_establishBootDisplay(uint64_t ctrl, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(org_establishBootDisplay)(ctrl, b, c, d, e, f);
	LOG("establishBootDisplay = %llx", r & 0xFFFFFFFF);
	if ((r & 0xFFFFFFFF) == 0xe00002f0 && org_detectDisplays && gGetLink) {
		gCtrl = ctrl;
		thread_t t;
		kernel_thread_start([](void *, wait_result_t) { replayConnect(gCtrl); }, nullptr, &t);
		thread_deallocate(t);
	}
	return r;
}

// After S3 wake macOS lights the panel, sleeps the display 1-2 s later, then WindowServer reprobes
// and sets the mode again. auto-1022-1243/1313: WS reprobed but never set a mode on the panel (no
// IOFBSetDisplayModeAndDepth, FB:0 stayed 1 x 1) while powerd said display on and HID input arrived
// -> panel dark for good. Good wakes (1212, 1257) differ only in WS taking the main display offline
// first. Watch for that state after a wake: display wrangler on but no OTG running for 8 s -> replay
// a link 0 connect like at boot, so WS sees a hotplug and sets a mode (up to 2 times, 120 s window;
// -rmbnowakewatch: off).
}  // namespace
bool gWakeWatchArmed;
void panelWakeWatch() {
	if (!gWakeWatchArmed || !gCtrl || !gGetLink || !org_detectDisplays || checkKernelArgument("-rmbnowakewatch"))
		return;
	gWakeWatchArmed = false;
	thread_t t;
	kernel_thread_start(
		[](void *, wait_result_t) {
			auto wrangler = IOService::copyMatchingService(IOService::serviceMatching("IODisplayWrangler"));
			LOG("wakewatch: started (wrangler %s)", wrangler ? "found" : "MISSING");
			// auto-1024-0453: replay #1 returned at once without detecting (DAL only powered up), #2 two
			// seconds later gave the hotplug -> dark from 4 s on, and a no-op replay is redone after 1 s.
			constexpr uint32_t DarkLimit = 4;
			uint32_t darkSecs = 0, replays = 0, noops = 0;
			for (uint32_t s = 0; wrangler && s < 120 && replays < 2; s++) {
				IOSleep(1000);
				auto ps = wrangler->getPowerState();
				bool otg = anyOtgOn();
				darkSecs = (ps >= 3 && !otg) ? darkSecs + 1 : 0;
				if (darkSecs < DarkLimit)
					continue;
				auto link = reinterpret_cast<Fn6>(gGetLink)(gCtrl, 0, 0, 0, 0, 0);
				if (!link)
					break;
				replays++;
				LOG("wakewatch: +%u s display on (wrangler %u) but no OTG for %u s -> replay link 0 connect #%u", s + 1,
				    (unsigned)ps, darkSecs, replays);
				*reinterpret_cast<uint8_t *>(link + 0x494) = 0;
				memset(reinterpret_cast<void *>(link + 0x4a0), 0, 0x400);
				uint64_t t0 = nowUs();
				auto d = reinterpret_cast<Fn6>(org_detectDisplays)(gCtrl, 1, 0, 0, 0, 0);
				uint64_t us = nowUs() - t0;
				bool noop = us < 100000 && noops < 5;
				LOG("wakewatch: detectDisplays(link 0) = %llx in %llu ms%s", d & 0xFFFFFFFF, us / 1000,
				    noop ? " (no detect ran?) -> again in 1 s" : "");
				if (noop) {
					noops++;
					replays--;
					darkSecs = DarkLimit - 1;
					continue;
				}
				darkSecs = 0;
			}
			LOG("wakewatch: done, %u replays, OTG %s", replays, anyOtgOn() ? "on" : "off");
			OSSafeReleaseNULL(wrangler);
		},
		nullptr, &t);
	thread_deallocate(t);
}
// auto-1023-1814: after wake the panel was black with no glow while the whole GPU side was lit (OTG0,
// HUBP0 fetching, PHY 28ff0f0, PWRSEQ0 STATE 41f, DP0 4 lanes TRAINING_COMPLETE, video stream on). Host
// AUX read of the panel: DPCD 100/101 = 06 01 (reset defaults), 202 = 00 (no lane lock), 600 = 00 -> the
// sink reset after DAL trained it (at the PWRSEQ0 deaths) and nobody retrained it; the old retrain here
// (link 0 connect replay) got detectDisplays = NotFound and did nothing. A host-side CPU link training
// (Linux dce_aux.c AUX sequence + dcn10 link encoder training pattern regs) lit the panel again. So watch
// the eDP sink's lane status every 2 s and retrain it from the CPU when it is lost, at the link rate and
// lane count the sink had while good (else its max caps). DAL's own AUX0 accesses take gAuxLock too, and
// we start only when DAL left AUX0 alone for 200 ms. Log "edplink:"; -rmbnolinkwatch = off.
constexpr uint32_t Aux0Control = Seg2 + 0x1f50, Aux0SwControl = Aux0Control + 1, Aux0Arb = Aux0Control + 2,
				   Aux0IntCtl = Aux0Control + 3, Aux0SwStatus = Aux0Control + 4, Aux0SwData = Aux0Control + 6,
				   Aux0Last = Aux0Control + 0x1b, Dp0LinkCntl = Seg2 + 0x2108, Dp0Config = Seg2 + 0x210b,
				   Dp0VidStream = Seg2 + 0x210c, Dp0DphyCntl = Seg2 + 0x2117, Dp0TrainPat = Seg2 + 0x2118,
				   Dp0PrbsCntl = Seg2 + 0x211d, Otg0Control = Seg2 + 0x1b41;
constexpr uint32_t AuxIndexWr = 0x80000000u, AuxIndex = 0x1F0000u, AuxDataMask = 0xFF00u, AuxRead = 1u;
IOLock *gAuxLock;
uint64_t gAuxDalUs;
bool gEdpLinkPause;
volatile bool gEdpLinkKick;

void auxDalTouch(uint32_t hw) {
	if (hw < Aux0Control || hw > Aux0Last || !gAuxLock)
		return;
	IOLockLock(gAuxLock);
	gAuxDalUs = nowUs();
	IOLockUnlock(gAuxLock);
}

// One native AUX transaction on the AUX channel whose AUXn_AUX_CONTROL is ctl (cmd 0x80 write / 0x90 read,
// n <= 16). Returns bytes replied, -1 no reply/timeout/HPD low, -2 NACK, -3 DEFER.
int auxXferOn(uint32_t ctl, uint8_t cmd, uint32_t addr, uint8_t *buf, uint32_t n) {
	const uint32_t swControl = ctl + 1, intCtl = ctl + 3, swStatus = ctl + 4, swData = ctl + 6;
	bool write = cmd == 0x80;
	mmioWrite(intCtl, mmioRead(intCtl) | 2);  // AUX_SW_DONE_ACK
	for (int i = 0; i < 100 && (mmioRead(swStatus) & 1); i++)
		IODelay(10);
	mmioWrite(swControl, (mmioRead(swControl) & ~0x1F00F1u) | (4 + (write ? n : 0)) << 16);  // WR_BYTES
	uint32_t base = mmioRead(swData) & ~(AuxIndexWr | AuxIndex | AuxDataMask | AuxRead);
	mmioWrite(swData, base | AuxIndexWr | (uint32_t)(cmd | ((addr >> 16) & 0xf)) << 8);  // index 0
	uint8_t hdr[3] = {uint8_t(addr >> 8), uint8_t(addr), uint8_t(n - 1)};
	for (auto b : hdr)
		mmioWrite(swData, base | uint32_t(b) << 8);
	for (uint32_t i = 0; write && i < n; i++)
		mmioWrite(swData, base | uint32_t(buf[i]) << 8);
	mmioWrite(swControl, mmioRead(swControl) | 1);  // AUX_SW_GO
	uint32_t st = 0;
	for (int i = 0; i < 1000 && !((st = mmioRead(swStatus)) & 1); i++)
		IODelay(10);
	uint32_t cnt = (st >> 24) & 0x1f;
	if (!(st & 1) || (st & 0x200) || !cnt)
		return -1;
	mmioWrite(swData, base);  // the Linux read setup, one field at a time: index 0, autoinc off, read
	mmioWrite(swData, base | AuxIndexWr);
	mmioWrite(swData, base | AuxIndexWr | AuxRead);
	if (uint32_t rep = (mmioRead(swData) >> 8 & 0xff) >> 4)
		return rep == 2 ? -3 : -2;
	cnt--;
	for (uint32_t i = 0; i < cnt; i++) {
		uint8_t b = mmioRead(swData) >> 8;
		if (!write && i < n)
			buf[i] = b;
	}
	return cnt;
}
int auxXfer(uint8_t cmd, uint32_t addr, uint8_t *buf, uint32_t n) {
	int r = auxXferOn(Aux0Control, cmd, addr, buf, n);
	if (r != -3)
		return r;
	return -2;
}

int dpcdRead(uint32_t a, uint8_t *b, uint32_t n) { return auxXfer(0x90, a, b, n); }
template <uint32_t N> int dpcdWrite(uint32_t a, const uint8_t (&d)[N]) {
	uint8_t b[N];
	memcpy(b, d, N);
	return auxXfer(0x80, a, b, N);
}

// USB-C ports (AUX2/AUX3) sit behind an on-board retimer with FIXED VS/PE (VBIOS chip cap
// EXT_DISPLAY_PATH_CAPS__DP_FIXED_VS_EN; Linux: "LTTPR count is nonzero but invalid lane count"). The
// retimer ignores the sink's VS/PE requests unless the source mirrors them into it with vendor writes to
// DPCD 0xF004F; Navi DAL (2020) predates that, so the sink kept asking VS 0->1->2->3 and never got
// CR/EQ (disklog 10-26 17:30). Linux dp_perform_fixed_vs_pe_training_sequence (logs/linux-usbc-replug.txt
// AUX2 writes) is replayed around DAL's own training AUX transactions, injected at DAL's AUX_SW_GO
// before DAL's request goes out (DAL's request bytes are then put back):
//   before 0x107 write: 0x108 = 1, reset 50 63 ff, VS 0, PE 0, intercept enable 55 63 00
//   before 0x100 write: toggle rate (0x100 = 06, or 0a for RBR); after it: dpmf 06 70 87 (+5 4-lane writes)
//   after the TPS1 burst (0x102 = x1): intercept disable 55 63 6e, NAK -> 55 63 00 and retry (<= 10)
//   before a TPS2+ burst: adicora 55 63 2e, 55 63 01, VS/PE; after it: 55 63 68
//   before every 0x103.. lane set write: VS 51 63 vs, PE 52 63 pe (2 bits per lane)
// Ordering like Linux link_hwss_dio_fixed_vs_pe_retimer.c (disklog 10-26 18:10: with the writes after
// DAL's PHY steps x4 never got CR and HBR2 x2 got CR but never EQ):
//   4-lane output writes also before the DMUB TX ENABLE (4 lanes) for PHY C/D (retimerTxEnable)
//   adicora 55 63 2e / 55 63 01 before DAL switches DP2/DP3 to TPS2+ (retimerPattern), not after
// The retimer NAKs these writes on Linux too (same AUX timing as a NAK; intercept-dis loop runs 10x).
// Log "retimer:"; -rmbnoretimer off.
bool gNoRetimer;
struct Retimer {
	uint8_t lanes = 4, set[4];
	bool dpmf, intercept, eq3, training, eqPre;
	uint32_t lines;
};
Retimer gRetimer[3];
constexpr uint32_t RetimerAddr = 0xF004F;

int retimerAux(uint32_t ctl, uint8_t cmd, uint32_t addr, uint8_t *b, uint32_t n) {
	int r;
	for (int i = 0; i < 5 && (r = auxXferOn(ctl, cmd, addr, b, n)) == -3; i++)  // DEFER
		IODelay(400);
	return r;
}

bool retimerWrite(uint32_t ch, uint32_t ctl, uint8_t b1, uint8_t b2, uint8_t b3) {
	uint8_t d[4] = {1, b1, b2, b3};
	int r = retimerAux(ctl, 0x80, RetimerAddr, d, 4);
	auto &s = gRetimer[ch];
	if (s.lines < 400) {
		s.lines++;
		LOG("retimer: aux%u %02x %02x %02x -> %s", ch + 1, b1, b2, b3, r >= 0 ? "ack" : r == -2 ? "NAK" : "no reply");
	}
	return r >= 0;
}

void retimerDpcd(uint32_t ch, uint32_t ctl, uint32_t addr, uint8_t v) {
	int r = retimerAux(ctl, 0x80, addr, &v, 1);
	auto &s = gRetimer[ch];
	if (s.lines < 400) {
		s.lines++;
		LOG("retimer: aux%u DPCD %x = %02x -> %d", ch + 1, addr, v, r);
	}
}

void retimerVsPe(uint32_t ch, uint32_t ctl) {
	auto &s = gRetimer[ch];
	uint8_t vs = 0, pe = 0;
	for (uint32_t i = 0; i < s.lanes && i < 4; i++) {
		vs |= (s.set[i] & 3) << (2 * i);
		pe |= ((s.set[i] >> 3) & 3) << (2 * i);
	}
	retimerWrite(ch, ctl, 0x51, 0x63, vs);
	retimerWrite(ch, ctl, 0x52, 0x63, pe);
}

void retimer4Lane(uint32_t ch, uint32_t ctl) {
	retimerWrite(ch, ctl, 0x6e, 0xf2, 0x19);
	retimerWrite(ch, ctl, 0x6b, 0xf2, 0x01);
	retimerWrite(ch, ctl, 0x6d, 0xf2, 0x18);
	retimerWrite(ch, ctl, 0x6c, 0xf2, 0x03);
	retimerWrite(ch, ctl, 0x03, 0xf3, 0x06);
}

namespace {
// DP2/DP3 training pattern register about to get TPS2+ (ch 1 = AUX2/DP2, 2 = AUX3/DP3).
void retimerPattern(uint32_t ch, uint32_t v) {
	if (gNoRetimer || ch < 1 || ch > 2 || !gRetimer[ch].training)
		return;
	uint32_t ctl = AuxTrFirst + ch * AuxTrStride;
	auto &s = gRetimer[ch];
	if (s.lines < 400) {
		s.lines++;
		LOG("retimer: aux%u DP%u pattern %x -> adicora eq before it", ch + 1, ch + 1, v);
	}
	retimerWrite(ch, ctl, 0x55, 0x63, 0x2e);
	retimerWrite(ch, ctl, 0x55, 0x63, 0x01);
	s.eqPre = true;
}

// Training over, DAL is about to switch DP2/DP3 from the training pattern to the idle pattern. Navi DAL
// (old dc) does that first, waits 5 ms and only then writes DPCD 0x102 = 00, so the sink sees scrambled
// idle while still in TPS2 mode; the link was aligned (204 = 81) and lost alignment, then lane 0 CR, ~1 ms
// after DAL's 0x102 write, every retrain (usbc runs 10-27 17:15/17:30). Linux (logs/linux-usbc-dpcd.txt
// vs replug.txt) writes 0x102 = 00 first and sets TRAINING_COMPLETE ~1 ms later; its x2 link holds. Do the
// sink's exit first, like Linux. DAL's own 0x102 = 00 later is a harmless repeat. -rmbusbcltorder: off.
bool gUsbcLtOrder;
void usbcTrainingEnd(uint32_t ch) {
	if (gUsbcLtOrder || ch < 1 || ch > 2 || !gRetimer[ch].training)
		return;
	uint32_t ctl = AuxTrFirst + ch * AuxTrStride;
	uint8_t v = 0;
	int r = retimerAux(ctl, 0x80, 0x102, &v, 1);
	uint8_t st[3] = {};
	int r2 = retimerAux(ctl, 0x90, 0x202, st, 3);
	static uint32_t logged;
	if (logged++ < 40)
		LOG("usbc: aux%u DPCD 102 = 00 before DP%u idle pattern (Linux order) -> %d; 202-204 %02x %02x %02x (%d)",
			ch + 1, ch + 1, r, st[0], st[1], st[2], r2);
	IODelay(1000);	// Linux: ~1 ms between the DPCD write and TRAINING_COMPLETE
}

// New DMUB inbox commands (old hw WPTR .. newWptr, before the firmware sees them): DIG transmitter
// ENABLE with 4 lanes on PHY C/D → retimer 4-lane output writes first.
void retimerTxEnable(uint32_t newWptr) {
	if (gNoRetimer)
		return;
	uint32_t old = mmioRead(DmcubInbox1Wptr);
	uint64_t fbBase = (uint64_t)(mmioRead(0x1260 + 0x16fc) & 0xFFFFFF) << 24;
	uint64_t ring = ((uint64_t)mmioRead(DmcubCw4OffHi) << 32 | mmioRead(DmcubCw4OffLo)) - fbBase;
	for (uint32_t s = old; s != newWptr; s = (s + 64) % 0x2000) {
		uint64_t a = vramRead64(ring + s);
		uint32_t c1 = a >> 32, phy = c1 & 0xFF;
		if ((a & 0xFFFF) != 0x0180 || (phy != 2 && phy != 3) || ((c1 >> 8) & 0xFF) != 1 || (c1 >> 24) != 4)
			continue;
		uint32_t ch = phy - 1;
		if (gRetimer[ch].lines < 400) {
			gRetimer[ch].lines++;
			LOG("retimer: aux%u TX ENABLE phy %u 4 lanes [%x] -> 4-lane output writes first", ch + 1, phy, s);
		}
		retimer4Lane(ch, AuxTrFirst + ch * AuxTrStride);
	}
}

// ch: 0 = AUX1 .. 2 = AUX3; req = DAL's request bytes (cmd|addr19:16, addr15:8, addr7:0, len-1, data).
void retimerGo(uint32_t ch, const uint8_t *req, uint32_t n) {
	if (gNoRetimer || ch < 1 || ch > 2 || n < 4 || (req[0] >> 4) < 8)
		return;
	uint32_t ctl = AuxTrFirst + ch * AuxTrStride;  // AUXn_AUX_CONTROL (AuxTrFirst = AUX1)
	auto &s = gRetimer[ch];
	bool did = false;
	if (s.dpmf) {
		s.dpmf = false;
		did = true;
		retimerWrite(ch, ctl, 0x06, 0x70, 0x87);
		if (s.lanes == 4)
			retimer4Lane(ch, ctl);
	}
	if (s.intercept) {
		s.intercept = false;
		did = true;
		for (int i = 0; i < 10 && !retimerWrite(ch, ctl, 0x55, 0x63, 0x6e); i++)
			retimerWrite(ch, ctl, 0x55, 0x63, 0x00);
	}
	if (s.eq3) {
		s.eq3 = false;
		did = true;
		retimerWrite(ch, ctl, 0x55, 0x63, 0x68);
	}
	if ((req[0] >> 4) == 8 && n > 4) {	// native write
		uint32_t addr = (req[0] & 0xfu) << 16 | req[1] << 8 | req[2], len = n - 4;
		const uint8_t *d = req + 4;
		for (uint32_t i = 0; i < len; i++) {  // lane set bytes 0x103-0x106 (also in 0x102 bursts)
			uint32_t a = addr + i;
			if (a >= 0x103 && a <= 0x106)
				s.set[a - 0x103] = d[i];
			if (a == 0x101)
				s.lanes = d[i] & 0x1f;
		}
		if (addr == 0x107) {
			did = true;
			s.training = true;
			s.eqPre = false;
			retimerDpcd(ch, ctl, 0x108, 1);
			retimerWrite(ch, ctl, 0x50, 0x63, 0xff);
			retimerWrite(ch, ctl, 0x51, 0x63, 0x00);
			retimerWrite(ch, ctl, 0x52, 0x63, 0x00);
			retimerWrite(ch, ctl, 0x55, 0x63, 0x00);
		} else if (addr == 0x100) {
			did = true;
			retimerDpcd(ch, ctl, 0x100, d[0] == 0x06 ? 0x0a : 0x06);
			s.dpmf = true;
		} else if (addr == 0x102 && (d[0] & 0xf) == 1) {
			s.intercept = true;
		} else if (addr == 0x102 && (d[0] & 0xf)) {
			did = true;
			if (!s.eqPre) {	 // retimerPattern didn't see DAL's TPS2 PHY switch
				retimerWrite(ch, ctl, 0x55, 0x63, 0x2e);
				retimerWrite(ch, ctl, 0x55, 0x63, 0x01);
			}
			s.eqPre = false;
			retimerVsPe(ch, ctl);
			s.eq3 = true;
		} else if (addr == 0x102) {	 // training pattern off = training over
			s.training = s.eqPre = false;
		} else if (addr >= 0x103 && addr <= 0x106) {
			did = true;
			retimerVsPe(ch, ctl);
		}
	}
	if (!did)
		return;
	// put DAL's request back (our transfers reused AUX_SW_DATA), DONE acked so DAL waits for its own reply
	const uint32_t intCtl = ctl + 3, swStatus = ctl + 4, swData = ctl + 6;
	mmioWrite(intCtl, mmioRead(intCtl) | 2);
	for (int i = 0; i < 100 && (mmioRead(swStatus) & 1); i++)
		IODelay(10);
	uint32_t base = mmioRead(swData) & ~(AuxIndexWr | AuxIndex | AuxDataMask | AuxRead);
	mmioWrite(swData, base | AuxIndexWr | uint32_t(req[0]) << 8);
	for (uint32_t i = 1; i < n; i++)
		mmioWrite(swData, base | uint32_t(req[i]) << 8);
}

}  // namespace

// All of the first nl lanes CR + EQ + symbol locked and interlane aligned (DPCD 202-204).
bool lanesOk(const uint8_t *st, uint32_t nl, uint8_t bits) {
	for (uint32_t i = 0; i < nl; i++)
		if (((st[i / 2] >> (4 * (i & 1))) & bits) != bits)
			return false;
	return bits != 7 || (st[2] & 1);
}

void dp0Pattern(uint32_t pat) {
	mmioWrite(Dp0TrainPat, pat);
	mmioWrite(Dp0LinkCntl, mmioRead(Dp0LinkCntl) & ~0x10u);	   // DP_LINK_TRAINING_COMPLETE
	mmioWrite(Dp0DphyCntl, mmioRead(Dp0DphyCntl) & ~0x10000u);  // DPHY_BYPASS
	mmioWrite(Dp0PrbsCntl, mmioRead(Dp0PrbsCntl) & ~1u);		   // DPHY_PRBS_EN
}

// Host test (scripts/edp-train.py): CR locked on try 2 with the sink's requested levels written to the
// sink only (the PHY keeps DAL's levels), EQ on try 1.
bool edpTrain(uint8_t bw, uint8_t lanes, uint32_t nl, uint32_t &crTries, uint32_t &eqTries, uint8_t *st) {
	dpcdWrite(0x600, (const uint8_t[]){1});  // SET_POWER D0
	IODelay(2000);
	dpcdWrite(0x100, (const uint8_t[]){bw, lanes});
	dpcdWrite(0x108, (const uint8_t[]){1});  // 8b/10b
	dp0Pattern(0);			// TPS1
	uint8_t set[4] = {};
	bool ok = false;
	for (crTries = 1; crTries <= 5 && !ok; crTries++) {
		dpcdWrite(0x102, (const uint8_t[]){0x21, set[0], set[1], set[2], set[3]});
		IODelay(1000);
		if (dpcdRead(0x202, st, 6) != 6)
			break;
		ok = lanesOk(st, nl, 1);
		uint32_t adj = st[4] | st[5] << 8;
		for (uint32_t i = 0; i < 4; i++)
			set[i] = ((adj >> (4 * i)) & 3) | (((adj >> (4 * i + 2)) & 3) << 3);
	}
	crTries--;
	bool eq = false;
	if (ok) {
		dp0Pattern(1);  // TPS2
		for (eqTries = 1; eqTries <= 5 && !eq; eqTries++) {
			dpcdWrite(0x102, (const uint8_t[]){0x22, set[0], set[1], set[2], set[3]});
			IOSleep(20);
			if (dpcdRead(0x202, st, 6) != 6)
				break;
			eq = lanesOk(st, nl, 7);
			uint32_t adj = st[4] | st[5] << 8;
			for (uint32_t i = 0; i < 4; i++)
				set[i] = ((adj >> (4 * i)) & 3) | (((adj >> (4 * i + 2)) & 3) << 3);
		}
		eqTries--;
	}
	dpcdWrite(0x102, (const uint8_t[]){0});
	mmioWrite(Dp0LinkCntl, mmioRead(Dp0LinkCntl) | 0x10u);  // back to video
	return eq;
}

// One check; with gAuxLock held and AUX0 acquired.
void edpLinkCheck() {
	static uint8_t goodBw, goodLanes;
	static uint32_t fails, retrains, logged;
	static uint64_t nextTryUs;
	uint32_t nl = (mmioRead(Dp0Config) & 3) + 1;
	uint8_t st[6] = {}, cfg[2] = {}, pwr = 0;
	if (int r = dpcdRead(0x202, st, 3); r != 3) {
		static uint32_t auxFails;
		uint32_t sw = mmioRead(Aux0SwStatus);
		bool dead = !(mmioRead(BlPwmPeriod) & 0xffff);
		if (auxFails++ < 10)
			LOG("edplink: DPCD 202 read failed (%d, AUX_SW_STATUS %x), PWRSEQ0 %s", r, sw, dead ? "dead" : "alive");
		// auto BM 10-27: after a real S3 PWRSEQ0 stayed dead past the last backlight set (the only revive
		// caller), so DIGON/panel VDD never came back: HPD low (AUX_SW_RX_HPD_DISCON, bit 9) -> panel dark.
		// The VM revived it ~1 s after wake from a backlight set; here keep trying every check. A good revive
		// restores DIGON and kicks a retrain. -rmbnoauxrevive: off.
		static int noAuxRevive = -1;
		if (noAuxRevive < 0)
			noAuxRevive = checkKernelArgument("-rmbnoauxrevive");
		if (!noAuxRevive && (sw & 0x200) && dead)
			revivePwrseq0(0);
		return;
	}
	if (lanesOk(st, nl, 7)) {
		if (!goodBw && dpcdRead(0x100, cfg, 2) == 2 && cfg[0] && (cfg[1] & 0x1f) == nl) {
			goodBw = cfg[0];
			goodLanes = cfg[1];
			LOG("edplink: watching eDP link, sink bw %x lanes %x status %02x %02x %02x", goodBw, goodLanes, st[0], st[1], st[2]);
		}
		fails = 0;
		return;
	}
	uint64_t now = nowUs();
	if (now < nextTryUs)
		return;
	dpcdRead(0x100, cfg, 2);
	dpcdRead(0x600, &pwr, 1);
	uint8_t bw = goodBw, lanes = goodLanes;
	if (!bw) {
		uint8_t caps[2] = {};
		dpcdRead(0x001, caps, 2);
		bw = caps[0];
		lanes = uint8_t(nl | (caps[1] & 0x80));
	}
	uint8_t before[3] = {st[0], st[1], st[2]};
	uint32_t cr = 0, eq = 0;
	bool ok = bw && edpTrain(bw, lanes, nl, cr, eq, st);
	retrains++;
	fails = ok ? 0 : fails + 1;
	nextTryUs = now + (fails >= 3 ? 30000000 : 0);  // keep failing -> every 30 s
	if (logged++ < 40)
		LOG("edplink: lost (202 %02x %02x %02x, sink 100 %02x %02x, 600 %02x) -> retrain #%u bw %x lanes %x: CR tries %u EQ "
			"tries %u, now %02x %02x %02x %s",
			before[0], before[1], before[2], cfg[0], cfg[1], pwr, retrains, bw, lanes, cr, eq, st[0], st[1], st[2],
			ok ? "OK" : "FAILED");
}

void edpLinkWatch() {
	for (;;) {
		for (int i = 0; i < 20 && !gEdpLinkKick; i++)
			IOSleep(100);
		gEdpLinkKick = false;
		if (gEdpLinkPause || !mmioAvailable())
			continue;
		if (!(mmioRead(Otg0Control) & 1) || !(mmioRead(Dp0VidStream) & 1))
			continue;  // eDP off
		vramCrcTrack();
		// auto-1024-0546: after a wake DAL left DP_LINK_TRAINING_COMPLETE clear with the stream on and the sink
		// reset -> the old gate on it skipped every check (panel dark). DAL training is AUX traffic, so with
		// the bit clear just want a longer DAL AUX quiet time.
		bool trained = mmioRead(Dp0LinkCntl) & 0x10;
		IOLockLock(gAuxLock);
		uint32_t arb = mmioRead(Aux0Arb);
		if (nowUs() - gAuxDalUs >= (trained ? 200000 : 1000000) && ((arb >> 2) & 3) != 2 && (mmioRead(Aux0Control) & 1)) {
			static bool loggedUntrained;
			if (!trained && !loggedUntrained) {
				loggedUntrained = true;
				LOG("edplink: DP0 TRAINING_COMPLETE clear with stream on (LINK_CNTL %x) -> checking sink anyway", mmioRead(Dp0LinkCntl));
			}
			mmioWrite(Aux0Arb, arb | 0x10000u);  // AUX_SW_USE_AUX_REG_REQ
			if (((mmioRead(Aux0Arb) >> 2) & 3) == 1)
				edpLinkCheck();
			mmioWrite(Aux0Arb, (mmioRead(Aux0Arb) & ~0x10000u) | 0x20000u);  // AUX_SW_DONE_USING_AUX_REG
		}
		IOLockUnlock(gAuxLock);
	}
}

void edpLinkWatchStart() {
	if (gAuxLock || checkKernelArgument("-rmbnolinkwatch"))
		return;
	gAuxLock = IOLockAlloc();
	thread_t t;
	if (kernel_thread_start([](void *, wait_result_t) { edpLinkWatch(); }, nullptr, &t) == KERN_SUCCESS)
		thread_deallocate(t);
	LOG("edplink: watchdog started");
}

// After a PWRSEQ0 revive the panel had lost VDD: check the link now.
void panelRetrain() { gEdpLinkKick = true; }

namespace {

// WindowServer waits up to 60 s in GPUWranglerWaitForPublish until the GPU has its AGDC nub
// (AmdAgdcServices). AMD creates it in AmdRadeonController::powerUp (createAgdc), which only runs on
// the first IOFramebuffer::open. With the svga fb ignored (ignore-ndrv) nothing opens the AMD fb
// before WindowServer, which is the one waiting: auto-1017-2146 WS timed out at 78 s, AGDC came at
// 87 s, panel + login only after that. Open framebuffer 0 ourselves once the accelerator is up, as
// WindowServer did at ~26 s while it still had the svga display (`-rmbnoopen` = off).
// AMDRadeonX6000_AmdRadeonFramebuffer::open(), by symbol (moves between macOS builds). Its
// IOFramebuffer::open() vtable slot (303 on 15.0) is found by scanning, in case IOGraphics grew.
mach_vm_address_t gFbOpen;
constexpr size_t FbOpenSlot = 303, FbOpenSlotMin = 200, FbOpenSlotMax = 420;

void earlyOpen(void *, wait_result_t) {
	constexpr uint64_t Timeout = 120ULL * 1000 * 1000 * 1000;
	auto matching = IOService::serviceMatching("AMDRadeonX6000_AMDNavi23GraphicsAccelerator");
	auto accel = matching ? IOService::waitForMatchingService(matching, Timeout) : nullptr;
	OSSafeReleaseNULL(matching);
	if (!accel) {
		LOG("open: no accelerator, not opening fb");
		return;
	}
	accel->release();
	IOSleep(1000);
	IOService *fb0 = nullptr;
	matching = IOService::serviceMatching("AMDRadeonX6000_AmdRadeonFramebuffer");
	auto iter = matching ? IOService::getMatchingServices(matching) : nullptr;
	OSSafeReleaseNULL(matching);
	while (auto svc = iter ? OSDynamicCast(IOService, iter->getNextObject()) : nullptr) {
		auto loc = svc->getLocation();
		if (loc && !strcmp(loc, "0")) {
			fb0 = svc;
			fb0->retain();
			break;
		}
	}
	OSSafeReleaseNULL(iter);
	if (!fb0) {
		LOG("open: framebuffer 0 not found");
		return;
	}
	auto vt = *reinterpret_cast<mach_vm_address_t **>(fb0);
	size_t slot = 0;
	for (size_t i = FbOpenSlotMin; gFbOpen && i <= FbOpenSlotMax && !slot; i++)
		if (vt[i] == gFbOpen)
			slot = i;
	if (!slot) {
		LOG("open: framebuffer open %llx not in vtable slots %zu-%zu (slot %zu = %llx), not opening", gFbOpen,
		    FbOpenSlotMin, FbOpenSlotMax, FbOpenSlot, vt[FbOpenSlot]);
	} else {
		LOG("open: opening framebuffer 0 before WindowServer (vtable slot %zu)", slot);
		safeModesLog();
		diskLogSync(300);
		auto r = reinterpret_cast<IOReturn (*)(IOService *)>(vt[slot])(fb0);
		LOG("open: framebuffer 0 open = %x", r);
		diskLogSync(300);
	}
	fb0->release();
}

// Hardware video (VCN) hangs the whole GPU: Rembrandt's VCN is power gated (our SMU shim ignores
// PowerPlay's power-up request) and Navi's MMHUB 2.0 VM regs (MMVM_CONTEXT2_*, INVALIDATE_ENG6) are
// other regs on MMHUB 2.3, so the VMPT job's invalidate-ack poll never ends -> SDMA0_PAGE hang ->
// resetHardware -> host death (App Store videos auto-1024-1711/1332, AirPlay 1238). Hide the codec
// properties VideoToolbox looks for so it decodes/encodes in software (`-rmbvcn` = keep them).
bool isVideoKey(const char *k) {
	return !strncmp(k, "IOGVA", 5) || !strcmp(k, "IOVARendererID") || !strcmp(k, "IOVARendererSubID") ||
	       !strcmp(k, "IODVDBundleName");
}

unsigned stripVideoProps(IORegistryEntry *accel) {
	unsigned n = 0;
	auto props = accel->dictionaryWithProperties();
	auto iter = props ? OSCollectionIterator::withCollection(props) : nullptr;
	while (auto key = iter ? OSDynamicCast(OSSymbol, iter->getNextObject()) : nullptr) {
		if (isVideoKey(key->getCStringNoCopy())) {
			accel->removeProperty(key);
			n++;
		}
	}
	OSSafeReleaseNULL(iter);
	OSSafeReleaseNULL(props);
	return n;
}

void noVideoEngine(void *, wait_result_t) {
	constexpr uint64_t Timeout = 120ULL * 1000 * 1000 * 1000;
	auto matching = IOService::serviceMatching("AMDRadeonX6000_AMDNavi23GraphicsAccelerator");
	auto accel = matching ? IOService::waitForMatchingService(matching, Timeout) : nullptr;
	OSSafeReleaseNULL(matching);
	if (!accel) {
		LOG("novcn: no accelerator");
		return;
	}
	LOG("novcn: hid %u hardware video properties (VideoToolbox uses software codecs)", stripVideoProps(accel));
	// The driver may publish more at runtime (engine powerUp); keep them off for 3 min.
	for (int i = 0; i < 180; i++) {
		IOSleep(1000);
		if (auto n = stripVideoProps(accel))
			LOG("novcn: hid %u more video properties at +%d s", n, i + 1);
	}
	accel->release();
}

// Brightness: AMD's fb has no 'brgt' display parameter ('parm' = 'pscn', an unused 0 slot, then
// IOFramebuffer's list), so AppleBacklightDisplay got no slider and DAL never sent ABM SET_BACKLIGHT
// (auto-1021-1459). For the panel (fb@0) put 'brgt' in the 0 slot and serve it from BL_PWM
// (`-rmbnobrgt` = off).
constexpr uint32_t AttrBrgt = 'brgt', AttrParm = 'parm';
constexpr uint32_t BrgtMax = 1024;
using GetAttrFn = IOReturn (*)(IOService *, int32_t, uint32_t, uintptr_t *);
using SetAttrFn = IOReturn (*)(IOService *, int32_t, uint32_t, uintptr_t);
mach_vm_address_t orgGetAttr, orgSetAttr;
uint32_t gBrgt = ~0u;

bool isPanelFb(IOService *fb) {
	static IOService *panel;
	if (panel)
		return fb == panel;
	auto loc = fb->getLocation();
	if (loc && !strcmp(loc, "0")) {
		panel = fb;
		return true;
	}
	return false;
}

uint32_t currentBrightness() {
	if (gBrgt <= BrgtMax)
		return gBrgt;
	uint32_t per = mmioRead(BlPwmPeriod), bits = per >> 16 & 0x1f;
	if (!bits || bits > 16)
		bits = 16;
	uint32_t period = per & ((1u << bits) - 1);
	if (!period)
		return BrgtMax;
	uint32_t active = (mmioRead(BlPwmCntl) & 0xffff) >> (16 - bits);
	uint32_t v = ((uint64_t)active * BrgtMax + period / 2) / period;
	return v > BrgtMax ? BrgtMax : v;
}

// AppleBacklight's AppleIntelPanelA (under PNLF) only publishes "brightness"/"linear-brightness"
// (what DisplayServices, the Control Center slider and the F14/F15 keys use) if the fb answers
// getAttributeForConnection(0, 'bklt') = {current, min, max}; it then sets the raw level with
// setAttributeForConnection(0, 'bklt', v) (AppleBacklight 180.11 setDisplay/doIntegerSet).
constexpr uint32_t AttrBklt = 'bklt';
constexpr uint32_t BkltMax = 0xffff;

// USB-C DP-alt (link2) is detected with EDID but never becomes a display (no FB>=1 mode validation).
// Trace each fb's display path (fb+0x81c8: link count +0xd0, link index bytes +0xec + i*0x190,
// connected byte +0x719 = the 'enab' answer) and its getMyLink(0) link (+0x18 index, +0x1c connector
// id, +0x54 connected, +0x58 signal), on every 'enab' change and around connectionChange (`fbpath:`).
constexpr uint32_t AttrEnab = 'enab';
constexpr size_t FbPathOff = 0x81c8;
mach_vm_address_t gGetMyLink, orgConnChange;

void logFbPath(IOService *fb, const char *why) {
	static uint32_t logged;
	if (logged++ >= 160)
		return;
	auto loc = fb->getLocation();
	auto path = *reinterpret_cast<uint8_t **>(reinterpret_cast<uint8_t *>(fb) + FbPathOff);
	if (!path) {
		LOG("fbpath: FB:%s %s: no display path", loc ? loc : "?", why);
		return;
	}
	uint32_t n = *reinterpret_cast<uint32_t *>(path + 0xd0);
	char links[32] = "";
	for (uint32_t i = 0, o = 0; i < n && i < 4; i++)
		o += snprintf(links + o, sizeof(links) - o, " %u", path[0xec + i * 0x190]);
	auto link = gGetMyLink ? reinterpret_cast<uint8_t *>(
		reinterpret_cast<Fn6>(gGetMyLink)(reinterpret_cast<uint64_t>(fb), 0, 0, 0, 0, 0)) : nullptr;
	if (!link) {
		LOG("fbpath: FB:%s %s: path %u links [%s] connected %u, no link", loc ? loc : "?", why, n, links, path[0x719]);
		return;
	}
	LOG("fbpath: FB:%s %s: path %u links [%s] connected %u; link idx %u conn-id %x connected %u signal %x",
		loc ? loc : "?", why, n, links, path[0x719], *reinterpret_cast<uint32_t *>(link + 0x18),
		*reinterpret_cast<uint32_t *>(link + 0x1c), link[0x54], *reinterpret_cast<uint32_t *>(link + 0x58));
}

uint64_t wrapConnChange(uint64_t fb, uint64_t b, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	logFbPath(reinterpret_cast<IOService *>(fb), "connectionChange >>");
	auto r = reinterpret_cast<Fn6>(orgConnChange)(fb, b, c, d, e, f);
	logFbPath(reinterpret_cast<IOService *>(fb), "connectionChange <<");
	return r;
}

// USB-C link2: displaypolicyd spins (~2000 wakes/s) and never gives link2 an fb. Trace what it asks the
// AMD AGDC services (`agdc:`): each new (cmd, result, input) combination with in/out bytes, per-cmd
// counts every 5 s while they change, and the inner config-entry validation / DP link commit results.
mach_vm_address_t orgAgdcVendor, orgAgdcValidate, orgAgdcLinkCommit;
constexpr uint32_t AgdcCmdSlots = 64;
struct AgdcCount {
	uint32_t cmd, n, fails, lastRet;
} gAgdcCount[AgdcCmdSlots];
uint32_t gAgdcSeen[256], gAgdcSeenN, gAgdcLines;
IOSimpleLock *gAgdcLock;

void agdcHex(char *out, size_t outSize, const void *p, size_t n) {
	out[0] = 0;
	if (!p)
		return;
	auto b = static_cast<const uint8_t *>(p);
	for (size_t i = 0, o = 0; i < n && o + 3 < outSize; i++)
		o += snprintf(out + o, outSize - o, (i && !(i % 4)) ? " %02x" : "%02x", b[i]);
}

uint32_t agdcHash(uint32_t cmd, uint32_t ret, const void *p, size_t n) {
	uint32_t h = 2166136261u ^ cmd ^ (ret * 16777619u);
	auto b = static_cast<const uint8_t *>(p);
	for (size_t i = 0; b && i < n; i++)
		h = (h ^ b[i]) * 16777619u;
	return h;
}

uint64_t wrapAgdcVendor(uint64_t self, uint64_t cmd, uint64_t in, uint64_t inSize, uint64_t out, uint64_t outSize,
	uint64_t args) {
	using Fn7 = uint64_t (*)(uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t, uint64_t);
	uint8_t inCopy[64] {};
	size_t inN = in ? (inSize < sizeof(inCopy) ? inSize : sizeof(inCopy)) : 0;
	if (inN)
		memcpy(inCopy, reinterpret_cast<void *>(in), inN);
	auto r = reinterpret_cast<Fn7>(orgAgdcVendor)(self, cmd, in, inSize, out, outSize, args);
	uint32_t c = static_cast<uint32_t>(cmd), ret = static_cast<uint32_t>(r);
	auto h = agdcHash(c, ret, inCopy, inN);
	bool fresh = false;
	IOSimpleLockLock(gAgdcLock);
	for (uint32_t i = 0; i < AgdcCmdSlots; i++) {
		auto &e = gAgdcCount[i];
		if (e.n && e.cmd != c)
			continue;
		e.cmd = c;
		e.n++;
		e.fails += ret != 0;
		e.lastRet = ret;
		break;
	}
	uint32_t i = 0;
	while (i < gAgdcSeenN && gAgdcSeen[i] != h)
		i++;
	if (i == gAgdcSeenN && gAgdcSeenN < 256 && gAgdcLines < 300) {
		gAgdcSeen[gAgdcSeenN++] = h;
		gAgdcLines++;
		fresh = true;
	}
	IOSimpleLockUnlock(gAgdcLock);
	if (fresh) {
		size_t outN = 0;
		if (out && outSize)
			outN = *reinterpret_cast<uint64_t *>(outSize) < 64 ? *reinterpret_cast<uint64_t *>(outSize) : 64;
		char hin[200], hout[200];
		agdcHex(hin, sizeof(hin), inCopy, inN);
		agdcHex(hout, sizeof(hout), out ? reinterpret_cast<void *>(out) : nullptr, outN);
		LOG("agdc: cmd %x ret %x in %llu [%s] out %zu [%s]", c, ret, inSize, hin, outN, hout);
	}
	return r;
}

uint64_t wrapAgdcValidate(uint64_t self, uint64_t entry, uint64_t c, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgAgdcValidate)(self, entry, c, d, e, f);
	static uint32_t logged, lastHash;
	if (entry) {
		auto h = agdcHash(0x10000, static_cast<uint32_t>(r), reinterpret_cast<void *>(entry), 0xcc);
		if (h != lastHash && logged++ < 60) {
			lastHash = h;
			char hx[400];
			agdcHex(hx, sizeof(hx), reinterpret_cast<void *>(entry), 0x60);
			LOG("agdc: validateConfigurationEntry ret %x: %s", static_cast<uint32_t>(r), hx);
		}
	}
	return r;
}

uint64_t wrapAgdcLinkCommit(uint64_t self, uint64_t link, uint64_t cfg, uint64_t d, uint64_t e, uint64_t f) {
	auto r = reinterpret_cast<Fn6>(orgAgdcLinkCommit)(self, link, cfg, d, e, f);
	static uint32_t logged;
	if (logged++ < 60) {
		char hx[200];
		agdcHex(hx, sizeof(hx), cfg ? reinterpret_cast<void *>(cfg) : nullptr, 0x30);
		LOG("agdc: commitConfigurationForLink link %u ret %x: %s", static_cast<uint32_t>(link),
			static_cast<uint32_t>(r), hx);
	}
	return r;
}

// presdiag: AmdFbPresenter frame pipeline counters (internal panel at 0.5 fps while a
// monitor runs on the 5070 Ti = FB:0 handleStuckQueue every ~2 s). Normal path:
// enqueueTransactions (+0xd8 outstanding) -> transactionVUpdateHandler applies (+0xe0)
// -> transactionVBlankHandler retires (dequeue when +0xe0 != 0). +0xa0 = FB index,
// +0xc0 = stuck poll counter (121 = forced drop).
mach_vm_address_t orgPresVbl, orgPresVupd, orgPresEnq;
constexpr uint32_t PresMax = 6;
struct PresStat {
	uint64_t pres;
	uint32_t vbl, vblRetire, vupd, vupdApplied, enq;
	uint64_t lastVbl, gapVbl, lastVupd, gapVupd, durVbl, durVupd, durEnq;
};
PresStat gPres[PresMax];
const OSMetaClass *gPresMeta;

PresStat *presStat(uint64_t p) {
	if (!p || !gPresMeta || reinterpret_cast<OSObject *>(p)->getMetaClass() != gPresMeta)
		return nullptr;
	uint8_t i = *reinterpret_cast<volatile uint8_t *>(p + 0xa0);
	if (i >= PresMax)
		return nullptr;
	gPres[i].pres = p;
	return &gPres[i];
}

uint64_t presQ(uint64_t p, uint32_t off) {
	return *reinterpret_cast<volatile uint64_t *>(p + off);
}

void wrapPresVbl(uint64_t owner, uint64_t arg) {
	auto s = presStat(owner);
	uint64_t t0 = nowUs();
	uint64_t pending = s ? presQ(owner, 0xe0) : 0;
	reinterpret_cast<void (*)(uint64_t, uint64_t)>(orgPresVbl)(owner, arg);
	if (!s)
		return;
	uint64_t t1 = nowUs();
	s->vbl++;
	if (pending && !presQ(owner, 0xe0))
		s->vblRetire++;
	if (s->lastVbl && t0 - s->lastVbl > s->gapVbl)
		s->gapVbl = t0 - s->lastVbl;
	s->lastVbl = t0;
	if (t1 - t0 > s->durVbl)
		s->durVbl = t1 - t0;
}

void wrapPresVupd(uint64_t owner, uint64_t arg) {
	auto s = presStat(owner);
	uint64_t t0 = nowUs();
	uint64_t before = s ? presQ(owner, 0xe0) : 0;
	reinterpret_cast<void (*)(uint64_t, uint64_t)>(orgPresVupd)(owner, arg);
	if (!s)
		return;
	uint64_t t1 = nowUs();
	s->vupd++;
	if (!before && presQ(owner, 0xe0))
		s->vupdApplied++;
	if (s->lastVupd && t0 - s->lastVupd > s->gapVupd)
		s->gapVupd = t0 - s->lastVupd;
	s->lastVupd = t0;
	if (t1 - t0 > s->durVupd)
		s->durVupd = t1 - t0;
}

uint64_t wrapPresEnq(uint64_t self, uint64_t mask) {
	auto s = presStat(self);
	uint64_t t0 = nowUs();
	auto r = reinterpret_cast<uint64_t (*)(uint64_t, uint64_t)>(orgPresEnq)(self, mask);
	if (s) {
		s->enq++;
		uint64_t d = nowUs() - t0;
		if (d > s->durEnq)
			s->durEnq = d;
	}
	return r;
}

// wsrv diag (10-31): FB0 vbl/vupd handlers never ran once a monitor was on the 5070 Ti. They are
// only registered by enableTransactions, which runs from setAttribute('wsrv') with
// kIOWSAA_Transactional (0x10). Log every wsrv, enableTransactions result + registration refs
// (+0x158 vbl 'vblx', +0x160 vupd 'vbl '/'vsnc'), setInterruptState calls.
mach_vm_address_t orgFbSetAttr, orgPresEnable, orgFbSetIntState, orgSetOutPwr;
uint32_t (*gFbSetPipeIntState)(uint64_t, bool);
uint32_t gWsrvLines, gIntStateLines, gFbOtherLines;
bool gPresSelfEnabled[PresMax];

static char fourccChar(uint32_t v, int shift) {
	char c = static_cast<char>((v >> shift) & 0xff);
	return (c >= 32 && c < 127) ? c : '.';
}

uint32_t wrapFbSetAttr(uint64_t fb, uint32_t attr, uint64_t val) {
	auto r = reinterpret_cast<uint32_t (*)(uint64_t, uint32_t, uint64_t)>(orgFbSetAttr)(fb, attr, val);
	if (attr == 0x77737276 && gWsrvLines < 200) {  // 'wsrv'
		gWsrvLines++;
		uint64_t pres = *reinterpret_cast<volatile uint64_t *>(fb + 0x8a28);
		LOG("presdiag: FB ctl %u setAttribute wsrv %llx (state %llu%s%s) -> %x; presenter %llx vblreg %llx vupdreg %llx",
		    *reinterpret_cast<volatile uint8_t *>(fb + 0x1e0), val, val & 0xf, (val & 0x10) ? " Transactional" : "",
		    (val & 0x400) ? " NonConsole" : "", r, pres, pres ? presQ(pres, 0x158) : 0, pres ? presQ(pres, 0x160) : 0);
	} else if (attr != 0x77737276 && gFbOtherLines < 200) {
		gFbOtherLines++;
		LOG("bl: FB ctl %u setAttribute '%c%c%c%c' (%x) val %llx -> %x",
		    *reinterpret_cast<volatile uint8_t *>(fb + 0x1e0), fourccChar(attr, 24), fourccChar(attr, 16),
		    fourccChar(attr, 8), fourccChar(attr, 0), attr, val, r);
	}
	return r;
}

uint32_t wrapSetOutPwr(uint64_t fb, uint32_t state) {
	uint8_t ctl = *reinterpret_cast<volatile uint8_t *>(fb + 0x1e0);
	static uint32_t last[8] = {~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u, ~0u};
	auto r = reinterpret_cast<uint32_t (*)(uint64_t, uint32_t)>(orgSetOutPwr)(fb, state);
	if (ctl < 8 && last[ctl] != state) {
		last[ctl] = state;
		LOG("bl: FB ctl %u setOutputPowerState(%u) -> %x", ctl, state, r);
	}
	return r;
}

uint32_t wrapPresEnable(uint64_t pres) {
	auto r = reinterpret_cast<uint32_t (*)(uint64_t)>(orgPresEnable)(pres);
	LOG("presdiag: FB%u enableTransactions -> %x, vblreg %llx vupdreg %llx flags100 %x",
	    *reinterpret_cast<volatile uint8_t *>(pres + 0xa0), r, presQ(pres, 0x158), presQ(pres, 0x160),
	    *reinterpret_cast<volatile uint32_t *>(pres + 0x100));
	return r;
}

uint32_t wrapFbSetIntState(uint64_t fb, uint64_t ref, uint32_t state) {
	auto r = reinterpret_cast<uint32_t (*)(uint64_t, uint64_t, uint32_t)>(orgFbSetIntState)(fb, ref, state);
	if (gIntStateLines < 100) {
		gIntStateLines++;
		LOG("presdiag: FB ctl %u setInterruptState ref %llx state %u -> %x",
		    *reinterpret_cast<volatile uint8_t *>(fb + 0x1e0), ref, state, r);
	}
	return r;
}

void presIhLog() {
	static uint32_t lastC[32], lastS[256];
	char buf[400];
	size_t o = 0;
	for (uint32_t i = 0; i < 256 && o < sizeof(buf) - 16; i++) {
		uint32_t v = gIhDceSrc[i];
		if (v != lastS[i])
			o += snprintf(buf + o, sizeof(buf) - o, " %02x:%u", i, v - lastS[i]);
		lastS[i] = v;
	}
	char cbuf[300];
	size_t co = 0;
	for (uint32_t i = 0; i < 32 && co < sizeof(cbuf) - 16; i++) {
		uint32_t v = gIhClient[i];
		if (v != lastC[i])
			co += snprintf(cbuf + co, sizeof(cbuf) - co, " c%u:%u", i, v - lastC[i]);
		lastC[i] = v;
	}
	buf[o] = cbuf[co] = 0;
	LOG("presdiag: IH 5s: clients%s; DCE src%s", co ? cbuf : " none", o ? buf : " none");
}

// Fix attempt (same problem): FB has queued transactions but WS never armed its handlers ->
// arm them ourselves once (enableTransactions + setPipeInterruptState(1), like setAttribute
// 'wsrv'|Transactional does). `-rmbnopresenable` off.
void presSelfEnable(uint32_t i, const PresStat &s, uint32_t &quiet) {
	if (gPresSelfEnabled[i] || !orgPresEnable || checkKernelArgument("-rmbnopresenable"))
		return;
	if (!presQ(s.pres, 0xd8) || presQ(s.pres, 0x158)) {
		quiet = 0;
		return;
	}
	if (++quiet < 3)  // 15 s with frames queued and no vbl handler registered
		return;
	gPresSelfEnabled[i] = true;
	uint64_t fb = presQ(s.pres, 0x1650);
	LOG("presdiag: FB%u frames queued but vbl handler never registered (WS sent no Transactional wsrv) -> enabling ourselves, fb %llx",
	    i, fb);
	diskLogSync(1000);
	uint32_t r = reinterpret_cast<uint32_t (*)(uint64_t)>(orgPresEnable)(s.pres);
	uint32_t r2 = 0xffffffff;
	if (!r && fb && gFbSetPipeIntState)
		r2 = gFbSetPipeIntState(fb, true);
	LOG("presdiag: FB%u self enableTransactions -> %x, setPipeInterruptState -> %x, vblreg %llx vupdreg %llx", i, r, r2,
	    presQ(s.pres, 0x158), presQ(s.pres, 0x160));
}

void presDiagThread(void *, wait_result_t) {
	uint32_t lines = 0;
	PresStat last[PresMax] {};
	uint32_t quiet[PresMax] {};
	while (lines < 3000) {
		IOSleep(5000);
		presIhLog();
		lines++;
		for (uint32_t i = 0; i < PresMax; i++)
			if (gPres[i].pres)
				presSelfEnable(i, gPres[i], quiet[i]);
		for (uint32_t i = 0; i < PresMax; i++) {
			PresStat s = gPres[i];
			if (!s.pres || (s.vbl == last[i].vbl && s.vupd == last[i].vupd && s.enq == last[i].enq))
				continue;
			uint64_t now = nowUs();
			LOG("presdiag: FB%u 5s: enq %u, vupd %u (applied %u, max gap %llu ms, max %llu us), "
			    "vbl %u (retired %u, max gap %llu ms, max %llu us), enq max %llu us; now out %llx applied %llx stuck %u, "
			    "last vbl %llu ms ago, vupd %llu ms ago; vblreg %llx vupdreg %llx",
			    i, s.enq - last[i].enq, s.vupd - last[i].vupd, s.vupdApplied - last[i].vupdApplied,
			    s.gapVupd / 1000, s.durVupd, s.vbl - last[i].vbl, s.vblRetire - last[i].vblRetire,
			    s.gapVbl / 1000, s.durVbl, s.durEnq, presQ(s.pres, 0xd8), presQ(s.pres, 0xe0),
			    *reinterpret_cast<volatile uint32_t *>(s.pres + 0xc0),
			    s.lastVbl ? (now - s.lastVbl) / 1000 : 0, s.lastVupd ? (now - s.lastVupd) / 1000 : 0,
			    presQ(s.pres, 0x158), presQ(s.pres, 0x160));
			last[i] = s;
			gPres[i].gapVbl = gPres[i].gapVupd = gPres[i].durVbl = gPres[i].durVupd = gPres[i].durEnq = 0;
			lines++;
		}
	}
}

void agdcCountThread(void *, wait_result_t) {
	uint32_t lastTotal = 0;
	for (uint32_t t = 0; t < 600; t += 5) {
		IOSleep(5000);
		AgdcCount snap[AgdcCmdSlots];
		IOSimpleLockLock(gAgdcLock);
		memcpy(snap, gAgdcCount, sizeof(snap));
		IOSimpleLockUnlock(gAgdcLock);
		uint32_t total = 0;
		for (auto &e : snap)
			total += e.n;
		if (total == lastTotal)
			continue;
		lastTotal = total;
		char line[400];
		size_t o = 0;
		for (auto &e : snap)
			if (e.n && o + 40 < sizeof(line))
				o += snprintf(line + o, sizeof(line) - o, " %x:%u/%u(%x)", e.cmd, e.n, e.fails, e.lastRet);
		LOG("agdc: counts cmd:calls/fails(last ret)%s", line);
	}
}

IOReturn wrapGetAttr(IOService *fb, int32_t conn, uint32_t attr, uintptr_t *value) {
	if (attr == AttrBklt && conn == 0 && value && isPanelFb(fb)) {
		value[0] = currentBrightness() * BkltMax / BrgtMax;
		value[1] = 0;
		value[2] = BkltMax;
		static uint32_t logged;
		if (logged++ < 8)
			LOG("bl: bklt get -> %lu of %u", value[0], BkltMax);
		return kIOReturnSuccess;
	}
	if (attr == AttrBrgt && conn == 0 && value && isPanelFb(fb)) {
		value[0] = currentBrightness();
		value[1] = 0;
		value[2] = BrgtMax;
		return kIOReturnSuccess;
	}
	auto r = reinterpret_cast<GetAttrFn>(orgGetAttr)(fb, conn, attr, value);
	if (attr == AttrEnab && value) {
		static uintptr_t last[8] = {2, 2, 2, 2, 2, 2, 2, 2};
		auto loc = fb->getLocation();
		uint32_t i = loc ? (loc[0] - '0') & 7 : 7;
		if (value[0] != last[i]) {
			last[i] = value[0];
			LOG("fbpath: FB:%s enab = %lu (r %x)", loc ? loc : "?", value[0], r);
			logFbPath(fb, "enab");
		}
	}
	if (attr == AttrParm && conn == 0 && r == kIOReturnSuccess && value && !value[1] && isPanelFb(fb)) {
		value[1] = AttrBrgt;
		static uint32_t logged;
		if (logged++ < 4)
			LOG("bl: panel fb parameters += brgt (now %u of %u)", currentBrightness(), BrgtMax);
	}
	return r;
}

IOReturn wrapSetAttr(IOService *fb, int32_t conn, uint32_t attr, uintptr_t value) {
	if (attr == AttrBklt && conn == 0 && isPanelFb(fb)) {
		if (!gNoBlOff && value == 0) {
			setBacklightOff("bklt=0");
			return kIOReturnSuccess;
		}
		uint32_t v = value > BkltMax ? BkltMax : static_cast<uint32_t>(value);
		gBrgt = (v * BrgtMax + BkltMax / 2) / BkltMax;
		if (gBrgt == 0)
			gBrgt = 1;
		static uint32_t logged;
		static uintptr_t lastVal = ~0ul;
		if (value != lastVal && logged++ < 1000) {
			lastVal = value;
			LOG("bl: bklt set %lu", value);
		}
		if (!gNoBlOff && gInSleepDown) {
			setBacklightOff("bklt-in-sleep");
			return kIOReturnSuccess;
		}
		setBacklight(static_cast<uint32_t>((uint64_t)v * 0x10000 / BkltMax));
		return kIOReturnSuccess;
	}
	if (attr == AttrBrgt && conn == 0 && isPanelFb(fb)) {
		if (!gNoBlOff && value == 0) {
			setBacklightOff("brgt=0");
			return kIOReturnSuccess;
		}
		gBrgt = value > BrgtMax ? BrgtMax : static_cast<uint32_t>(value);
		if (gBrgt == 0)
			gBrgt = 1;
		static uint32_t logged;
		static uintptr_t lastVal = ~0ul;
		if (value != lastVal && logged++ < 1000) {
			lastVal = value;
			LOG("bl: brgt set %lu", value);
		}
		if (!gNoBlOff && gInSleepDown) {
			setBacklightOff("brgt-in-sleep");
			return kIOReturnSuccess;
		}
		setBacklight(static_cast<uint32_t>((uint64_t)gBrgt * 0x10000 / BrgtMax));
		return kIOReturnSuccess;
	}
	auto r = reinterpret_cast<SetAttrFn>(orgSetAttr)(fb, conn, attr, value);
	if (conn == 0 && isPanelFb(fb)) {
		static uint32_t otherLogged, lastAttr;
		static uintptr_t lastOtherVal = ~0ul;
		if ((attr != lastAttr || value != lastOtherVal) && otherLogged++ < 200) {
			lastAttr = attr;
			lastOtherVal = value;
			LOG("bl: conn 0 attr '%c%c%c%c' (%x) = %lx -> %x",
			    fourccChar(attr, 24), fourccChar(attr, 16), fourccChar(attr, 8), fourccChar(attr, 0),
			    attr, value, r);
		}
	}
	return r;
}

// AppleIntelPanel::setDisplay looks the panel up in its personality's "ApplePanels" by
// F<_UID>{P,I,T..}<DisplayProductID> keys. The GPD panel has none, and the "Default" fallback stores
// a NULL panel entry (setObject fails right after ApplePanels was removed) → setDisplay false →
// AppleIntelPanelA publishes only "commit", no "brightness" (auto-1021-1631). Add an F<uid>T<pid>
// table first (`-rmbnopanel` = off). Values are the raw 'bklt' levels sent to wrapSetAttr.
using PanelSetDisplayFn = bool (*)(IOService *, IOService *);
mach_vm_address_t orgPanelSetDisplay;
constexpr size_t PanelUidOff = 0x108;  // AppleIntelPanel _UID field (AppleBacklight 180.11 start)
// Scaled curve starting at ~10% of max (0x375) so notch 1 sits just above the 10% floor.
const uint16_t kPanelCurve[] {0x0059, 0x0064, 0x0071, 0x0080, 0x0092, 0x00a7, 0x00bf, 0x00da, 0x00f9,
                              0x011d, 0x0147, 0x0177, 0x01af, 0x01f0, 0x0242, 0x02b5, 0x0375};

void addPanelEntry(IOService *panel, IOService *display, char *key, size_t keySize) {
	auto pid = OSDynamicCast(OSNumber, display->getProperty("DisplayProductID"));
	if (!pid)
		return;
	uint32_t uid = *reinterpret_cast<uint32_t *>(reinterpret_cast<uint8_t *>(panel) + PanelUidOff);
	snprintf(key, keySize, "F%uT%04x", uid, pid->unsigned32BitValue());
	// Registry-owned collections panic on in-place change ("Trying to change a collection in the
	// registry", auto-1021-1643) → build a copy and set it as the new property.
	auto cur = OSDynamicCast(OSDictionary, panel->getProperty("ApplePanels"));
	if (!cur && panel->getProperty("ApplePanel"))
		return;
	if (cur && cur->getObject(key))
		return;
	auto panels = cur ? OSDictionary::withDictionary(cur, cur->getCount() + 1) : OSDictionary::withCapacity(1);
	if (!panels)
		return;
	constexpr size_t n = arrsize(kPanelCurve);
	uint8_t buf[2 + 2 * n] {0, n};
	for (size_t i = 0; i < n; i++) {
		uint32_t v = kPanelCurve[i] * BkltMax / kPanelCurve[n - 1];
		buf[2 + 2 * i] = v >> 8;
		buf[3 + 2 * i] = v & 0xff;
	}
	// Kept retained forever: setDisplay takes the entry unretained, then removeProperty("ApplePanels")
	// frees our copy (only the registry held it) → setObject("ApplePanel", freed data) panicked
	// (auto-1021-1647). Apple's personality dict is kept alive by the catalogue, ours isn't.
	static OSData *data;
	if (!data)
		data = OSData::withBytes(buf, sizeof(buf));
	if (data) {
		panels->setObject(key, data);
		panel->setProperty("ApplePanels", panels);
	}
	panels->release();
	if (!data)
		return;
	LOG("bl: ApplePanels += %s (%zu levels)", key, n);
}

// CSOT 0e77:1659 only. Probe the conversion curve without touching real
// brightness, dsyp, PWM, AUX or power actions. Opt-in experiment.
static IOService *gProbePanel;
static int gProbeFloor, gProbeLog;
static int gProbeMatched, gProbeHits, gProbeClamped;
static int gProbeLastOrig = -1, gProbeLastUsed = -1, gProbeLastRes = -1;
SYSCTL_INT(_debug, OID_AUTO, rmb_probefloor, CTLFLAG_RW | CTLFLAG_KERN, &gProbeFloor, 0,
	"RembrandtGfx CSOT 0e77:1659 brightness-probe 0->1 floor (0=off, 1=on)");
SYSCTL_INT(_debug, OID_AUTO, rmb_probelog, CTLFLAG_RW | CTLFLAG_KERN, &gProbeLog, 0,
	"RembrandtGfx CSOT 0e77:1659 brightness-probe logging (0=off, 1=on)");
SYSCTL_INT(_debug, OID_AUTO, rmb_blp_matched, CTLFLAG_RD | CTLFLAG_KERN, &gProbeMatched, 0,
	"RembrandtGfx CSOT 0e77:1659 matched (0/1)");
SYSCTL_INT(_debug, OID_AUTO, rmb_blp_hits, CTLFLAG_RD | CTLFLAG_KERN, &gProbeHits, 0,
	"RembrandtGfx brightness-probe val<=1 hit count");
SYSCTL_INT(_debug, OID_AUTO, rmb_blp_clamped, CTLFLAG_RD | CTLFLAG_KERN, &gProbeClamped, 0,
	"RembrandtGfx brightness-probe 0->1 clamp count");
SYSCTL_INT(_debug, OID_AUTO, rmb_blp_last_orig, CTLFLAG_RD | CTLFLAG_KERN, &gProbeLastOrig, 0,
	"RembrandtGfx last brightness-probe original value");
SYSCTL_INT(_debug, OID_AUTO, rmb_blp_last_used, CTLFLAG_RD | CTLFLAG_KERN, &gProbeLastUsed, 0,
	"RembrandtGfx last brightness-probe used value");
SYSCTL_INT(_debug, OID_AUTO, rmb_blp_last_res, CTLFLAG_RD | CTLFLAG_KERN, &gProbeLastRes, 0,
	"RembrandtGfx last brightness-probe return result");

bool wrapPanelSetDisplay(IOService *panel, IOService *display) {
	if (panel && panel == gProbePanel) {
		gProbePanel = nullptr;
		gProbeMatched = 0;
	}
	char key[32] {};
	if (panel && display)
		addPanelEntry(panel, display, key, sizeof(key));
	bool r = reinterpret_cast<PanelSetDisplayFn>(orgPanelSetDisplay)(panel, display);
	if (r && panel && display && (gProbeFloor || gProbeLog)) {
		auto vid = OSDynamicCast(OSNumber, display->getProperty("DisplayVendorID"));
		auto pid = OSDynamicCast(OSNumber, display->getProperty("DisplayProductID"));
		if (vid && pid && vid->unsigned32BitValue() == 0xe77 && pid->unsigned32BitValue() == 0x1659) {
			gProbePanel = panel;
			gProbeMatched = 1;
			LOG("BLP match floor=%u", unsigned(gProbeFloor));
		}
	}
	LOG("bl: AppleIntelPanel::setDisplay %s = %d", key[0] ? key : "(no DisplayProductID)", r);
	return r;
}

using PanelDoIntSetFn = bool (*)(IOService *, OSDictionary *, const OSSymbol *, uint32_t);
mach_vm_address_t orgPanelDoIntSet;

bool wrapPanelDoIntSet(IOService *panel, OSDictionary *params, const OSSymbol *sym, uint32_t val) {
	if (panel && sym) {
		const char *name = sym->getCStringNoCopy();
		if (panel == gProbePanel && name && !strcmp(name, "brightness-probe") && val <= 1) {
			const uint32_t original = val;
			if (gProbeFloor && !val && !gPanelOffOk && !gEdpOffDone && !gInSleepDown && !gBlOff &&
			    mmioAvailable() && (mmioRead(Otg0Control) & 1) && (mmioRead(Dp0VidStream) & 1)) {
				val = 1;
				gProbeClamped++;
			}
			bool ok = reinterpret_cast<PanelDoIntSetFn>(orgPanelDoIntSet)(panel, params, sym, val);
			gProbeHits++;
			gProbeLastOrig = static_cast<int>(original);
			gProbeLastUsed = static_cast<int>(val);
			gProbeLastRes = ok ? 1 : 0;
			if (gProbeLog)
				LOG("BLP probe %u -> %u result=%u", original, val, unsigned(ok));
			return ok;
		}
		if (name && (!strcmp(name, "brightness") || !strcmp(name, "linear-brightness"))) {
			auto vt = *reinterpret_cast<void ***>(panel);
			auto getDsyp = reinterpret_cast<uint16_t (*)(IOService *)>(vt[0x8d8 / sizeof(void *)]);
			auto setDsyp = reinterpret_cast<void (*)(IOService *, uint16_t)>(vt[0x8d0 / sizeof(void *)]);
			uint16_t cur = getDsyp(panel);
			if (cur != 2 && (gNoBlOff || (!gBlOff && !gInSleepDown))) {
				setDsyp(panel, 2);
				LOG("bl: AppleIntelPanelA::doIntegerSet(%s=%u): dsyp %u -> 2", name, val, cur);
			}
		}
	}
	return reinterpret_cast<PanelDoIntSetFn>(orgPanelDoIntSet)(panel, params, sym, val);
}

// eDP FEC/DSC capability filter (credit: Game-5040/gpumux-610m-macos, GPL-2.0):
// Internal eDP (kAGDCPortCapability bit 17 = 0x20000):
//   - `-rmbkeepdsc`: clears ONLY bit 10 (0x0400 FEC) while preserving bit 12 (0x1000 DSC),
//     allowing 240 Hz eDP DSC while avoiding displaypolicyd's S0ix wake "FEC not running" flash.
//   - `-rmbnofecdsc`: clears both bit 10 & bit 12 (0x1400) for uncompressed non-DSC eDP panels.
//   - Default (neither flag): untouched (preserves stock 240 Hz DSC+FEC behavior).
mach_vm_address_t orgGetPortCap;
uint32_t gEdpCapClearMask;
uint32_t wrapGetPortCap(uint64_t self, uint32_t port, uint8_t *cap) {
	using Fn = uint32_t (*)(uint64_t, uint32_t, uint8_t *);
	uint32_t r = reinterpret_cast<Fn>(orgGetPortCap)(self, port, cap);
	if (r == 0 && cap && gEdpCapClearMask) {
		auto *flags = reinterpret_cast<uint32_t *>(cap + 8);
		uint32_t old = *flags;
		if ((old & 0x20000u) && (old & gEdpCapClearMask)) {
			*flags = old & ~gEdpCapClearMask;
			static uint32_t logged = 0;
			if (logged++ < 4)
				LOG("agdc: port %u eDP cap 0x%x -> 0x%x (cleared 0x%x)", port, old, *flags, gEdpCapClearMask);
		}
	}
	return r;
}

}  // namespace

void backlightSetPower(bool on, const char *why) {
	if (gNoBlOff || !mmioAvailable())
		return;
	if (!on) {
		setBacklightOff(why);
		return;
	}
	uint32_t psCntl = mmioRead(PsCntl);
	if (gBlOff || (psCntl != 0 && (psCntl & 1u) == 0)) {
		uint32_t brgt = currentBrightness();
		setBacklight(static_cast<uint32_t>((uint64_t)brgt * 0x10000 / BrgtMax));
		LOG("bl: ON (%s): restored brgt=%u BL_PWM_CNTL=%x PsCntl=%x", why ? why : "?",
		    brgt, mmioRead(BlPwmCntl), mmioRead(PsCntl));
	}
}

void displayRouteBacklight(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	gProbeFloor = checkKernelArgument("-rmbprobefloor") ? 1 : 0;
	gProbeLog = checkKernelArgument("-rmbprobelog") ? 1 : 0;
	static bool probeSysctlReg;
	if (!probeSysctlReg) {
		probeSysctlReg = true;
		sysctl_register_oid(&sysctl__debug_rmb_probefloor);
		sysctl_register_oid(&sysctl__debug_rmb_probelog);
		sysctl_register_oid(&sysctl__debug_rmb_blp_matched);
		sysctl_register_oid(&sysctl__debug_rmb_blp_hits);
		sysctl_register_oid(&sysctl__debug_rmb_blp_clamped);
		sysctl_register_oid(&sysctl__debug_rmb_blp_last_orig);
		sysctl_register_oid(&sysctl__debug_rmb_blp_last_used);
		sysctl_register_oid(&sysctl__debug_rmb_blp_last_res);
	}
	if (checkKernelArgument("-rmbnopanel"))
		return;
	KernelPatcher::RouteRequest reqs[] {
		{"__ZN15AppleIntelPanel10setDisplayEP9IODisplay", wrapPanelSetDisplay, orgPanelSetDisplay},
		{"__ZN16AppleIntelPanelA12doIntegerSetEP12OSDictionaryPK8OSSymbolj", wrapPanelDoIntSet, orgPanelDoIntSet},
	};
	if (!patcher.routeMultiple(index, reqs, address, size))
		LOG("bl: failed to route AppleIntelPanel hooks (err %d)", patcher.getError());
	else
		LOG("bl: AppleIntelPanel::setDisplay + doIntegerSet hooks installed");
	patcher.clearError();
}

void displaySetAgdcBase(mach_vm_address_t base) {
	gAgdcBase = base;
	LOG("AGDC at %llx", base);
}

bool rmbVerbose() {
	static int on = -1;
	if (on < 0)
		on = checkKernelArgument("-rmbverbose");
	return on;
}

void displayRoute(KernelPatcher &patcher, size_t index, mach_vm_address_t address, size_t size) {
	gKeepPwrGate = checkKernelArgument("-rmbpwrgate");
	gNoFwBl = checkKernelArgument("-rmbnofwbl");
	gNoRevive = checkKernelArgument("-rmbnorevive");
	gFwAbmSet = checkKernelArgument("-rmbfwabmset");
	gLowPwm = checkKernelArgument("-rmblowpwm");
	gNoBlOff = checkKernelArgument("-rmbnobloff");
	gPsWatchOn = checkKernelArgument("-rmbpswatch");
	if (!gInboxLock)
		gInboxLock = IOLockAlloc();
	if (!gRawLogLock)
		gRawLogLock = IOSimpleLockAlloc();
	edpLinkWatchStart();
	gNoColdPg = checkKernelArgument("-rmbnocoldpg");
	gKeepPhyWrites = checkKernelArgument("-rmbphywr");
	gUsbcLog = !checkKernelArgument("-rmbnousbclog");
	gUsbc4Lane = checkKernelArgument("-rmbusbc4lane");
	gUsbcHbr = checkKernelArgument("-rmbusbchbr");
	gUsbcSdp = checkKernelArgument("-rmbusbcsdp");
	gUsbcLtOrder = checkKernelArgument("-rmbusbcltorder");
	gUsbcPllPd = checkKernelArgument("-rmbusbcpllpd");
	gNoRetimer = checkKernelArgument("-rmbnoretimer");
	gPhyBCpu = checkKernelArgument("-rmbphybcpu");
	gKeepDcc = checkKernelArgument("-rmbdcc");
	gNoAperture = checkKernelArgument("-rmbnoaperture");
	gNoDet = checkKernelArgument("-rmbnodet");
	gKeepDto = checkKernelArgument("-rmbdto");
	gKeepStutter = checkKernelArgument("-rmbstutter");
	gDalSmcWait = checkKernelArgument("-rmbdalsmcwait");
	gKeepEdpOff = checkKernelArgument("-rmbedpoff");
	gKeepEdpOffAlways = checkKernelArgument("-rmbedpoffkeep");
	gKeepPllPd = checkKernelArgument("-rmbpllpd");
	gDropAllPllPd = checkKernelArgument("-rmbpllpdall");
	gNoPllPdLate = checkKernelArgument("-rmbnopllpdlate");
	gKeepEdpOn = checkKernelArgument("-rmbedpon");
	gNoHold = checkKernelArgument("-rmbnohold");
	gAmdLogAll = checkKernelArgument("-rmbamdlog");
	gKeepTxInit = checkKernelArgument("-rmbtxinit");
	gKeepPixClk = checkKernelArgument("-rmbpixclk");
	gNoDispClk = checkKernelArgument("-rmbnodispclk");
	gKeepFams = checkKernelArgument("-rmbfams");
	gKeepAbm = checkKernelArgument("-rmbabm");
	gNoClkMgr = checkKernelArgument("-rmbnoclkmgr");
	gNoFwTrace = checkKernelArgument("-rmbnofwtrace");
	gNoOtgClk = checkKernelArgument("-rmbotgclk");
	KernelPatcher::RouteRequest reqs[] {
		{"__ZN27AMDRadeonX6000_AmdDalHelper21dalAtomReadRegister32EPvj", wrapRead, orgRead},
		{"__ZN27AMDRadeonX6000_AmdDalHelper22dalAtomWriteRegister32EPvjj", wrapWrite, orgWrite},
		{"__ZN27AMDRadeonX6000_AmdDalHelper19dalAtomExecCmdTableEPvjS0_", wrapExecTable, orgExecTable},
		{"__ZN24AMDRadeonX6000_AmdLogger15initWithPciInfoEP11IOPCIDevice", wrapLoggerInit, orgLoggerInit},
		{"__ZN22AMDRadeonX6000_AmdLink10detectLinkE17AmdFbDetectReasonP18DetectedLinkStatus", wrapDetectLink, orgDetectLink},
		{"__ZN34AMDRadeonX6000_AmdRadeonController17detectAllDisplaysEv", wrap_detectAllDisplays, org_detectAllDisplays},
		{"__ZN34AMDRadeonX6000_AmdRadeonController14detectDisplaysEj", wrap_detectDisplays, org_detectDisplays},
		{"__ZN34AMDRadeonX6000_AmdRadeonController19detectDisplayOnLinkEh", wrap_detectDisplayOnLink, org_detectDisplayOnLink},
		{"__ZN34AMDRadeonX6000_AmdRadeonController20establishBootDisplayEv", wrap_establishBootDisplay, org_establishBootDisplay},
		{"__ZN32AMDRadeonX6000_AmdRegisterAccess11hwReadReg32Ej", wrapRawRead<orgHwRead>, orgHwRead},
		{"__ZN32AMDRadeonX6000_AmdRegisterAccess17readValidateReg32Ej", wrapRawRead<orgValRead>, orgValRead},
		{"__ZN32AMDRadeonX6000_AmdRegisterAccess10writeReg32Ejj", wrapRawWrite, orgRawWrite},
	};
	gFbText = address;
	gFbOpen = patcher.solveSymbol(index, "__ZN35AMDRadeonX6000_AmdRadeonFramebuffer4openEv", address, size);
	patcher.clearError();
	if (auto wm = patcher.solveSymbol(index, "__ZN39AMDRadeonX6000_AmdRadeonControllerNavi219setupBootWatermarksEv", address, size)) {
		gBootWmFirst = static_cast<uint32_t>(wm - address + FbTextBase);
		gBootWmLast = gBootWmFirst + BootWmSize;
	} else {
		LOG("dcn: setupBootWatermarks not found, its raw writes stay unremapped");
	}
	patcher.clearError();
	if (!checkKernelArgument("-rmbnoopen")) {
		thread_t t;
		if (kernel_thread_start(earlyOpen, nullptr, &t) == KERN_SUCCESS)
			thread_deallocate(t);
	}
	if (!checkKernelArgument("-rmbvcn")) {
		thread_t t;
		if (kernel_thread_start(noVideoEngine, nullptr, &t) == KERN_SUCCESS)
			thread_deallocate(t);
	}
	gGetLink = patcher.solveSymbol(index, "__ZNK34AMDRadeonX6000_AmdRadeonController7getLinkEh", address, size);
	gResetConnected = patcher.solveSymbol(index, "__ZN22AMDRadeonX6000_AmdLink20resetConnectedStatusEv", address, size);
	patcher.clearError();
	if (!patcher.routeMultiple(index, reqs, address, size))
		LOG("dcn: failed to route DAL register callbacks (err %d)", patcher.getError());
	else
		LOG("dcn: DAL register remap installed (%zu registers)", sizeof(kDcnRemap) / sizeof(kDcnRemap[0]));
	patcher.clearError();
	if (!checkKernelArgument("-rmbnobrgt")) {
		KernelPatcher::RouteRequest attrReqs[] {
			{"__ZN35AMDRadeonX6000_AmdRadeonFramebuffer25getAttributeForConnectionEijPm", wrapGetAttr, orgGetAttr},
			{"__ZN35AMDRadeonX6000_AmdRadeonFramebuffer25setAttributeForConnectionEijm", wrapSetAttr, orgSetAttr},
		};
		if (!patcher.routeMultiple(index, attrReqs, address, size))
			LOG("bl: failed to route fb attribute hooks (err %d)", patcher.getError());
		else
			LOG("bl: brgt attribute hooks installed");
		patcher.clearError();
	}
	// Enable DSC on SIGNAL_TYPE_EDP (0x80) in addition to SIGNAL_TYPE_DISPLAY_PORT (0x20):
	// Apple's AmdDalServices hardcodes cmpl $0x20, 0x3ec(stream) in setupDsc, createStream,
	// and sendDscEnableToDisplay (DPCD 0x160). AMD DC core already handles eDP (0x80) DSC.
	// Patch each check to testb $0xa0 (0x20|0x80), 0x3ec(stream); je ... (-rmbno240 disables).
	if (!checkKernelArgument("-rmbno240")) {
		auto base = reinterpret_cast<uint8_t *>(address);
		struct DscPatch {
			const char *name;
			const uint8_t *find;
			const uint8_t *repl;
			size_t len;
		};
		static const uint8_t kF1[] = {0x41, 0x83, 0xbc, 0x24, 0xec, 0x03, 0x00, 0x00, 0x20, 0x0f, 0x85, 0x69, 0x01, 0x00, 0x00};
		static const uint8_t kR1[] = {0x41, 0xf6, 0x84, 0x24, 0xec, 0x03, 0x00, 0x00, 0xa0, 0x0f, 0x84, 0x69, 0x01, 0x00, 0x00};
		static const uint8_t kF2[] = {0x41, 0x83, 0xbe, 0xec, 0x03, 0x00, 0x00, 0x20, 0x75, 0x24};
		static const uint8_t kR2[] = {0x41, 0xf6, 0x86, 0xec, 0x03, 0x00, 0x00, 0xa0, 0x74, 0x24};
		static const uint8_t kF3[] = {0x41, 0x83, 0xbc, 0x24, 0xec, 0x03, 0x00, 0x00, 0x20, 0x0f, 0x85, 0xf6, 0x00, 0x00, 0x00};
		static const uint8_t kR3[] = {0x41, 0xf6, 0x84, 0x24, 0xec, 0x03, 0x00, 0x00, 0xa0, 0x0f, 0x84, 0xf6, 0x00, 0x00, 0x00};
		static const DscPatch kPatches[] = {
			{"setupDsc", kF1, kR1, sizeof(kF1)},
			{"createStream", kF2, kR2, sizeof(kF2)},
			{"sendDscEnable", kF3, kR3, sizeof(kF3)},
		};
		for (const auto &p : kPatches) {
			bool hit = false;
			for (size_t off = 0; off + p.len <= size; off++) {
				if (!memcmp(base + off, p.find, p.len)) {
					if (MachInfo::setKernelWriting(true, KernelPatcher::kernelWriteLock) == KERN_SUCCESS) {
						memcpy(base + off, p.repl, p.len);
						MachInfo::setKernelWriting(false, KernelPatcher::kernelWriteLock);
						LOG("edp-dsc: patched %s @+%zx", p.name, off);
						hit = true;
					} else {
						LOG("edp-dsc: setKernelWriting failed for %s", p.name);
					}
					break;
				}
			}
			if (!hit)
				LOG("edp-dsc: %s pattern not found", p.name);
		}
	}
	gGetMyLink = patcher.solveSymbol(index, "__ZN35AMDRadeonX6000_AmdRadeonFramebuffer9getMyLinkEh", address, size);
	patcher.clearError();
	{
		KernelPatcher::RouteRequest ccReq {"__ZN35AMDRadeonX6000_AmdRadeonFramebuffer16connectionChangeEv", wrapConnChange, orgConnChange};
		if (!patcher.routeMultiple(index, &ccReq, 1, address, size))
			LOG("fbpath: connectionChange hook FAILED (err %d)", patcher.getError());
		patcher.clearError();
	}
	if (!checkKernelArgument("-rmbkeepfec")) {
		if (checkKernelArgument("-rmbkeepdsc"))
			gEdpCapClearMask = 0x0400u;
		else if (checkKernelArgument("-rmbnofecdsc"))
			gEdpCapClearMask = 0x1400u;
		if (gEdpCapClearMask) {
			KernelPatcher::RouteRequest capReq {
				"__ZNK30AMDRadeonX6000_AmdAgdcServices21getCapabilitiesOfPortEjP20AGDCPortCapability_t",
				wrapGetPortCap, orgGetPortCap};
			if (!patcher.routeMultiple(index, &capReq, 1, address, size))
				LOG("agdc: getCapabilitiesOfPort hook FAILED (err %d)", patcher.getError());
			else
				LOG("agdc: getCapabilitiesOfPort eDP clear mask 0x%x installed (%s)",
				    gEdpCapClearMask, gEdpCapClearMask == 0x0400u ? "FEC-only, DSC kept" : "FEC+DSC");
			patcher.clearError();
		}
	}
	if (!checkKernelArgument("-rmbnopresdiag")) {
		gPresMeta = reinterpret_cast<const OSMetaClass *>(
			patcher.solveSymbol(index, "__ZN29AMDRadeonX6000_AmdFbPresenter10gMetaClassE", address, size));
		patcher.clearError();
		KernelPatcher::RouteRequest presReqs[] {
			{"__ZN29AMDRadeonX6000_AmdFbPresenter24transactionVBlankHandlerEP8OSObjectPv", wrapPresVbl, orgPresVbl},
			{"__ZN29AMDRadeonX6000_AmdFbPresenter25transactionVUpdateHandlerEP8OSObjectPv", wrapPresVupd, orgPresVupd},
			{"__ZN29AMDRadeonX6000_AmdFbPresenter19enqueueTransactionsEy", wrapPresEnq, orgPresEnq},
			{"__ZN35AMDRadeonX6000_AmdRadeonFramebuffer12setAttributeEjm", wrapFbSetAttr, orgFbSetAttr},
			{"__ZN35AMDRadeonX6000_AmdRadeonFramebuffer19setOutputPowerStateENS_15AmdFbPowerStateE", wrapSetOutPwr, orgSetOutPwr},
			{"__ZN29AMDRadeonX6000_AmdFbPresenter18enableTransactionsEv", wrapPresEnable, orgPresEnable},
			{"__ZN35AMDRadeonX6000_AmdRadeonFramebuffer17setInterruptStateEPvj", wrapFbSetIntState, orgFbSetIntState},
		};
		gFbSetPipeIntState = reinterpret_cast<uint32_t (*)(uint64_t, bool)>(
			patcher.solveSymbol(index, "__ZN35AMDRadeonX6000_AmdRadeonFramebuffer21setPipeInterruptStateEb", address, size));
		patcher.clearError();
		if (!patcher.routeMultiple(index, presReqs, address, size)) {
			LOG("presdiag: hooks FAILED (err %d)", patcher.getError());
		} else {
			LOG("presdiag: AmdFbPresenter vblank/vupdate/enqueue counters installed");
			thread_t t;
			if (kernel_thread_start(presDiagThread, nullptr, &t) == KERN_SUCCESS)
				thread_deallocate(t);
		}
		patcher.clearError();
	}
	if (checkKernelArgument("-rmbagdctrace")) {
		gAgdcLock = IOSimpleLockAlloc();
		KernelPatcher::RouteRequest agdcReqs[] {
			{"__ZN30AMDRadeonX6000_AmdAgdcServices24vendor_doDeviceAttributeEjPmmS0_S0_P25IOExternalMethodArguments",
				wrapAgdcVendor, orgAgdcVendor},
			{"__ZN30AMDRadeonX6000_AmdAgdcServices26validateConfigurationEntryEPK32AGDCResourceConfigurationEntry_t",
				wrapAgdcValidate, orgAgdcValidate},
			{"__ZN30AMDRadeonX6000_AmdAgdcServices26commitConfigurationForLinkEjPK18AGDCDPLinkConfig_t",
				wrapAgdcLinkCommit, orgAgdcLinkCommit},
		};
		if (!gAgdcLock || !patcher.routeMultiple(index, agdcReqs, address, size)) {
			LOG("agdc: trace hooks FAILED (err %d)", patcher.getError());
		} else {
			LOG("agdc: trace hooks installed");
			thread_t t;
			if (kernel_thread_start(agdcCountThread, nullptr, &t) == KERN_SUCCESS)
				thread_deallocate(t);
		}
		patcher.clearError();
	}

	constexpr mach_vm_address_t TextBase = FbTextBase, RegWait = 0x0c064d23;
	static const uint8_t prologue[] {0x55, 0x48, 0x89, 0xe5, 0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x53};
	auto at = address + (RegWait - TextBase);
	if (memcmp(reinterpret_cast<void *>(at), prologue, sizeof(prologue))) {
		LOG("dcn: generic_reg_wait prologue mismatch, not hooked");
		return;
	}
	orgRegWait = patcher.routeFunction(at, reinterpret_cast<mach_vm_address_t>(wrapRegWait), true);
	LOG("dcn: generic_reg_wait %s", orgRegWait ? "hooked" : "hook FAILED");
	patcher.clearError();

	constexpr mach_vm_address_t DalLog = 0x0c0bd7b3;
	static const uint8_t logPrologue[] {0x55, 0x48, 0x89, 0xe5, 0x41, 0x57, 0x41, 0x56, 0x41, 0x55, 0x41, 0x54, 0x53, 0x48, 0x81, 0xec};
	auto logAt = address + (DalLog - TextBase);
	if (memcmp(reinterpret_cast<void *>(logAt), logPrologue, sizeof(logPrologue))) {
		LOG("dcn: dm_logger_write prologue mismatch, not hooked");
		return;
	}
	auto r = patcher.routeFunction(logAt, reinterpret_cast<mach_vm_address_t>(wrapDalLog), false);
	bool ok = patcher.getError() == KernelPatcher::Error::NoError;
	LOG("dcn: dm_logger_write %s (ret %llx, err %d)", ok ? "hooked" : "hook FAILED", r, patcher.getError());
	patcher.clearError();
}

// For dmub.cpp's QUERY_DP_ALT diag (dmubInject / gExtLink live in this file's anonymous namespace).
bool dmubInjectCmd(const uint32_t *cmd, uint32_t *reply) { return dmubInject(cmd, reply); }
uint32_t extLink() { return gExtLink; }
void pwrseqDiagBoot() { psDiagBoot(); }
void pwrseqWakeArm() { psWakeArm(); }
void pwrseqWakeTick() { psWakeTick(); }
