// Multiface 128 (see Multiface.h for the model and its source).
// Flash code: every entry is a button press or an access to the interface's own ports.

#include "Multiface.h"

#if !PICO_RP2040

#include <string.h>

#include "Buffer.h"
#include "Config.h"
#include "Debug.h"
#include "MemESP.h"
#include "Quorum.h"
#include "ZxDisk.h"
#include "Z80_JLS/z80.h"
#include "roms/mf128.h"

namespace Multiface {

bool enabled = false;
bool paged   = false;
bool active  = false;

static uint8_t* s_ram = nullptr;     // 8K, heap or butter PSRAM
static bool s_hidden  = true;        // ports dead until the button
static bool s_pending = false;       // button latch, until a write to #BF / #3F
static bool s_ackDue  = false;       // the NMI of that press is not taken yet: an Opus DRQ
                                     // NMI (Opus::nmiTick) must not page the Multiface in

static void sync() { active = enabled && (paged || !s_hidden); }

static void pageIn() {
    if (!enabled) return;
    paged = true;
    g_opus_io = 0;                       // the Opus I/O window is under ours
    MemESP::page0_lo = const_cast<uint8_t*>(gb_rom_mf128);
    MemESP::page0_hi = s_ram;
    MemESP::divmmc_lo_dirty = nullptr;   // a flash pointer without it: writes are dropped
    MemESP::divmmc_hi_dirty = nullptr;
    MemESP::mb02_write_gate = true;
    MemESP::mb02_page_dirty = nullptr;
    MemESP::divmmc_mapped   = true;
    sync();
}

static void pageOut() {
    if (!paged) return;
    paged = false;
    MemESP::divmmc_mapped = false;
    ZxDisk::remap();                     // what was under the window
    sync();
}

bool portIn(uint8_t lo, uint8_t& v) {
    if (!(lo & 0x80)) { pageOut(); return false; }       // #3F: the data bus is not driven
    if (s_hidden) return false;
    // The board latches D3 of its own copy of #7FFD; videoLatch is that bit (and stays
    // right after a paging lock). A 48K never sets it.
    const bool scr7 = Config::arch != "48K" && MemESP::videoLatch;
    v = (uint8_t)(0x7F | (scr7 ? 0x80 : 0));
    pageIn();
    return true;
}

void portOut(uint8_t lo) {
    if (!(lo & 0x80)) s_hidden = true;                   // #3F
    s_pending = false;
    sync();
}

bool busy() { return s_pending || paged; }

bool request() {
    if (!enabled || busy()) return false;
    s_hidden = false;
    s_pending = true;
    s_ackDue = true;
    sync();
    Z80::triggerNMI();
    return true;
}

void nmiAck() {
    if (!s_ackDue) return;
    s_ackDue = false;
    pageIn();
}

// A 48K or a 128K / grey +2 bus: not the Byte and not the Quorum 64, they page ROM there
// themselves.
bool machineOk() {
    const bool a48 = Config::arch == "48K";
    if (!a48 && Config::arch != "128K") return false;
    const std::string& r = Config::romSet;
    return r != "48Kby" && r != "128Kby" && r != "128Kbg" && r.compare(0, 4, "48Kq") != 0;
}

bool init() {
    const bool want = Config::multiface != 0 && machineOk()
                      && !Config::esxdos && !Config::mb02;
    if (!want) {
        pageOut();
        enabled = false;
        s_hidden = true; s_pending = s_ackDue = false;
        sync();
        if (s_ram) { Buffer::pfree(s_ram); s_ram = nullptr; }
        return true;
    }
    static bool s_was48 = false;     // another machine = a power cycle: the RAM is zeroed
    const bool is48 = Config::arch == "48K";
    if (!s_ram) {
        s_ram = (uint8_t*)Buffer::palloc(8192, Buffer::NEED_POINTER | Buffer::PREFER_PSRAM);
        if (!s_ram) {
            Debug::log("[MF128] no memory for the 8K RAM: interface off");
            enabled = false;
            sync();
            return false;
        }
        s_was48 = !is48;
    }
    if (s_was48 != is48) { memset(s_ram, 0, 8192); s_was48 = is48; }
    enabled = true;
    sync();
    return true;
}

void reset() {
    pageOut();
    s_hidden = true;
    s_pending = s_ackDue = false;
    sync();
}

} // namespace Multiface
#endif
