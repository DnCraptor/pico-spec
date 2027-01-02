// MGT Plus D (see PlusD.h for the model and its source).
// Flash code, except pageIn/pageOut: the fetch loop calls pageIn on every trap hit
// (each 48K-ROM interrupt runs through 0x003A and 0x028E with the Plus D on).

#include "PlusD.h"

#if !PICO_RP2040

#include <string.h>

#include "pico.h"
#include "Buffer.h"
#include "Config.h"
#include "Debug.h"
#include "MemESP.h"
#include "MgtFdc.h"
#include "roms/plusd.h"

#define PLUSD_HOT __attribute__((noinline)) __not_in_flash("plusd")

namespace PlusD {

bool enabled = false;
bool paged   = false;

static uint8_t* s_ram = nullptr;     // 8K, heap or butter PSRAM
static uint8_t  s_ctrl = 0;          // #EF
static uint8_t  s_drive = 0;         // 0/1, the drive the controller talks to

PLUSD_HOT void pageIn() {
    if (!enabled) return;
    paged = true;
    MemESP::page0_lo = const_cast<uint8_t*>(gb_rom_plusd);
    MemESP::page0_hi = s_ram;
    MemESP::divmmc_lo_dirty = nullptr;   // a flash pointer without it: writes are dropped
    MemESP::divmmc_hi_dirty = nullptr;
    MemESP::mb02_write_gate = true;      // the RAM half is always writable
    MemESP::mb02_page_dirty = nullptr;
    MemESP::divmmc_mapped   = true;
}

PLUSD_HOT void pageOut() {
    paged = false;
    MemESP::divmmc_mapped = false;
}

bool init(bool want) {
    if (!want) {
        if (paged) pageOut();
        enabled = false;
        if (s_ram) { Buffer::pfree(s_ram); s_ram = nullptr; }
        return true;
    }
    if (!s_ram) {
        s_ram = (uint8_t*)Buffer::palloc(8192, Buffer::NEED_POINTER | Buffer::PREFER_PSRAM);
        if (!s_ram) {
            Debug::log("[PlusD] no memory for the 8K RAM: interface off");
            enabled = false;
            return false;
        }
        memset(s_ram, 0, 8192);
    }
    enabled = true;
    Debug::log("[PlusD] on");
    return true;
}

// A power-on for the interface (a machine switch, a disk launch that turns it on): the
// 8K RAM zeroed, so the boot ROM's #3DE4 check initialises it and RUN loads +SYS again.
// A reset (F11) keeps it, as on the real interface.
void powerOn() {
    if (s_ram) memset(s_ram, 0, 8192);
}

void reset() {
    if (!enabled) { if (paged) pageOut(); return; }
    s_ctrl = 0;
    s_drive = 0;
    MgtFdc::reset();
    // Fuse plusd_reset pages the interface in on every machine. G+DOS's reset code
    // (0x0000 -> 0x0533) then leaves through OUT (#E7) into 0x11CB, START/NEW of the
    // 48K ROM — on a 128K / +2 ROM 0 (the editor) is paged there and 0x11CB is the
    // middle of its tape-out loop: the machine crashed at power-on (host bench,
    // 2026-11-25). G+DOS never touches #7FFD, so on the 128K the interface stays out
    // at reset and the 128 ROM boots; the M1 traps bring G+DOS in from 48 BASIC's
    // ROM 1 (its IM1 handler at 0x003A, RST 8, KEY-SCAN) exactly as on the 48K.
    pageOut();
    // Another 48K ROM (48Kes) has other code at that address too.
    if (Config::arch == "48K" && MemESP::readbyte(0x11CB) == 0x47 && MemESP::readbyte(0x11CC) == 0x3E
        && MemESP::readbyte(0x11CD) == 0x07) pageIn();
}

uint8_t portIn(uint8_t lo) {
    switch (lo) {
    case 0xE3: return MgtFdc::inReg(s_drive, 0);
    case 0xEB: return MgtFdc::inReg(s_drive, 1);
    case 0xF3: return MgtFdc::inReg(s_drive, 2);
    case 0xFB: return MgtFdc::inReg(s_drive, 3);
    case 0xE7: pageIn(); return 0;       // Fuse plusd_patch_read
    case 0xF7: return 0x7F;              // printer: never busy (bit 7 low)
    default:   return 0xFF;              // #EF is write-only
    }
}

void portOut(uint8_t lo, uint8_t v) {
    switch (lo) {
    case 0xE3: MgtFdc::outReg(s_drive, 0, v); break;
    case 0xEB: MgtFdc::outReg(s_drive, 1, v); break;
    case 0xF3: MgtFdc::outReg(s_drive, 2, v); break;
    case 0xFB: MgtFdc::outReg(s_drive, 3, v); break;
    case 0xE7: pageOut(); break;
    case 0xEF: {
        s_ctrl = v;
        const uint8_t d = ((v & 0x03) == 2) ? 1 : 0;   // Fuse plusd_cn_write
        if (d != s_drive) { MgtFdc::shareRegs(s_drive, d); s_drive = d; }
        MgtFdc::setSide(0, v >> 7);
        MgtFdc::setSide(1, v >> 7);
        break;
    }
    default: break;                      // #F7 printer data: no printer
    }
}

} // namespace PlusD
#endif
