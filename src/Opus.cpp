// Opus Discovery (see Opus.h for the model and its source).
// Flash code except m1Late / nmiTick, which the Z80 loops call.

#include "Opus.h"

#if !PICO_RP2040

#include <string.h>

#include "pico.h"
#include "Buffer.h"
#include "Debug.h"
#include "MemESP.h"
#include "MgtFdc.h"
#include "Multiface.h"
#include "Z80_JLS/z80.h"
#include "roms/opus.h"

#define OPUS_HOT __attribute__((noinline)) __not_in_flash("opus")

uint8_t g_opus_io = 0;

namespace Opus {

bool    enabled = false;
bool    paged   = false;
uint8_t nmiCnt  = 0;

// 0x2000-0x3FFF while paged: 2K RAM, then #FF (the I/O goes through memRead/memWrite;
// these bytes are only what a fetch from there would see).
static uint8_t* s_hi = nullptr;
static uint8_t  s_drive = 0;
static uint8_t  s_dra, s_ddra, s_cra, s_drb, s_ddrb, s_crb;   // 6821 PIA

// Instructions from DRQ to its NMI. Longer than any of the ROM's byte handlers from
// their data access to their RETN (at most 8 instructions, #189F), so a second NMI
// never lands inside the first one's handler; a byte at DD is 32 us = 112 T anyway.
static constexpr uint8_t NMI_DELAY = 12;

static OPUS_HOT void pageIn() {
    if (!enabled) return;
    paged = true;
    g_opus_io = 1;
    MemESP::page0_lo = const_cast<uint8_t*>(gb_rom_opus);
    MemESP::page0_hi = s_hi;
    MemESP::divmmc_lo_dirty = nullptr;
    MemESP::divmmc_hi_dirty = nullptr;
    MemESP::mb02_write_gate = true;
    MemESP::mb02_page_dirty = nullptr;
    MemESP::divmmc_mapped   = true;
}

static OPUS_HOT void pageOut() {
    paged = false;
    g_opus_io = 0;
    MemESP::divmmc_mapped = false;
}

OPUS_HOT void m1Late(uint16_t pc) {
    if (Multiface::paged) return;               // its window beats ours, traps included
    if (paged) { if (pc == 0x1748) pageOut(); }
    else if (pc != 0x1748 && pc != 0x0700) pageIn();
}

void remap() { if (paged) pageIn(); }

OPUS_HOT void nmiTick() { Z80::doNMI(); }

static void armNmi() {
    if (!nmiCnt && MgtFdc::drq(s_drive)) nmiCnt = NMI_DELAY;
}

// Fuse opus_6821_access.
static uint8_t pia(uint8_t reg, uint8_t v, bool wr) {
    switch (reg & 3) {
    case 0:
        if (wr) {
            if (s_cra & 0x04) {
                s_dra = v;
                const uint8_t d = (v & 0x02) ? 1 : 0;
                if (d != s_drive) { MgtFdc::shareRegs(s_drive, d); s_drive = d; }
                MgtFdc::setSide(0, (v >> 4) & 1);
                MgtFdc::setSide(1, (v >> 4) & 1);
            } else s_ddra = v;
            return 0;
        }
        if (s_cra & 0x04) { s_dra &= (uint8_t)~0x40; return s_dra; }   // printer never busy
        return s_ddra;
    case 1:
        if (wr) { s_cra = v; return 0; }
        return (uint8_t)(s_cra | 0x40);                                // ACK the printer
    case 2:
        if (wr) { if (s_crb & 0x04) s_drb = v; else s_ddrb = v; return 0; }   // no printer
        return (s_crb & 0x04) ? s_drb : s_ddrb;
    default:
        if (wr) { s_crb = v; return 0; }
        return s_crb;
    }
}

uint8_t memRead(uint16_t a) {
    if (a >= 0x3800) return 0xFF;
    if (a >= 0x3000) return pia((uint8_t)a, 0, false);
    const uint8_t reg = a & 3;
    const uint8_t v = MgtFdc::inReg(s_drive, reg);
    if (reg == 0 || reg == 3) armNmi();
    return v;
}

void memWrite(uint16_t a, uint8_t v) {
    if (a >= 0x3800) return;
    if (a >= 0x3000) { pia((uint8_t)a, v, true); return; }
    const uint8_t reg = a & 3;
    MgtFdc::outReg(s_drive, reg, v);
    if (reg == 3) armNmi();
    else if (reg == 0) nmiCnt = 0;       // a new command (Force Interrupt included)
}

// 48K and 128K: the 128's IM1 path meets 0x0048 twice (ROM 1's PUSH BC, then ROM 0's POP HL
// after the swap stub): harmless, the Opus handler pushes everything it uses and returns
// through 0x1748 to the SPECTRUM ROM's 0x0049, so the opcode the ROM ran at 0x0048 stands.
bool init(bool want) {
    if (!want) {
        if (paged) pageOut();
        enabled = false;
        nmiCnt = 0;
        if (s_hi) { Buffer::pfree(s_hi); s_hi = nullptr; }
        return true;
    }
    if (!s_hi) {
        s_hi = (uint8_t*)Buffer::palloc(8192, Buffer::NEED_POINTER | Buffer::PREFER_PSRAM);
        if (!s_hi) {
            Debug::log("[Opus] no memory for the 8K window: interface off");
            enabled = false;
            return false;
        }
        memset(s_hi, 0, 2048);
        memset(s_hi + 2048, 0xFF, 8192 - 2048);
    }
    enabled = true;
    Debug::log("[Opus] on");
    return true;
}

// A power-on (a machine switch, a launch that turns the interface on): the 2K RAM zeroed
// as init() leaves a fresh one. A reset (F11) keeps it, as on the real interface.
void powerOn() {
    if (s_hi) memset(s_hi, 0, 2048);
}

void reset() {
    nmiCnt = 0;
    if (paged) pageOut();
    if (!enabled) return;
    s_dra = s_ddra = s_cra = s_drb = s_ddrb = s_crb = 0;
    s_drive = 0;
    MgtFdc::reset();
}

} // namespace Opus
#endif
