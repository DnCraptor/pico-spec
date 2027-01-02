// The disk interfaces a 48K / 128K takes over its page-0 window: MGT Plus D (PlusD), Opus
// Discovery (Opus), ZX Interface 1 with Microdrives (If1). One of them at a time
// (Config::zxdisk), never with esxDOS or MB-02+, and TR-DOS is not entered while one is on
// (Z80::check_trdos). The Multiface 128 lies over any of them. RP2350 only.
#pragma once

#include <stdint.h>
#include <string>

#if !PICO_RP2040

#include "If1.h"
#include "MemESP.h"
#include "Opus.h"
#include "PlusD.h"

namespace ZxDisk {
    enum Kind : uint8_t { OFF, PLUSD, OPUS, IF1, KINDS };
    static constexpr uint8_t SLOTS = 2 + 2 + If1::DRIVES;    // remembered images: Plus D, Opus, IF1
    static constexpr uint8_t WP_SLOTS = 4;                   // a cartridge has a flag of its own

    extern uint8_t live;                 // the Kind on the bus now

    const char* name(uint8_t kind);
    const char* ext(uint8_t kind);       // of a blank image, with the dot
    uint8_t     kindForExt(const std::string& lcExt);

    bool init();                         // Config -> the interface; false = no memory for it
    void reset();                        // machine reset
    void frameEnd();
    void pageOut();                      // a snapshot took the machine over
    void remap();                        // the Multiface left page 0
    bool paged();

    uint8_t     drives(uint8_t kind = live);
    bool        mount(uint8_t drive, const std::string& path);
    void        mountAll();              // the remembered images of the live interface
    void        eject(uint8_t drive);
    std::string fname(uint8_t drive);
    bool        wp(uint8_t drive);
    void        toggleWP(uint8_t drive);
    void        reopen();                // the card is back
    bool        createBlank(const std::string& path, const char* label);
    bool        uses(const char* path);  // mounted now
    void        release(const char* path);

    // A disk picked in the file browser: with its interface on, a disk change in drive 1;
    // else the interface on and a machine reset. False = not on this machine / not an image.
    bool launch(const std::string& path);

    bool active();                       // the drive lamp
    bool wroteRecently();
    void statLine(char* out, int n);

    // The Z80 loops (live != OFF only). Before the fetch: the Plus D's traps read the opcode
    // from its own ROM, and the Opus's DRQ raises its NMI. After it: the other two page.
    static inline __attribute__((always_inline)) void preFetch(uint16_t pc, bool boundary) {
        if (live == PLUSD) {
            if (pc < 0x0300 && !MemESP::divmmc_mapped && PlusD::trapPc(pc)) PlusD::pageIn();
        } else if (Opus::nmiCnt && boundary && !--Opus::nmiCnt) Opus::nmiTick();
    }
    static inline __attribute__((always_inline)) void postFetch(uint16_t pc) {
        if (pc == 0x0008 || pc == 0x1708 || pc == 0x0048 || pc == 0x1748 || pc == 0x0700) {
            if (live == OPUS)     { if (pc != 0x0700) Opus::m1Late(pc); }
            else if (live == IF1) { if (pc != 0x0048 && pc != 0x1748) If1::m1Late(pc); }
        }
    }
}
#endif
