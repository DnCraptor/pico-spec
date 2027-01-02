// Ported from pico-speccy. Sinclair ZX Interface 1 with up to eight ZX Microdrives (1983).
//
// Model: Fuse peripherals/if1.c (GPL-2.0+), the semantics ported; signals and ports as in
// the Sinclair service manual (speccy4ever doc/mdi1i2sm.pdf, 1.2-1.7). MAME's intf1.cpp
// only logs the ports.
//   - 8K ROM over 0x0000-0x3FFF (seen twice) while paged. In: the M1 at 0x0008 and 0x1708;
//     out: after the M1 at 0x0700 (a RET). Both entry opcodes are the same byte in the 48K
//     ROM and in this one (2A, 23), so all three are decided after the fetch, in the
//     late trap of the Opus Discovery (ZxDisk::latePc).
//   - #EF read: D0 write protect (0 = protected), D1 SYNC, D2 GAP, D3 DTR, D4 BUSY;
//     #EF write: D0 COMMS DATA, D1 COMMS CLK (a falling edge shifts D0, inverted, into the
//     chain of motors). #E7: tape data. #F7: RS232 / network: nothing is connected.
//   - No tape clock: the head moves per #E7 access and is put on the next block by every
//     #EF / #F7 access; GAP / SYNC count #EF reads.
//   - Cartridge = a .mdr file: 10..254 sectors of 543 bytes (15 header + 528 record) and an
//     optional last byte, non-zero = write-protected. One sector is held per drive, dirty
//     sectors go back when the head leaves them, the motor stops or the drive idles.
// The Multiface 128 lies over the window. RP2350 only.
#pragma once

#include <stdint.h>
#include <string>

#if !PICO_RP2040

namespace If1 {
    // The ROM clocks a chain of eight motors; drive N is bit N-1 of the shift register.
    static constexpr uint8_t DRIVES = 8;

    extern bool enabled;
    extern bool paged;

    static inline bool portHit(uint8_t lo) { return (lo & 0xE7) == 0xE7 && lo != 0xFF; }   // #E7 #EF #F7
    uint8_t portIn(uint8_t lo);
    void    portOut(uint8_t lo, uint8_t v);

    void m1Late(uint16_t pc);    // RAM-resident, after the fetch of a ZxDisk::latePc address
    void remap();                // back over page 0 after the Multiface left it (paged only)

    void init(bool want);
    void reset();                // machine reset: paged out, motors off; the cartridges stay
    void frameEnd();             // idle write-back

    bool mount(uint8_t drive, const std::string& path);
    void eject(uint8_t drive);
    bool mounted(uint8_t drive);
    const std::string& fname(uint8_t drive);
    bool writeProtected(uint8_t drive);
    void toggleWP(uint8_t drive);          // the cartridge's own flag byte, in the file
    void sync();                           // write back and f_sync
    void reopen();                         // the card is back
    bool createBlank(const std::string& path, const char* label);   // formatted, empty

    bool active();               // a motor runs (the drive lamp)
    bool wroteRecently();
    void statLine(char* out, unsigned len);

}
#endif
