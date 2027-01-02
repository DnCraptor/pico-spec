// Ported from pico-speccy. MGT Plus D disk / printer interface (Miles Gordon Technology, 1988).
//
// Model: Fuse 1.6.0 peripherals/disk/plusd.c (GPL-2.0+), the semantics ported.
//   - 8K G+DOS ROM at 0x0000-0x1FFF + 8K RAM at 0x2000-0x3FFF while paged in.
//   - Paged IN by the M1 fetch of 0x0008 (RST 8 hook codes), 0x003A (inside the
//     48K ROM's IM1 handler), 0x0066 (NMI = the snapshot button) and 0x028E
//     (KEY-SCAN), and by any IN from #E7; paged OUT by any OUT to #E7. Paged in at
//     reset on the 48K (G+DOS pages itself out into the 48K ROM's START/NEW); left
//     out on a 128K / +2, whose ROM 0 has other code at that address (PlusD::reset).
//   - WD1772 at #E3 (command/status) #EB (track) #F3 (sector) #FB (data); #EF control
//     (bits 0-1 drive: 01 = drive 1, 10 = drive 2; bit 6 printer strobe; bit 7 side),
//     #F7 printer data (write) / busy in bit 7 (read; no printer = never busy).
// The controller and the drives are MgtFdc, shared with the Opus. The window is MemESP's page-0
// window: the interfaces exclude each other, esxDOS and MB-02+ (ZxDisk); the Multiface lies
// over it. RP2350 only.
#pragma once

#include <stdint.h>

#if !PICO_RP2040

namespace PlusD {
    extern bool enabled;        // the interface is on the bus (ZxDisk) and the RAM landed
    extern bool paged;          // ROM + RAM visible at 0x0000-0x3FFF

    // The M1 addresses that page the interface in. Inline: tested on every fetch
    // below 0x0300 while the interface is on (Z80_JLS exec_nocheck / fetchOpcode).
    static inline bool trapPc(uint16_t pc) {
        return pc == 0x0008 || pc == 0x003A || pc == 0x0066 || pc == 0x028E;
    }
    void pageIn();               // RAM-resident: called from the fetch loop
    void pageOut();

    bool init(bool want);        // allocates / frees the 8K RAM. False = no RAM.
    void reset();                // machine reset: controller reset, paged in on the 48K, disks stay
    void powerOn();              // power cycle (machine switch, launch): the 8K RAM zeroed, G+DOS gone

    // Ports: the low byte has A7-A5 and A1-A0 high ((port & 0xE3) == 0xE3, Ports.cpp).
    uint8_t portIn(uint8_t lo);
    void    portOut(uint8_t lo, uint8_t v);
}
#endif
