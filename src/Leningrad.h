// Leningrad-1 / Leningrad-2 — Soviet 48K clones, ported from pico-speccy
// (src/speccy/machines/Leningrad.{h,cpp}; the numbers there are read off the boards'
// schematics, not off another emulator). NOT hw-tested.
//
// Both are romsets of the 48K arch ("48Klen1", "48Klen2") on the stock Sinclair 48K
// ROM, with the 48K frame (224 T x 312 lines = 69888 T) but no ULA: no contention, no
// floating bus, no snow, no Early/Late variants.
//
//                      Leningrad-1                  Leningrad-2
//  /WAIT on            M1 (opcode fetch) from RAM   every RAM read (M1 and data)
//  wait when T1 at     even T (INT = T 0)           odd T
//  INT position        start of the BOTTOM border   64 lines before the paper,
//                      (paper 120 lines later)      like the 48K
//  INT length          ~15 T                        32 T
//  OUT                 any port -> #FE latch        A0=0 or A5=0 -> #FE latch
//  IN odd ports        any: Kempston, D5-D7 = 1     A5=0: Kempston, else #FF
//  IN even ports       keyboard (D5, D7 = 1)        keyboard, D5 = D7 = 0
#pragma once
#include <stdint.h>

// Hot-path bytes, all derived in Leningrad::apply(); neutral on every other machine.
extern uint8_t g_len_m1;      // opcode fetch from 0x4000+: +1 T when (T1 & 1) == value - 1; 0 = off
extern uint8_t g_len_rd;      // the same for a data read
extern uint8_t g_len_fe;      // OUT to an ODD port also clocks #FE: 1 = any, 2 = only A5=0; 0 = not a Leningrad
extern uint8_t g_len_kemp_hi; // OR-ed into a Kempston read (L1: D5-D7 are not connected)
extern uint8_t g_len_kbmask;  // AND-ed into a keyboard read (L2: D5 and D7 are grounded)
extern bool    g_len_wrap;    // L1: the bottom border is the start of the NEXT frame

namespace Leningrad {

// Paper start relative to TS_SCREEN_48, in T (the border moves with it).
// L1: 120 lines after the INT + ~4 T of shift-register pipeline, against 64 lines.
// L2: 64 lines, plus the 96 T border phase that opens every line, plus the pipeline.
constexpr int kPaperDelta1 = 120 * 224 + 4 - 64 * 224;   // 12548
constexpr int kPaperDelta2 = 96 + 4;                      // 100
constexpr int kIntLen1 = 15;
constexpr int kIntLen2 = 32;

// 0 = another machine, 1 / 2 = Leningrad-1 / -2, by Config (string compares: cold paths only).
int model();

// Derive the bytes above. Called by CPU::updateStatesInFrame, i.e. on reset and on
// every clock change (turbo switches the /WAIT alignment off).
void apply();

}
