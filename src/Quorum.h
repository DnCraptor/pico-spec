// Quorum (Kvorum; Kamil Karimov, Sverdlovsk, 1989-1994): 48K / 128K clones with a disk
// board of their own. Ported from pico-speccy (machines/Quorum.*); sources there: the
// schematics and ports.md of github.com/UncleRus/quorum-reborn, UnrealSpeccy MM_QUORUM,
// ZXMAK2 MemoryQuorum256, the Quorum 128+ manual.
//
//   "48Kq64"   Quorum 64: 48K arch, page 1 = 16 KB of shadow RAM at #0000. TR-DOS 5.04T
//              on the stock Beta ports, entered at #3Dxx.
//   "48Kq64o"  the original Quorum 64 ROM: no TR-DOS, no DOS signal; its loader (NMI)
//              reads CP/M from the disk into the shadow RAM through #80-#85.
//   "128Kq"    Quorum 128: Pentagon arch, SYS ROM (ROM-MENU V4.2), shadow RAM = page 0,
//              TR-DOS moved to #80-#85, no AY.
//   "128Kq+"   Quorum 128+: the same with an AY.
//   "128Kq256" Quorum 256: the 128+ (its ROM too) with 256 KB.
//   "128Kq1024" Quorum 1024+: 1 MB, ROM-MENU V5.0 (github.com/atsidaev/quorum-rom), two rasters.
//
// PORTS (partial decode):
//   #00  (A7,A4,A3,A0 = 0) write: D0 shadow RAM at #0000, D1 (64) screen from the #C000
//        page, D5 (128) 1 = BASIC, 0 = SYS ROM, D6 write protect of the shadow RAM and
//        the #7FFD lock, D7 under DOS: 1 = TR-DOS ROM, 0 = shadow RAM. Cleared by reset
//        and by the NMI acknowledge. 256 / 1024: D3 = the shadow RAM is page 8, D5 = 1 is its
//        write protect too (D6 then only locks #7FFD). 1024: reads back; D2 = Pentagon
//        raster, D4 = 128K only, both the menu's settings, kept by reset and NMI.
//   #7FFD: as on the 128, no lock in D5. 256 / 1024: D6, D7, D5 = page bits 3, 4, 5.
//        1024: reads back.
//   #7E  read: the extended keyboard, 6 bits. #FE: the ULA, the only other even port.
//   #80-#83 WD1793; #85 write drive / side / motor, read INTRQ / DRQ.
//   #1F, #1B Kempston. #EFF7/#DFF7/#BFF7 the Gluk clock, while RTC + NVRAM is on.
//   With ROM at #0000 a write goes to the shadow RAM under it.
//
// TIMING. 64, off the schematic: 224 T x 312, INT of 32 T at the START of the bottom
// border (as on the Leningrad-1, whose cyclic border machine it shares: g_len_wrap), no
// contention, no floating bus. 128: the raster is inside the ULA-M gate array; the
// Pentagon frame is taken, as in UnrealSpeccy. UNCONFIRMED.
//   1024 with #00 D2 = 0, the "Quorum" raster: 312 lines, the paper 16 lines earlier.
#pragma once
#include <stdint.h>

extern uint8_t g_quorum;      // 0 = none, 1 = 64, 2 = 128, 3 = 128+ / 256 / 1024; set by Quorum::reset
extern uint8_t g_quorum_w0;   // a write to #0000-#3FFF is Quorum::write0's (MemESP::writebyte)

namespace Quorum {

// Against the 48K's paper anchor (64 lines after the INT): 120 lines + 48 T + 2 T.
constexpr int kPaperDelta64 = 120 * 224 + 48 + 2 - 64 * 224;
constexpr int kIntLen64 = 32;
constexpr int kKvRasterShift = 16 * 224;   // the "Quorum" raster against the Pentagon's anchors

extern uint8_t ext[8];        // #7E keyboard: row A(8+i), bits 0..5, 1 = pressed

// By the configured machine; string compares, cold paths only.
int  model();                 // 0, 1 = 64, 2 = 128, 3 = 128+ / 256 / 1024
bool is1024Set();             // the romset is the 1024's
bool kvRaster();              // 1024 in the "Quorum" raster: 48K frame length and sound rate
extern bool rasterPending;    // #00 D2 has changed: ESPectrum::loop applies it between frames
static inline bool is64() { return model() == 1; }

void reset();                 // CPU::reset: take over window 0 (and #7FFD on the 128)
void afterSnapshot();         // a loader has set the #7FFD latches: rebuild around them
void remap();                 // MemESP::recoverPage0
void write0(uint16_t address, uint8_t data);
bool portIn(uint16_t address, uint8_t* out);     // true = handled
bool portOut(uint16_t address, uint8_t data);
void trdosEdge(uint8_t pch);  // PC at #3Dxx with DOS down, or >= #4000 with DOS up
void nmiAck();
// "Reset to": the state the SYS ROM's own menu sets, called right after ESPectrum::reset().
enum Boot : uint8_t { BOOT_NONE, BOOT_SYS, BOOT_TRDOS, BOOT_128, BOOT_48 };
void bootRom(Boot b);
// Its menu, in the order of the rows.
Boot bootRow(uint8_t row);

}
