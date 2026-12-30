// Leningrad-1 / Leningrad-2. See Leningrad.h. Flash-resident on purpose.
#include "Leningrad.h"
#include "Quorum.h"

#include "Config.h"
#include "ESPectrum.h"
#include "Video.h"

uint8_t g_len_m1 = 0, g_len_rd = 0, g_len_fe = 0, g_len_kemp_hi = 0, g_len_kbmask = 0xFF;
bool    g_len_wrap = false;

int Leningrad::model() {
    if (Config::arch != "48K") return 0;
    if (Config::romSet48 == "48Klen1") return 1;
    if (Config::romSet48 == "48Klen2") return 2;
    return 0;
}

void Leningrad::apply() {
    const int m = model();
    // The /WAIT phase belongs to the 3.5 MHz memory slot; a turbo clock has no such board.
    const bool base = ESPectrum::multiplicator == 0;
    // Encoding: 0 = off, else wait one T when (T1 & 1) == value - 1.
    //  L1 (DD9.1): D = /M1, so opcode fetches only; T1 EVEN misses the RAM latch strobe.
    //  L2 (DD22.1): D = RAM-read select, so every read; its CLK is inverted against L1
    //  and the INT lands after the first CLK edge of the line — T1 ODD waits.
    g_len_m1 = base ? (uint8_t)m : 0;
    g_len_rd = (base && m == 2) ? 2 : 0;
    g_len_fe = (uint8_t)m;
    g_len_kemp_hi = m == 1 ? 0xE0 : 0;
    g_len_kbmask = m == 2 ? 0x5F : 0xFF;
    g_len_wrap = m == 1 || Quorum::is64();
    VIDEO::len_glitch = m == 1;     // the board itself, not an option
}
