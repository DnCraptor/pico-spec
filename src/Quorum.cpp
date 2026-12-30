// Quorum 64 / 128 / 128+ / 256 / 1024. See Quorum.h. Flash-resident on purpose.
#include "Quorum.h"

#include "Config.h"
#include "CPU.h"
#include "ESPectrum.h"
#include "IDE.h"
#include "LEDIndicators.h"
#include "MemESP.h"
#include "Ports.h"
#include "RTC.h"
#include "Video.h"
#include "wd1793.h"

uint8_t g_quorum = 0;
uint8_t g_quorum_w0 = 0;

namespace Quorum {

uint8_t ext[8] = {};

// #00 bits
constexpr uint8_t F_RAM = 0x01, UP_S = 0x02, PENT = 0x04, RAM_8 = 0x08, ZX128 = 0x10, B_ROM = 0x20, BLK_WR = 0x40, TR_DOS = 0x80;

static uint8_t p00 = 0;
// #85 as last written. D5 = drive motor: it spins the disk by itself, head loaded or
// not. The SYS ROM's "Boot DOS" issues RESTORE with h = 0 and waits for index pulses,
// which our WD1793 only makes while it is stepped: a status read steps it then.
static uint8_t s_p85 = 0;
static bool s_orig = false;       // "48Kq64o"
static uint8_t s_pages = 8;       // RAM of the 128 family, in 16 KB pages: 8 / 16 / 64
static uint8_t s_p7ffd = 0;       // #7FFD as last written: bankLatch does not keep D5-D7
static bool s_cfg1024 = false;    // p00 belongs to the 1024: its D2 / D4 outlive a reset
bool rasterPending = false;

static inline bool is128() { return g_quorum >= 2; }
static inline bool is1024() { return is128() && s_pages == 64; }
// D4 of the 1024 cuts the RAM lines above the 128K. 0 = 1 MB: its memory test runs that way.
static inline bool extRam() { return !is1024() || !(p00 & ZX128); }
static inline uint8_t keepBits() { return is1024() ? (uint8_t)(p00 & (PENT | ZX128)) : 0; }
// Without PSRAM and a card there are only the 128's pages (a romset saved with one).
static inline uint8_t pageMask() { return MemESP::extPages ? s_pages - 1 : 7; }
// Page 0 on the 128 (also reachable at #C000), a page the 48K map never uses on the 64.
static inline mem_desc_t& shadow() {
    if (!is128()) return MemESP::ram[1];
    return MemESP::ram[(p00 & RAM_8) && extRam() ? 8 & pageMask() : 0];
}
static inline bool shadowWp() { return (p00 & (is128() && s_pages > 8 ? B_ROM : BLK_WR)) != 0; }
static inline uint8_t topPage() {
    uint8_t pg = s_p7ffd & 7;
    if (extRam()) pg |= ((s_p7ffd & 0xC0) >> 3) | (s_p7ffd & 0x20);
    return pg & pageMask();
}
static void set7FFD(uint8_t v) {
    s_p7ffd = v;
    MemESP::bankLatch = v & 7;
    MemESP::videoLatch = (v >> 3) & 1;
    MemESP::romLatch = (v >> 4) & 1;
}

bool is1024Set() { return Config::arch == "Pentagon" && Config::romSet == "128Kq1024"; }
bool kvRaster() { return is1024Set() && !(s_cfg1024 && (p00 & PENT)); }

int model() {
    if (Config::arch == "48K")
        return (Config::romSet == "48Kq64" || Config::romSet == "48Kq64o") ? 1 : 0;
    if (Config::arch == "Pentagon")
        return Config::romSet == "128Kq" ? 2
             : Config::romSet.compare(0, 5, "128Kq") == 0 ? 3 : 0;
    return 0;
}

// What stands at #0000: a rom[] slot, or the shadow RAM.
static uint8_t window0(bool& ram) {
    const bool dos = ESPectrum::trdos;
    ram = dos ? !(p00 & TR_DOS) : (p00 & F_RAM) != 0;
    if (dos) return 4;
    if (!is128()) return 0;
    if (!(p00 & (B_ROM | TR_DOS))) return 2;          // SYS
    return MemESP::romLatch ? 1 : 0;
}

void remap() {
    bool ram;
    const uint8_t r = window0(ram);
    const bool protect = shadowWp();
    // romInUse 3 is a slot no Quorum uses: "not a ROM" for whoever compares it.
    MemESP::romInUse = ram ? 3 : r;
    MemESP::ramCurrent[0] = ram ? shadow().sync(0) : MemESP::rom[r].direct();
    // RAM, writable: the plain path. ROM, protected: writebyte drops it by itself.
    g_quorum_w0 = ram == protect;
    if (is128()) MemESP::ramCurrent[3] = MemESP::ram[topPage()].sync(3);
    for (bool& c : MemESP::ramContended) c = false;

    uint8_t* scr = MemESP::ram[is128() && MemESP::videoLatch ? 7 : 5].direct();
    if (!is128() && (p00 & UP_S)) {
        // Page 0 may be behind the accessor window (RP2040); the 48K map never unplugs it.
        MemESP::ensureResident(3);
        if (MemESP::ramCurrent[3]) scr = MemESP::ramCurrent[3];
    }
    if (VIDEO::grmem != scr) {
        VIDEO::grmem = scr;
        if (Config::gigascreen_onoff == 2) VIDEO::gigascreen_auto_countdown = 3;
#if !PICO_RP2040
        if (VIDEO::mode16col_enabled) VIDEO::mode16colUpdatePlanes();
#endif
    }
}

void write0(uint16_t address, uint8_t data) {
    if (shadowWp()) return;
    mem_desc_t& page = shadow();
    if (page.memType() == mem_type_t::SWAP) page.preload();   // a byte at a time is too slow on SD
    page.write(address, data);
}

void reset() {
    g_quorum = (uint8_t)model();
    g_quorum_w0 = 0;
    s_orig = Config::romSet == "48Kq64o";
    s_pages = is1024Set() ? 64 : g_quorum && Config::romSet == "128Kq256" ? 16 : 8;
    // Power-on and a change of the romset: 1 MB, "Quorum" raster.
    p00 = s_cfg1024 ? keepBits() : 0;
    s_cfg1024 = is1024();
    s_p7ffd = 0;
    rasterPending = false;        // CPU / VIDEO / sound are being set up from p00 right now
    s_p85 = 0;
    for (uint8_t& e : ext) e = 0;
    if (!g_quorum) return;
    ESPectrum::trdos = false;
    remap();
}

void afterSnapshot() {
    if (!g_quorum) return;
    p00 = B_ROM | TR_DOS | keepBits();   // BASIC running, TR-DOS from ROM: no format carries #00
    set7FFD((uint8_t)((MemESP::bankLatch & 7) | (MemESP::videoLatch ? 0x08 : 0) | (MemESP::romLatch ? 0x10 : 0)));
    remap();
}

void nmiAck() {
    p00 = keepBits();
    remap();
}

void bootRom(Boot b) {
    if (!g_quorum || b == BOOT_NONE) return;
    set7FFD(0);
    ESPectrum::trdos = false;
    const uint8_t keep = keepBits();
    p00 = 0;                      // SYS on the 128, BASIC on the 64
    if (b == BOOT_128) {
        p00 = B_ROM | TR_DOS | RAM_8;
    } else if (b == BOOT_48 && is128()) {
        set7FFD(0x17);
        p00 = B_ROM | BLK_WR | TR_DOS;                // D6 = the #7FFD lock
    } else if (b == BOOT_TRDOS && !s_orig) {
        set7FFD(0x10);
        p00 = B_ROM | TR_DOS;
        ESPectrum::trdos = true;
    }
    p00 |= keep;
    remap();
}

Boot bootRow(uint8_t row) {
    if (row == 0) return BOOT_NONE;
    if (is128()) return (Boot)(BOOT_SYS + row - 1);
    return row == 1 ? BOOT_TRDOS : BOOT_48;
}

void trdosEdge(uint8_t pch) {
    if (s_orig) return;
    if (!ESPectrum::trdos) {
        bool ram;
        const uint8_t r = window0(ram);
        // Only from BASIC-48, with the ROM really there.
        if (pch != 0x3D || ram || r != (is128() ? 1 : 0)) return;
        ESPectrum::trdos = true;
    } else {
        if (pch < 0x40) return;
        ESPectrum::trdos = false;
    }
    remap();
}

// #85: D0 drive A, D1 drive B, D4 side (0 = upper head), D5 motor -> the Beta system
// register: D0-D1 drive, D2 /RESET, D3 HLT, D4 1 = side 0, D6 density (0 = MFM).
static uint8_t sysToBeta(uint8_t v) {
    static const uint8_t drv[4] = { 3, 0, 1, 3 };     // none / A / B / both
    return (uint8_t)(0x04 | drv[v & 3] | ((v & 0x20) ? 0x08 : 0) | ((v & 0x10) ? 0 : 0x10));
}

static uint8_t extRead(uint16_t address) {
    uint8_t v = 0;
    const uint8_t hi = (uint8_t)~(address >> 8);
    for (int i = 0; i < 8; i++)
        if (hi & (1u << i)) v |= ext[i];
    uint8_t top = 0xC0;
    if (is128() && s_pages > 8) top = ((p00 & RAM_8) ? 0x40 : 0) | ((s_p7ffd & 0x08) ? 0x80 : 0);
    return (uint8_t)(top | (~v & 0x3F));
}

// Ports the generic decode keeps. The disk board of the 64 and the 1024 answers the Beta ports while the
// DOS signal is up; a NEMO IDE is a bus card and shares no address with the machine.
static bool notOurs(uint8_t lo) {
    if (((g_quorum == 1 && !s_orig) || is1024()) && ESPectrum::trdos && (lo & 0x1F) == 0x1F) return true;
#if !PICO_RP2040
    if (IDE::scheme == IDE::NEMO && !ESPectrum::trdos && !(lo & 6) &&
        ((lo & 0x18) == 0x10 || (lo & 0xF8) == 0xC8)) return true;
#endif
    return false;
}

bool portIn(uint16_t address, uint8_t* out) {
    const uint8_t lo = (uint8_t)address;
    if (notOurs(lo)) return false;
    if (lo == 0xF7) {
        *out = 0xFF;
#if !PICO_RP2040
        if (Config::rtc_enabled && address == 0xBFF7) *out = RTC::readData();
#endif
        return true;
    }
    if ((lo & 0x9C) == 0x80) {                        // #80-#83
        Ports::FDDStep((s_p85 & 0x20) != 0);
        *out = rvmWD1793Read(&ESPectrum::fdd, lo & 3);
        return true;
    }
    if ((lo & 0x9F) == 0x85) {
        Ports::FDDStep(true);
        uint8_t v = 0;
        if (ESPectrum::fdd.control & kRVMWD177XDRQ) v |= 0x40;
        if (ESPectrum::fdd.control & (kRVMWD177XINTRQ | kRVMWD177XFINTRQ)) v |= 0x80;
        *out = v;
        return true;
    }
    if (is1024() && (lo & 0x99) == 0x00) { *out = p00; return true; }
    if ((lo & 0x99) == 0x18) { *out = extRead(address); return true; }
    if (is1024() && (address & 0x801A) == 0x0018) { *out = s_p7ffd; return true; }
    if ((lo & 0x99) == 0x19 && lo != 0x3B) {          // #3B: ULA+ / ZX UNO, full decode
        *out = 0;                                     // D7 = 0: printer not busy
        if (Config::joystick == JOY_KEMPSTON) {
            LED::touchR(LED::KEMPJOY);
            *out = Ports::port[Config::kempstonPort] & 0x1F;
        }
        return true;
    }
    if (!(lo & 1)) {
        if ((lo & 0x99) == 0x98) return false;        // #FE
        *out = 0xFF;
        return true;
    }
    if ((lo & 0x1F) == 0x1F && lo != 0xDF) { *out = 0xFF; return true; }   // #DF: a mouse card
    if (g_quorum == 2 && (address & 0xC002) == 0xC000) { *out = 0xFF; return true; }   // no AY
    return false;
}

bool portOut(uint16_t address, uint8_t data) {
    const uint8_t lo = (uint8_t)address;
    if (notOurs(lo)) return false;
    if ((lo & 0x99) == 0x00) {
        if (is1024() && ((p00 ^ data) & PENT)) rasterPending = true;
        p00 = data;
        remap();
        return true;
    }
    if ((lo & 0x9C) == 0x80) {
        Ports::FDDStep(false);
        rvmWD1793Write(&ESPectrum::fdd, lo & 3, data);
        return true;
    }
    if ((lo & 0x9F) == 0x85) {
        Ports::FDDStep(true);
        s_p85 = data;
        Ports::fdcSysWrite(sysToBeta(data));
        return true;
    }
    if (is128() && (address & 0x8002) == 0) {
        if ((lo & 0x18) != 0x18) return true;         // not the loose Pentagon decode
        if ((lo & 1) && !(p00 & BLK_WR)) {            // #7FFD: locked by #00 D6, not by its D5
            LED::touchW(LED::RAM);
            set7FFD(data);
            remap();
        }
        return true;
    }
    if (!(lo & 1)) return (lo & 0x99) != 0x98;        // only #FE reaches the ULA
    if (is128() && (address & 0xA01A) == 0x8018) return true;   // #80FD: CP/M screen base, unknown
    if (g_quorum == 2 && (address & 0x8002) == 0x8000) return true;   // no AY
    if ((lo & 0x1F) == 0x1F) return true;             // no Beta-128
    if (lo == 0xFB) return ESPectrum::trdos;          // printer data; a Covox plugs in here
    if (lo == 0x7B) return true;                      // printer strobe
    if (lo == 0xF7) {
#if !PICO_RP2040
        if (Config::rtc_enabled) {
            if (address == 0xDFF7) RTC::selectReg(data);
            else if (address == 0xBFF7) RTC::writeData(data);
        }
#endif
        return true;
    }
    return false;
}

}
