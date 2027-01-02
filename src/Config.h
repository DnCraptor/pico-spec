/*

ESPectrum, a Sinclair ZX Spectrum emulator for Espressif ESP32 SoC

Copyright (c) 2023, 2024 Víctor Iborra [Eremus] and 2023 David Crespo [dcrespo3d]
https://github.com/EremusOne/ZX-ESPectrum-IDF

Based on ZX-ESPectrum-Wiimote
Copyright (c) 2020, 2022 David Crespo [dcrespo3d]
https://github.com/dcrespo3d/ZX-ESPectrum-Wiimote

Based on previous work by Ramón Martinez and Jorge Fuertes
https://github.com/rampa069/ZX-ESPectrum

Original project by Pete Todd
https://github.com/retrogubbins/paseVGA

This program is free software: you can redistribute it and/or modify
it under the terms of the GNU General Public License as published by
the Free Software Foundation, either version 3 of the License, or
(at your option) any later version.

This program is distributed in the hope that it will be useful,
but WITHOUT ANY WARRANTY; without even the implied warranty of
MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
GNU General Public License for more details.

You should have received a copy of the GNU General Public License
along with this program.  If not, see <https://www.gnu.org/licenses/>.

To Contact the dev team you can write to zxespectrum@gmail.com or 
visit https://zxespectrum.speccy.org/contacto

*/

#ifndef Config_h
#define Config_h

#include <stdio.h>
#include <inttypes.h>
#include <string>
#include "Debug.h"

using namespace std;

#define JOY_CURSOR 0
#define JOY_KEMPSTON 1
#define JOY_SINCLAIR1 2
#define JOY_SINCLAIR2 3
#define JOY_FULLER 4
#define JOY_CUSTOM 5
#define JOY_NONE 6

class Config
{
public:

    static void load();           // load main settings before emulator init
    static void loadDiskMounts(); // mount disks from storage.nvs after FDD/MB02 init
    static void loadMb02DiskMounts(); // (re)mount only MB-02+ disks (on enable at runtime)
    static void save(const char* path = nullptr); // nullptr = STORAGE_NVS (normal path)
    static bool loaded;  // true after successful load() from file/RAM

    static void requestMachine(const string& newArch, const string& newRomSet);

    static void setJoyMap(uint8_t joy_type);

    static string   arch;
    static string   romSet;
    static string   romSet48;
    static string   romSet128;
    static string   romSetPent;
    static string   romSetP512;
    static string   romSetP1M;
    static string   romSetProfi;
    static string   pref_arch;
    static string   pref_romSet_48;
    static string   pref_romSet_128;
    static string   pref_romSetPent;
    static string   pref_romSetP512;
    static string   pref_romSetP1M;
    static string   pref_romSetProfi;
    static string   ram_file;
    static string   last_ram_file;
    static string   tape_file;       // full path of remembered tape, re-mounted after F11/reboot like a disk
    // Provenance of a loaded/mounted file. Transient sources (TMP/REMOTE/WEB) are
    // never pinned as a reload reference (the file is gone after reboot); LOCAL is a
    // real SD path that persists. Old configs lack the tag → default LOCAL.
    enum FileOrigin { ORIGIN_LOCAL = 0, ORIGIN_TMP = 1, ORIGIN_REMOTE = 2, ORIGIN_WEB = 3 };
    static uint8_t  ram_file_origin;
    static uint8_t  esp32rev;
    static bool     slog_on;
    static bool     ledIndicators;
    static bool     sdLedBlink;     // blink onboard LED (GPIO 25) on physical SD card access
    const static bool     aspect_16_9; /// TODO:
    static uint8_t  lang;
    static bool     AY48;
#if !PICO_RP2040
    static bool     SAA1099;
    static uint8_t  midi;  // 0=Off, 1=AY bitbang, 2=ShamaZX, 3=Software synth, 4=GM.DLS wavetable
    static uint8_t  midi_synth_preset; // Software synth preset: 0=GM,1=Piano,2=Chiptune,3=Strings,4=Rock,5=Organ,6=MusicBox,7=Synth
    static string   midi_bank;    // GM.DLS wavetable: chosen bank .bin path on SD ("" = default gm_bank.bin)
    static bool     timex_video;  // Timex SCLD video modes (port 0xFF)
    static uint8_t  dma_mode;     // 0=Off, 1=Port #0B (Z80 DMA), 2=Port #6B (zxnDMA)
    static bool     mode16col_onoff; // Pentagon 16col video mode (port #EFF7 D0)
#endif
    static uint16_t cpu_mhz;   // 252, 378 (RP2040/RP2350), 504 (RP2350 only)
    static uint16_t max_flash_freq; // MHz, default 66
    static uint16_t max_psram_freq; // MHz, default 166
    static uint16_t max_tft_freq;   // MHz, default 126
#if !PICO_RP2040
    static uint8_t  vreq_voltage;  // vreg_voltage_t enum value, default VREG_VOLTAGE_1_60
#endif
    static bool     Issue2;
    // Murmuzavr extended page count as CHOSEN/PERSISTED (64..2048; 64 = mode off). The
    // live count the emulator runs on is the global MEM_PG_CNT, read once from this in
    // ESPectrum::setup() — and deliberately NOT kept in step afterwards: MemESP indexes
    // ROM as ram[MEM_PG_CNT + romLatch], so bumping the live count while a machine runs
    // sends every ROM read past the end of the page strip. save() serialises THIS field,
    // never the live one; that is what makes the pick survive the Pentagon-only clamp
    // (a save made while running Profi would otherwise persist the clamped 64).
    static uint16_t mem_pg_cnt;
    static bool     rtc_enabled;  // Pentagon/Profi Mr Gluk MC146818 RTC + CMOS NVRAM (RP2350)
    static bool     flashload;
    static bool     tape_player;
    static volatile bool real_player;
    static bool     profi_ext_keys;  // Profi extended keyboard mode (default false)
    static bool     profi_ds80_std_palette_osd; // Use standard ZX palette for OSD over DS80 (default false = keep DS80 background)
    static bool     tape_timing_rg;
    static bool     tape_autostart;  // auto-play tape on load + after F11/boot re-mount (default true)
    static bool     rightSpace;
    static bool     wasd;
    enum BPType : uint8_t { BP_PC=0, BP_PORT_READ=1, BP_PORT_WRITE=2, BP_MEM_WRITE=3, BP_MEM_READ=4, BP_NONE=0xFF };
    struct BreakPoint { uint16_t addr = 0xFFFF; BPType type = BP_NONE; };
    static constexpr int MAX_BREAKPOINTS = 20;
    static BreakPoint breakPoints[MAX_BREAKPOINTS];
    static int numBreakPoints;
    // Per-type cached counts for fast-path skip
    static int numPcBP;
    static int numPortReadBP;
    static int numPortWriteBP;
    static int numMemWriteBP;
    static int numMemReadBP;
    static void recountBP() {
        numBreakPoints = numPcBP = numPortReadBP = numPortWriteBP = numMemWriteBP = numMemReadBP = 0;
        for (int i = 0; i < MAX_BREAKPOINTS; i++) {
            if (breakPoints[i].type == BP_NONE) continue;
            numBreakPoints++;
            switch (breakPoints[i].type) {
                case BP_PC: numPcBP++; break;
                case BP_PORT_READ: numPortReadBP++; break;
                case BP_PORT_WRITE: numPortWriteBP++; break;
                case BP_MEM_WRITE: numMemWriteBP++; break;
                case BP_MEM_READ: numMemReadBP++; break;
                default: break;
            }
        }
    }
    static bool hasBreakPoint(uint16_t addr, BPType type) {
        for (int i = 0; i < MAX_BREAKPOINTS; i++)
            if (breakPoints[i].addr == addr && breakPoints[i].type == type) return true;
        return false;
    }
    // Legacy: check any BP_PC at addr
    static bool hasBreakPoint(uint16_t addr) { return hasBreakPoint(addr, BP_PC); }
    static bool addBreakPoint(uint16_t addr, BPType type) {
        if (hasBreakPoint(addr, type)) return false;
        for (int i = 0; i < MAX_BREAKPOINTS; i++) {
            if (breakPoints[i].type == BP_NONE) {
                breakPoints[i] = {addr, type};
                recountBP();
                return true;
            }
        }
        return false;
    }
    static bool addBreakPoint(uint16_t addr) { return addBreakPoint(addr, BP_PC); }
    static bool removeBreakPoint(uint16_t addr, BPType type) {
        for (int i = 0; i < MAX_BREAKPOINTS; i++) {
            if (breakPoints[i].addr == addr && breakPoints[i].type == type) {
                breakPoints[i] = {0xFFFF, BP_NONE};
                recountBP();
                return true;
            }
        }
        return false;
    }
    static bool removeBreakPoint(uint16_t addr) { return removeBreakPoint(addr, BP_PC); }
    static void removeBreakPointAt(int idx) {
        if (idx >= 0 && idx < MAX_BREAKPOINTS) {
            breakPoints[idx] = {0xFFFF, BP_NONE};
            recountBP();
        }
    }
    static const char* bpTypeName(BPType t) {
        switch(t) {
            case BP_PC: return "PC";
            case BP_PORT_READ: return "PR";
            case BP_PORT_WRITE: return "PW";
            case BP_MEM_WRITE: return "MW";
            case BP_MEM_READ: return "MR";
            default: return "??";
        }
    }
    static uint8_t  joystick;
    static uint16_t joydef[14];
    static uint8_t  AluTiming;
    static uint8_t  ayConfig;
    static uint8_t  turbosound;
    static uint8_t  covox;
    static uint8_t  soundrive;          // 0=Off, 1=On, 2=Auto (Profi only)
    static bool soundriveEnabled();     // resolves Auto against current arch
    static uint8_t  gs_enabled;
    static uint8_t  gs_ram_size;
    static uint8_t  gs_clock;   // 0=12MHz 1=13MHz 2=14MHz 3=20MHz 4=24MHz
    static uint8_t  joy2cursor;
    static uint8_t  secondJoy;
    static uint8_t  kempstonPort;
    static uint8_t  throtling;
    static bool CursorAsJoy;
    static uint8_t scanlines;
    static uint8_t render;
    static uint8_t persist_slot;

    static bool TABasfire1; 

    static bool StartMsg;    

    static bool betadisk;       // TR-DOS interface enabled
    static bool trdosFastMode;
    static bool trdosAutoBoot;  // inject a "boot" file into TRD/SCL images that lack one
    static uint8_t trdosSoundLed; // 0=Off, 1=Led, 2=Sound, 3=Sound+Led
    static uint8_t trdosBios; // 0=5.03, 1=5.04TM, 2=5.05D, 3=Custom (flashable)
    // ALF cartridge: 0 = built-in default "Elf-1" (256KB, in flash); >0 = a cartridge
    // loaded into the shared flash region (gm_bank region), value = size in 16K banks.
    static uint8_t alfCartBanks;
    // Pending ALF cartridge to flash into the shared region at next boot (set by the
    // menu, reboot, then early-boot provisioner flashes it and clears this). Empty =
    // nothing pending. Deferred to boot because a large synchronous flash with
    // multicore_lockout deadlocks the HDMI ISR (same reason gm_bank is boot-flashed).
    static string alfCartPath;
    static bool driveWP[4];   // TR-DOS per-slot write protect (Drive A..D)
#if !PICO_RP2040
    static uint8_t esxdos;   // 0=OFF 1=DivMMC 2=DivIDE 3=DivSD
    // Unified hd0/hd1 image slots — [0]=hd0, [1]=hd1.
    // DivMMC uses hd0 only; DivIDE uses both.
    static string esxdos_hdf_image[2];
    static uint8_t multiface; // 0=OFF 1=ON: Multiface 128 (48K/128K; the NMI hotkey is its button)
    static uint8_t mb02;     // 0=OFF 1=ON (MB-02+ disk interface, mutually exclusive with TR-DOS/DivMMC)
    static bool mb02WP[4];   // MB-02+ per-slot write protect
    static uint8_t zxdisk;        // ZxDisk::Kind: Plus D / Opus / Interface 1 (48K/128K)
    static string zxdFile[12];    // their disks and cartridges (ZxDisk.cpp s_first); survive the interface being off
    static bool   zxdWP[4];       // write protect of the disk drives; a cartridge has its own flag
    static string mb02DiskFile[4]; // remembered MB-02+ disk paths; survive the interface being disabled
    static uint8_t mb02SoundLed;// MB-02+ disk sound & LED: 0=Off, 1=Led, 2=Sound, 3=Sound+Led
    static bool zcontroller; // Z-Controller SD on ports 0x77/0x57 (mutually exclusive with esxDOS/MB-02+)
    static uint8_t ide_scheme;   // IDE/HDD: 0=OFF 1=NEMO 2=PROFI (mutually exclusive with esxDOS DivMMC/DivIDE)
    static string ide_image[2];  // IDE hd0/hd1 image paths ([0]=master, [1]=slave)
    static uint16_t ide_chs[2][3]; // per-slot geometry override [C,H,S]; 0,0,0 = auto-detect
    static uint8_t zifi_enabled; // 0=Off, 1=ZiFi NIC
    // ZiFi UART pins: 0xFE = board default, 0xFF = OFF, else explicit TX/RX
    // (resolved via BoardPins). See BoardPins.h / Network → GPIO picker.
    static uint8_t zifi_tx_pin;
    static uint8_t zifi_rx_pin;
    // ESP-01 transport: 0=GPIO UART (zifi_tx_pin/rx_pin), 1=USB-CDC (CH340/CP210x/
    // FTDI dongle on the USB host port). RP2350 + KBDUSB only. See Network→ESP01.
    static uint8_t zifi_transport;
    static uint32_t zifi_baud;  // ESP-01S UART rate (115200 default; raised via AT+UART_CUR)
    static string wifi_ssid;
    static string wifi_pass;
    // WiFi master switch: owns host networking (FTP/SSH/WEB), is the prerequisite for
    // the ZiFi NIC, and (with a saved SSID) triggers the boot auto-connect. Fully
    // independent of the NIC — the NIC never brings WiFi up. Persisted in wifi.cfg
    // under the legacy key "autoconnect" so pre-existing configs migrate for free.
    static bool wifi_enabled;
    static signed char wifi_tz; // SNTP timezone offset in hours (wifi.cfg key "tz")
    // Network file-transfer client (Network → File transfer). Stored in wifi.cfg.
    // Passwords are NOT persisted (re-prompted each session).
    static string   net_host;   // last remote host
    static string   net_user;   // last username
    static uint16_t net_port;   // last port (0 = protocol default: 21 FTP / 22 SFTP)
    static uint8_t  net_proto;  // 0 = FTP, 1 = SFTP
    static string   net_dl_dir; // last SD folder a file was downloaded into
    static string   net_ul_dir; // last SD folder a file was uploaded from
    // Archive download catalog (Network → Download archive). Either a bare
    // "host"/"host:port" → dynamic /v1 server over plain HTTP, or a base URL with
    // a path (e.g. "drewpo28.github.io/pico-spec-catalog", https assumed) → static
    // GitHub-Pages tree fetched over TLS. See HttpCatalogFs. Empty = unset.
    static string   catalog_host;
    static uint16_t catalog_port; // dynamic mode only (0 = 80)
    // Last F5 browse location across ALL sources (so F5 reopens where you left off,
    // like the SD ALL_Path does). One global value, tab-separated:
    //   "L"                                   → Local (SD); path is ALL_Path
    //   "W\t<siteId>\t<path>"                  → Web catalog source + cur_path
    //   "R\t<host>\t<port>\t<proto>\t<user>\t<path>" → remote (match a saved remote)
    // Empty → none (F5 opens Local SD). Stored in wifi.cfg.
    static string   last_loc;
    static void loadWifiConfig();
    static void saveWifiConfig();

    // Saved FTP/SFTP connections (Network → F5 → Remote). Stored in
    // CONFIG_DIR/remotes.tsv, one tab-separated line per connection:
    //   proto \t host \t port \t user \t savepass \t pass \t alias \t path
    // The password is only written when savepass=1 (else re-prompted at connect). `alias`
    // is an optional display name (shown instead of user@host:port). `path` is an optional
    // start directory — on connect the browser cd's straight into it. (path is the last
    // field so older 7-field lines stay readable.)
    struct Remote {
        string   host, user, pass, alias, path;
        uint16_t port;
        uint8_t  proto;     // 0 = FTP, 1 = SFTP
        bool     savepass;
    };
    static const int MAX_REMOTES = 16;
    // Load saved remotes into `out` (array of `cap` entries). Returns count loaded.
    static int  loadRemotes(Remote* out, int cap);
    // Persist `count` remotes from `list` to remotes.tsv (overwrites).
    static void saveRemotes(const Remote* list, int count);
#endif
    
    static signed char aud_volume;
    static uint8_t audio_boost;

    // Video mode enum
    enum {
        VM_640x480_60  = 0,  // 640x480@60Hz (default)
        VM_640x480_50  = 1,  // 640x480@50Hz (arch-dependent timing)
        VM_720x480_60  = 2,  // 720x480@60Hz half border
        VM_720x576_50  = 3,  // 720x576@50Hz full border
    };

    static uint8_t hdmi_video_mode;
    static uint8_t vga_video_mode;

    static bool v_sync_enabled;
    static bool gigascreen_enabled;
    static uint8_t gigascreen_onoff; // 0=Off, 1=On, 2=Auto
#if !PICO_RP2040
    static bool ulaplus;
    static bool hdmi_dither;
#endif
    // Palette: 0=Default, 1=Grayscale
    static uint8_t palette;
    static uint8_t audio_driver;
    static bool byte_cobmect_mode;

    // «Байт» доп. ПЗУ (DD71) flip-flop: any access to the Kempston-decoded port
    // (#1F/#9F) toggles the DD66 substitution map between native and test state
    // (2 blocks at #3A00-#3AFF). Used by the built-in ROM memory test's switch
    // stub at #387A (IN A,(#9F); RET). Reset returns the machine to native.
    static void byteTestRomToggle();
    static void byteTestRomReset();

    static void savePendingVideoMode();
    static bool loadPendingVideoMode(uint8_t &hdmi_vm, uint8_t &vga_vm);
    static void clearPendingVideoMode();
    // At boot, after load() and before the video init. The first boot into a pending mode
    // marks the record; a boot that finds the mark knows that the one before never got to
    // the confirm dialog and goes back to the old mode. True = went back.
    static bool armPendingVideoMode();

    // Hotkey indices
    enum HotkeyId {
        HK_MAIN_MENU    =  0,
        HK_LOAD_SNA     =  1,
        HK_PERSIST_LOAD =  2,
        HK_PERSIST_SAVE =  3,
        HK_LOAD_ANY     =  4,
        HK_TAPE_PLAY    =  5,
        HK_TAPE_BROWSER =  6,
        HK_STATS        =  7,
        HK_VOL_DOWN     =  8,
        HK_VOL_UP       =  9,
        HK_HARD_RESET   = 10,
        HK_REBOOT       = 11,
        HK_MAX_SPEED    = 12,
        HK_PAUSE        = 13,
        HK_HW_INFO      = 14,
        HK_TURBO        = 15,
        HK_DEBUG        = 16,
        HK_DISK         = 17,
        HK_NMI          = 18,
        HK_RESET_TO     = 19,
        HK_USB_BOOT     = 20,
        HK_GIGASCREEN   = 21,
        HK_LED_TOGGLE   = 22,
        HK_POKE         = 23,
        HK_VIDMODE_60   = 24,
        HK_VIDMODE_50   = 25,
        HK_QUICK_LOAD   = 26,
        HK_QUICK_SAVE   = 27,
        HK_COUNT        = 28
    };

    struct HotkeyBinding {
        uint16_t vk;       // fabgl::VirtualKey cast to uint16_t; 0 = unassigned (VK_NONE)
        bool     alt;
        bool     ctrl;
        bool     readonly; // true = shown in dialog but not editable
    };
    static HotkeyBinding hotkeys[HK_COUNT];

    static void initHotkeys();  // fill hotkeys[] with compiled-in defaults
};

#endif // Config.h