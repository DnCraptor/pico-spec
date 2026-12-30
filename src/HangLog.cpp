#include "HangLog.h"
#if HANG_LOG
#if !PICO_RP2040
#error "HANG_LOG is written for the RP2040 builds"
#endif
#include <cstdio>
#include <cstring>
#include <pico/stdlib.h>
#include <hardware/clocks.h>
#include <hardware/exception.h>
#include <hardware/irq.h>
#include <hardware/pio.h>
#include <hardware/structs/psm.h>
#include <hardware/structs/timer.h>
#include <hardware/structs/watchdog.h>
#include <hardware/sync.h>
#include <hardware/timer.h>
#include <hardware/watchdog.h>
#include "Config.h"
#include "CPU.h"
#include "ESPectrum.h"
#include "FileUtils.h"
#include "Video.h"
#include "Z80_JLS/z80.h"

extern "C" size_t getLargestAllocatable(void);
extern size_t getFreeHeap(void);
extern "C" bool usb_keyboard_mounted(void);
extern volatile uint32_t g_tusb_assert_count;
extern "C" volatile uint32_t rp2usb_stale_avail_fixups;
extern uint8_t link_i2s_code;
extern bool is_i2s_enabled;
extern "C" uint8_t linkVGA01;
extern bool SELECT_VGA;
#ifdef VGA_HDMI
extern "C" volatile uint32_t hdmi_irq_max_gap_us;
#endif

#define HANG_FILE   "/hang.txt"
#define MAGIC       0x48414E47u
#define FREEZE_US   6000000u

enum { C_NONE, C_FREEZE, C_FAULT, C_MASKED };

// Survives a watchdog reset and the reset button, not a power cycle.
struct Rec {
    uint32_t magic, cause, core, ms, exc, sp, frame[8], hi[4], stack[32], beats, turns;
    uint32_t head;
    char     ring[512];
};
static Rec __uninitialized_ram(rec);        // after the braces the attribute went to the type: .bss

static volatile uint32_t beats, turns;
static volatile bool armed, fired;
static bool ready;

static void valid(void) {
    if (rec.magic == MAGIC && rec.head < sizeof(rec.ring) && rec.cause <= C_MASKED) return;
    memset(&rec, 0, sizeof(rec));
    rec.magic = MAGIC;
}

void hanglog_line(const char *s) {
    if (get_core_num() || !ready) return;       // one writer
    char t[12];
    snprintf(t, sizeof(t), "%u ", (unsigned)(time_us_32() / 1000));
    for (const char *p : { (const char *)t, s })
        for (; *p; ++p) { rec.ring[rec.head] = *p; rec.head = (rec.head + 1) % sizeof(rec.ring); }
    rec.ring[rec.head] = '\n'; rec.head = (rec.head + 1) % sizeof(rec.ring);
}

static void __attribute__((noinline)) __not_in_flash_func(reset)(void) {
    psm_hw->wdsel = PSM_WDSEL_BITS & ~(PSM_WDSEL_ROSC_BITS | PSM_WDSEL_XOSC_BITS);
    watchdog_hw->scratch[4] = 0;                // the regular way through the boot ROM
    hw_set_bits(&watchdog_hw->ctrl, WATCHDOG_CTRL_TRIGGER_BITS);
    for (;;) tight_loop_contents();
}

// Runs above every other interrupt, on the stack of whatever it stopped.
extern "C" void __not_in_flash_func(hanglog_capture)(uint32_t *f, uint32_t exc) {
    const bool fault = __get_current_exception() == 3;
    if (rec.cause == C_NONE) {
        rec.cause = fault ? C_FAULT : C_FREEZE;
        rec.core = *(volatile uint32_t *)0xD0000000u;
        rec.ms = timer_hw->timerawl / 1000u;
        rec.exc = exc;
        rec.sp = (uint32_t)(uintptr_t)f;
        rec.beats = beats; rec.turns = turns;
        if (rec.sp >= 0x20000000u && rec.sp <= 0x20042000u - 32u) {
            for (int i = 0; i < 8; ++i) rec.frame[i] = f[i];
            for (int i = 0; i < 4; ++i) rec.hi[i] = f[i - 4];     // pushed by entry()
            for (int i = 0; i < 32; ++i)
                rec.stack[i] = rec.sp + 32 + i * 4 < 0x20042000u ? f[8 + i] : 0;
        }
        reset();
    }
    for (;;) tight_loop_contents();             // failed before hanglog_boot() could write the first one
}

static void __attribute__((naked)) __not_in_flash_func(entry)(void) {
    __asm volatile (
        "mov  r1, lr\n"
        "mrs  r0, msp\n"
        "push {r4-r7}\n"
        "ldr  r2, =hanglog_capture\n"
        "bx   r2\n"
        ".ltorg\n");
}

static FIL *fopenA(void) { return FileUtils::fsMount ? fopen2(HANG_FILE, FA_WRITE | FA_OPEN_APPEND) : nullptr; }
static void put(FIL *f, const char *s) { UINT bw; f_write(f, s, strlen(s), &bw); }

void hanglog_start(void) {
    valid();
    ready = true;
    exception_set_exclusive_handler(HARDFAULT_EXCEPTION, entry);
}

void hanglog_boot(void) {
    char b[160];
    const bool after = rec.cause != C_NONE;
    if (FIL *f = fopenA()) {
        if (after) {
            static const char *const why[] = { "", "FREEZE", "HARDFAULT", "FREEZE, interrupts off" };
            snprintf(b, sizeof(b), "\n*** %s core%u at %u ms, beats %u turns %u\nexc %08x sp %08x",
                     why[rec.cause], (unsigned)rec.core, (unsigned)rec.ms, (unsigned)rec.beats,
                     (unsigned)rec.turns, (unsigned)rec.exc, (unsigned)rec.sp);
            put(f, b);
            static const char *const nm[] = { "r0", "r1", "r2", "r3", "r12", "lr", "pc", "psr" };
            for (int i = 0; i < 8; ++i) { snprintf(b, sizeof(b), " %s %08x", nm[i], (unsigned)rec.frame[i]); put(f, b); }
            snprintf(b, sizeof(b), "\nr4 %08x r5 %08x r6 %08x r7 %08x", (unsigned)rec.hi[0], (unsigned)rec.hi[1], (unsigned)rec.hi[2], (unsigned)rec.hi[3]);
            put(f, b);
            put(f, "\nstack");
            for (uint32_t w : rec.stack) { snprintf(b, sizeof(b), " %08x", (unsigned)w); put(f, b); }
        }
        put(f, "\n--- log up to here (the end of the run before, then this one)\n");
        UINT bw;
        for (uint32_t i = 0; i < sizeof(rec.ring); ++i) {
            const char c = rec.ring[(rec.head + i) % sizeof(rec.ring)];
            if (c) f_write(f, &c, 1, &bw);
        }
        snprintf(b, sizeof(b), "--- %s reset %s, detect %02x %s, i2s %02x/%d, clk %u, arch %s %s, vm %u/%u, heap %u/%u\n",
                 PORT_VERSION, watchdog_hw->reason ? "watchdog" : "power/button", linkVGA01, SELECT_VGA ? "VGA" : "HDMI",
                 link_i2s_code, (int)is_i2s_enabled, (unsigned)(clock_get_hz(clk_sys) / 1000000),
                 Config::arch.c_str(), Config::romSet.c_str(), Config::hdmi_video_mode, Config::vga_video_mode,
                 (unsigned)getFreeHeap(), (unsigned)getLargestAllocatable());
        put(f, b);
        fclose2(f);
    }
    rec.cause = C_NONE;
    if (after) return;                          // the second freeze stays on the screen
    hardware_alarm_claim(1);                    // forced by core1, never armed (TV-SOFT owns alarm 2)
    irq_set_exclusive_handler(TIMER_IRQ_1, entry);
    irq_set_priority(TIMER_IRQ_1, 0);
    hw_set_bits(&timer_hw->inte, 1u << 1);
    irq_set_enabled(TIMER_IRQ_1, true);
    hardware_alarm_claim(0);                    // the same for core1, forced by core0
    irq_set_exclusive_handler(TIMER_IRQ_0, entry);
    hw_set_bits(&timer_hw->inte, 1u << 0);
    armed = true;
}

void hanglog_beat(void) {
    ++beats;
    static uint32_t next = 0, n = 0;
    const uint32_t now = time_us_32();
    if (n >= 60 || (int32_t)(now - next) < 0) return;
    next = now + 1000000u;
    ++n;
    static uint32_t c1 = 0, still = 0;          // core1 has stopped: have it record where
    still = turns == c1 ? still + 1 : 0;
    c1 = turns;
    if (armed && still == 3) hw_set_bits(&timer_hw->intf, 1u << 0);
    if (armed && still == 4) {                  // it takes no interrupts: leave the record without an address
        rec.cause = C_MASKED; rec.core = 1; rec.ms = now / 1000; rec.beats = beats; rec.turns = turns;
        memset(rec.frame, 0, sizeof(rec.frame)); memset(rec.stack, 0, sizeof(rec.stack)); memset(rec.hi, 0, sizeof(rec.hi));
        reset();
    }
    // Bits 0-3: the state machines of pio0 which ran out of data. The HDMI serializer is 0,
    // the address converter (1) always waits.
    const uint32_t stall = (pio0->fdebug >> PIO_FDEBUG_TXSTALL_LSB) & 15u;
    pio0->fdebug = stall << PIO_FDEBUG_TXSTALL_LSB;
    uint32_t gap = 0;
#ifdef VGA_HDMI
    gap = hdmi_irq_max_gap_us; hdmi_irq_max_gap_us = 0;
#endif
    if (FIL *f = fopenA()) {
        char b[192];
        snprintf(b, sizeof(b), "%u ms frm %u z80 %04x paused %d heap %u/%u core1 %u usbkbd %d tusb %u/%u stall %x gap %u\n",
                 (unsigned)(now / 1000), (unsigned)VIDEO::framecnt, (unsigned)Z80::getRegPC(), (int)CPU::paused,
                 (unsigned)getFreeHeap(), (unsigned)getLargestAllocatable(), (unsigned)turns,
                 (int)usb_keyboard_mounted(), (unsigned)g_tusb_assert_count, (unsigned)rp2usb_stale_avail_fixups,
                 (unsigned)stall, (unsigned)gap);
        put(f, b);
        fclose2(f);
    }
}

static void __attribute__((noinline)) core0_masked(uint32_t now) {
    rec.cause = C_MASKED;                       // core0 did not take the interrupt either
    rec.core = 0; rec.ms = now / 1000; rec.beats = beats; rec.turns = turns;
    memset(rec.frame, 0, sizeof(rec.frame)); memset(rec.stack, 0, sizeof(rec.stack)); memset(rec.hi, 0, sizeof(rec.hi));
    reset();
}

// In RAM like the rest of core1's loop
void __not_in_flash_func(hanglog_core1)(void) {
    static uint32_t seen, since;
    static bool irq_on;
    ++turns;
    if (!armed) return;
    if (!irq_on) {                              // each core has its own NVIC
        irq_on = true;
        *(io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_IPR0_OFFSET) &= ~(0xffu << (8 * TIMER_IRQ_0));
        *(io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ISER_OFFSET) = 1u << TIMER_IRQ_0;
    }
    const uint32_t now = timer_hw->timerawl;
    if (beats != seen || !since) { seen = beats; since = now ? now : 1; return; }
    if (now - since < FREEZE_US) return;
    if (!fired) { fired = true; hw_set_bits(&timer_hw->intf, 1u << 1); since = now - FREEZE_US + 500000u; return; }
    core0_masked(now);
}
#endif
