#pragma once
// Hang recorder for boards without a debug probe (CMake -DHANG_LOG=ON, RP2040 only).
// Everything goes to /hang.txt in the root of the SD card: the state once a second, and
// after a freeze or a HardFault the place the stopped core stood at (see HangLog.cpp).
#ifndef HANG_LOG
#define HANG_LOG 0
#endif
#if HANG_LOG
#ifdef __cplusplus
extern "C" {
#endif
void hanglog_line(const char *s);    // from Debug::log: ring in RAM that survives a reset
void hanglog_start(void);            // core0, first statement of main()
void hanglog_boot(void);             // core0, right after setup(): write what the last run left
void hanglog_beat(void);             // core0, every input poll
void hanglog_core1(void);            // core1, every turn of its loop
#ifdef __cplusplus
}
#endif
#endif
