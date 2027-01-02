# Changelog

Versions without "release" were built from `main` only. "RP2350" marks what the RP2040 builds leave out.

## 1.2.44 - 2027-01-02 (release)

- MGT Plus D, Opus Discovery and ZX Interface 1 with eight Microdrives for the 48K and 128K machines (RP2350): Storage > Plus D / Opus / Microdrive, images .mgt, .opd / .opu and .mdr. One of them at a time, not together with esxDOS or MB-02+. Enter on such an image in the F5 browser puts it into drive 1 and switches the interface on
- The Multiface 128 works over them and saves to their disks and cartridges. With the Plus D on, the NMI hotkey asks which of the two buttons is meant
- The picture of the ZX Keyboard help takes 14 KB less flash

## 1.2.43 - 2027-01-02 (release)

- Multiface 128 for the 48K and 128K machines (RP2350): Storage > Multiface 128, its red button is the NMI hotkey (Alt+F10). Not together with esxDOS or MB-02+
- Gamepads: Select + Start opens and closes the menu, B is "back" in it. On an NES pad B was a second "enter" in the menu
- A new video mode that hangs before the "keep it?" question is undone on the next start
- Gigascreen (RP2350): the mixed colours are right again after a change of the palette
- ZIP files are unpacked with buffers of up to 8 KB where the memory allows, not 512 bytes

## 1.2.42 - 2026-12-31 (release)

- 48K machines on an RP2040 without a card and PSRAM have all 48 KB: there was no memory behind #C000-#FFFF
- Start without a card and PSRAM: the fill of the ZX pages read past the end of the page table

## 1.2.41 - 2026-12-31

- Without a card on an RP2040 a change of the machine, or of any other setting saved from a submenu, froze the emulator: the settings were also written to a copy in RAM, which nobody read, and the memory ran out. The copy is gone on all boards

## 1.2.40 - 2026-12-31

- RP2040: all boards start at 252 MHz, not 378. Not every RP2040 holds 378 MHz: a Murmulator 2 hung with it. It is still in the menu (Overclock > CPU frequency)
- Pentagon, Byte, Quorum, the Spanish and +2 machines, TR-DOS 5.03 / 5.04TM: code in the ROM runs faster. Without it a Pentagon on an RP2040 at 252 MHz did not reach full speed in the ROM
- The freeze recorder (`HANG_LOG`) and the CMake option `CPU_MHZ` are gone

## 1.2.39 - 2026-12-31

- HDMI without audio: the signal is coded as in 1.2.17 again (and in Murmulator OS). A USB capture device that showed "no signal" keeps the picture with it. The coding of 1.2.37 is only used while the sound goes over HDMI
- The build option `HDMI_TEST` is gone

## 1.2.38 - 2026-12-31

- Build option `HDMI_TEST` (off): goes through variants of the HDMI signal on its own, to see which one a receiver keeps

## 1.2.37 - 2026-12-31

- HDMI: plain areas of the picture no longer shift the signal level (every line of the white 48K screen did). Meant for capture devices that show "no signal" and monitors with streaks over white; ported from pico-speccy. The darkest and brightest levels move by 3-4% on HDMI

## 1.2.36 - 2026-12-30

- VGA / HDMI: hold H (HDMI), V (VGA) or A (autodetection) while the "Hold R" message is up, also without a picture. The choice is saved to the SD card and the board restarts
- The VGA / HDMI detection no longer leaves pull resistors on the HDMI clock pins
- `HANG_LOG` also records whether the HDMI output ran out of data

## 1.2.35 - 2026-12-30

- CMake option `-DCPU_MHZ=252` builds the RP2040 boards for 252 MHz. A Murmulator 2 whose RP2040 gets wrong words from the flash cache at 378 MHz hangs or restarts in a loop (at 252 MHz that board runs, checked on it)

## 1.2.34 - 2026-12-30

- VGA / HDMI: the second core no longer touches the flash once the picture runs. It polled from flash code all the time, and the HDMI line interrupt called `memset` there on every line. The crash of the second core on a Murmulator 2 is gone, the first core then crashed the same way (see 1.2.35)
- Flash speed back to what it was before 1.2.33: the board read it without errors at both speeds
- `HANG_LOG` also records where the second core stopped

## 1.2.33 - 2026-12-30

- RP2040 at 378 MHz: the flash was read at 63 MHz instead of 94.5 MHz (did not help, taken back in 1.2.34)

## 1.2.32 - 2026-12-30

- RP2040: Murmuzavr 4 / 8 MB no longer stops the board before the first picture. Where the heap has no room for the pages and the framebuffer, the machine starts without the extra pages
- Diagnostics: CMake option `HANG_LOG` (RP2040) writes the state once a second and the place of a freeze to `/hang.txt` on the SD card

## 1.2.31 - 2026-12-30 (release)

Most builds were not run on real boards.

New machines
- Leningrad-1 and Leningrad-2 (48K clones with their own memory waits, border and interrupt position)
- Quorum 64 (also with the original CP/M ROM), 128, 128+, 256 and 1024

Tape and storage
- SAVE from BASIC appends to `/saved.tap` on the SD card; without a card it goes out as sound
- Tape menu: Eject tape
- mp3 to wav: the length written to the WAV header was random
- SD writes and the DivMMC write response fixed; a mounted ZIP is no longer overwritten by the next one

Keyboard, mouse, gamepads
- Mouse wheel and middle button on the Kempston mouse port
- USB mice, joysticks and gamepads are decoded by their own HID description
- PS/2 keyboard finds its way back after a lost bit; key auto-repeat as on a PC
- USB hubs: more devices are recognised behind them
- Kempston: Select reaches the guest (bit 6)

Sound
- HDMI audio reworked: recommended clock values, sound during vertical sync too, no doubled packets (RP2350)
- HDMI audio chosen with a VGA monitor: the sound goes to the normal output instead of nowhere
- AY stereo BAC and CBA, DC offset removed from the output
- Byte: timer modes corrected, original ROM dumps
- PCM5122 on RP2350-PiZero is a separate file again

Network
- ZX UNO UART: status bits are in their real places (issue 59)

Builds
- RP2040 builds are back, PICO-PC and Pico DV included
- TV-SOFT on Murmulator with SPI PSRAM: the I2S DAC was left without sound
- MIDI output of Pico DV moved to GPIO 20
- Esc closes the About window again

## 1.2.28 - 2026-07-21

- Karabas-Pro: selectable ROM sets (Original, ROMain, PQDOS, Flash Tool, FDImage), Menu key hotkeys, serial mouse, ZX UNO UART, larger clock memory (RP2350)
- Own default configuration ("Save as Default"), factory reset options
- Hardware info: live uptime; F5 browser: switching between SD and USB
- Boards with Puya flash start
- FDI copy protection: physically damaged sectors stay damaged (RP2350)
- Murmuzavr: the chosen size is remembered and leaves PSRAM for the rest
- Built-in MIDI synths understand GM System On

## 1.2.27 - 2026-07-07

- Intermittent hang at boot fixed
- Less memory used on RP2040
- Network speed test

## 1.2.26 - 2026-07-03

- USB flash drives as a second disk, or the only one when there is no SD card (RP2350)
- ESP-01S over a USB serial dongle (RP2350)
- SD card inserted after boot is mounted
- General Sound clock changes on the fly
- SPI PSRAM: both cores can use it at once; this damaged General Sound samples
- Factory reset with on-screen prompts, USB keyboard too

## 1.2.25 - 2026-07-01

- Memory Info menu
- FTP transfers no longer end short without a message
- TD0 images: less stack used

## 1.2.24 - 2026-06-26

- GM.DLS wavetable MIDI synth with a sound bank from SD (RP2350)
- ALF TV Game: any cartridge from the SD card (RP2350)
- Selectable TR-DOS ROM: 5.03, 5.04TM, 5.05D or custom

## 1.2.23 - 2026-06-20

- Remote files, web archives and saved connections in the F5 browser (RP2350)
- Tape auto-start on load; the tape and MB-02+ disks are remembered

## 1.2.22 - 2026-06-16

- FTP server for the SD card, web archives over HTTPS (RP2350)
- TR-DOS auto-boot for images without a boot file (RP2350)
- ATAPI CD-ROM images (RP2350)

## 1.2.21 - 2026-06-12

- ZiFi network interface on an ESP-01S, FTP / SFTP / SSH client, clock with network time (RP2350)
- HDMI audio at 48 kHz (RP2350)
- Analog triggers of gamepads, stereo Covox

## 1.2.20 - 2026-06-08

- SounDrive
- IDE and SD card indicators, SD and PSRAM speed test
- HDMI signal better balanced

## 1.2.19 - 2026-06-04

- Scanlines with five brightness levels
- More reliable PSRAM detection
- TR-DOS joystick conflict on port #1F fixed

## 1.2.18 - 2026-05-18

- Profi 1024K with CP/M, DS80 512x240 video and IDE disks (RP2350)
- TD0 (Teledisk) images
- On-screen indicators of hardware activity, volume boost
- General Sound clock setting
- Gigascreen Off / On / Auto frees its memory when off (RP2350)
- 720x576@60Hz video mode removed: it did not work

## Earlier releases

| Version | Date | Title |
|---|---|---|
| 1.2.17 | 2026-05-14 | Bug-fix + HID VID:PID = 0810:0001 support |
| 1.2.K | 2025-12-25 | Bug-fix |
| 1.2.J | 2025-11-08 | Gigascreen / Murmuzavr / bug-fix |
| 1.2.G | 2025-10-02 | Updated wd1793 driver / autodetections / HW TS |
| 1.2.C | 2025-05-22 | Bug-fix, WASD/PO->WASD/KL |
| 1.2.B | 2025-05-17 | Butter PSRAM / PiZero / PICO-PC / USB-kbd bug-fix |
| 1.2.9 | 2025-03-26 | Sound redesigned |
| 1.2.7 | 2025-01-29 | Bug-fix, overclocking |
| 1.2.6 | 2025-01-06 | TV-soft out |
| 1.2.5 | 2024-12-29 | USB HID kbd, joystick, mouse |
| 1.2.4 | 2024-12-26 | TFT+i2s |

Older ones: [Releases](https://github.com/DnCraptor/pico-spec/releases).
