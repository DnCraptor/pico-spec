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

#include <string>
#include <algorithm>
#include <sys/stat.h>
#include "errno.h"

using namespace std;

#include "FileUtils.h"
#include "Config.h"
#include "ESPectrum.h"
#include "CPU.h"
#include "Video.h"
#include "messages.h"
#include "OSDMain.h"
#include <math.h>
#include "Z80_JLS/z80.h"
#include "Tape.h"
#include "wd1793.h"
#if !PICO_RP2040
#include "MB02.h"
#include "ZxDisk.h"
#include "DivMMC.h"
#endif

#define MENU_MAX_ROWS 17

// Scroll
#define UP true
#define DOWN false

extern Font Font6x8;

// Get real row number for a virtual one
unsigned short OSD::menuRealRowFor(uint8_t virtual_row_num) { return begin_row + virtual_row_num - 1; }

// // Get real row number for a virtual one
// bool OSD::menuIsSub(uint8_t virtual_row_num) { 
//     string line = rowGet(menu, menuRealRowFor(virtual_row_num));
//     int n = line.find(ASCII_TAB);
//     if (n == line.npos) return false;
//     return (line.substr(n+1).find(">") != line.npos);
// }

// Menu relative AT
void OSD::menuAt(short int row, short int col) {
    if (col < 0)
        col = cols - 2 - col;
    if (row < 0)
        row = virtual_rows - 2 - row;
    VIDEO::vga.setCursor(x + 1 + (col * OSD_FONT_W), y + 1 + (row * OSD_FONT_H));
}

// Print a virtual row
void OSD::menuPrintRow(uint8_t virtual_row_num, uint8_t line_type) {

    uint8_t margin;

    string line = rowGet(menu, menuRealRowFor(virtual_row_num));

    // Check for dimmed marker (readonly hotkey entries etc.)
    bool dimmed = (!line.empty() && line[0] == '\x01');
    if (dimmed) line.erase(0, 1);

    switch (line_type) {
    case IS_TITLE:
        VIDEO::vga.setTextColor(zxColor(7, 1), zxColor(0, 0));
        margin = 2;
        break;
    case IS_FOCUSED:
        VIDEO::vga.setTextColor(dimmed ? zxColor(7, 0) : zxColor(0, 1), dimmed ? zxColor(5, 0) : zxColor(5, 1));
        margin = (real_rows > virtual_rows ? 3 : 2);
        break;
    default:
        VIDEO::vga.setTextColor(dimmed ? zxColor(7, 0) : zxColor(0, 1), dimmed ? zxColor(7, 1) : zxColor(7, 1));
        margin = (real_rows > virtual_rows ? 3 : 2);
    }

    if (line.find(ASCII_TAB) != line.npos) {
        string left = line.substr(0, line.find(ASCII_TAB));
        string right = line.substr(line.find(ASCII_TAB) + 1);
        // If an unrelated (non-hotkey) line is wider than the hotkey column
        // needs, cols grows past tab_col+max_right — shift the WHOLE hotkey
        // block right by that same "extra" so every hotkey row stays aligned
        // to the same column (only the block's position changes, not its
        // internal alignment), instead of right-flushing each row on its own
        // (which would stagger start columns whenever hotkey text lengths differ,
        // e.g. "A+F5" vs "A+F10").
        int hotkey_extra = (int)cols - ((int)tab_col + (int)max_right + 2);
        if (hotkey_extra < 0) hotkey_extra = 0;
        if (!right.empty() && right[0] != '[' && right != ">" && right != " >") {
            // hotkey — left-align at tab_col (+ extra, see above)
            int pad = (int)tab_col - (int)left.length() + hotkey_extra;
            if (pad < 1) pad = 1;
            line = left + string(pad, ' ') + right;
        } else if ((right == ">" || right == " >") && tab_col > 2) {
            // submenu arrow in menu with hotkeys — align with hotkey ">" position
            int pad = (int)tab_col + (int)max_right - (int)right.length() - (int)left.length() + hotkey_extra;
            if (pad < 1) pad = 1;
            line = left + string(pad, ' ') + right;
        } else {
            // options or submenu arrow — right-align
            int pad = cols - margin - left.length() - right.length();
            line = left + string(pad > 0 ? pad : 1, ' ') + right;
        }
    }

    menuAt(virtual_row_num, 0);

    VIDEO::vga.print(" ");

    if (line.substr(0,9) == "ESPectrum") {
        VIDEO::vga.setTextColor(zxColor(16,0), zxColor(0, 0));
        VIDEO::vga.print("ESP");        
        VIDEO::vga.setTextColor(zxColor(7, 1), zxColor(0, 0));        
        VIDEO::vga.print(("ectrum " + Config::arch).c_str());
        for (uint8_t i = line.length(); i < (cols - margin); i++)
            VIDEO::vga.print(" ");
    } else {
        if (line.length() < cols - margin) {
        VIDEO::vga.print(line.c_str());
        for (uint8_t i = line.length(); i < (cols - margin); i++)
            VIDEO::vga.print(" ");
        } else {
            VIDEO::vga.print(line.substr(0, cols - margin).c_str());
        }
    }

    VIDEO::vga.print(" ");

}

// Draw the complete menu
void OSD::WindowDraw() {

    // Set font
    VIDEO::vga.setFont(Font6x8);

    if (menu_level == 0) VIDEO::SaveRect.clear();

    if (menu_saverect) {
        // Save backbuffer data
        VIDEO::SaveRect.save(x, y, w, h);
    }

    // Menu border
    VIDEO::vga.rect(x, y, w, h, zxColor(0, 0));

    // Title
    PrintRow(0, IS_TITLE);

    // Rainbow
    unsigned short rb_y = y + 8;
    unsigned short rb_paint_x = x + w - 30;
    uint8_t rb_colors[] = {2, 6, 4, 5};
    for (uint8_t c = 0; c < 4; c++) {
        for (uint8_t i = 0; i < 5; i++) {
            VIDEO::vga.line(rb_paint_x + i, rb_y, rb_paint_x + 8 + i, rb_y - 8, zxColor(rb_colors[c], 1));
        }
        rb_paint_x += 5;
    }

}

// Run a new menu
unsigned short OSD::menuRun(const string& new_menu) {

    fabgl::VirtualKeyItem Menukey;    

    menu = new_menu;

    // Rows
    real_rows = rowCount(menu);
    virtual_rows = (real_rows > MENU_MAX_ROWS ? MENU_MAX_ROWS : real_rows);
    // begin_row = last_begin_row = last_focus = focus = 1;

    // Columns
    cols = 0;
    tab_col = 0;
    uint8_t col_count = 0;
    max_right = 0;
    uint8_t cols_arrow = 0; // longest left part of ">" lines (no hotkey)
    for (unsigned short i = 0; i < menu.length(); i++) {
        // Dim marker \x01 is stripped at render time — don't count it here
        // or rows would appear 1 column wider than what is actually drawn.
        if (menu.at(i) == '\x01') continue;
        if (menu.at(i) == ASCII_TAB) {
            // measure right part length (only for hotkey lines, not ">" or "[...]")
            unsigned short j = i + 1;
            if (j < menu.length() && menu.at(j) != '>' && menu.at(j) != ' ' && menu.at(j) != '[') {
                if (col_count > tab_col) {
                    tab_col = col_count;
                }
                if (col_count > cols) {
                    cols = col_count;
                }
                uint8_t right_len = 0;
                while (j < menu.length() && menu.at(j) != ASCII_NL) { right_len++; j++; }
                if (right_len > max_right) max_right = right_len;
            } else {
                if (col_count > cols_arrow) cols_arrow = col_count;
                while (j < menu.length() && menu.at(j) != ASCII_NL) j++;
            }
            i = j;
            col_count = 0;
        } else if (menu.at(i) == ASCII_NL) {
            if (col_count > cols) {
                cols = col_count;
            }
            col_count = 0;
        }
        col_count++;
    }
    tab_col += 2; // min gap between label and hotkey
    // for menus without hotkeys, arrow lines determine width
    if (max_right == 0 && cols_arrow > cols) cols = cols_arrow;
    cols += 6;
    if (max_right > 0) {
        // menu has hotkeys — ensure cols fits them
        uint8_t tab_width = tab_col + max_right + 2;
        if (tab_width > cols) cols = tab_width;
    }
    cols = (cols > 36 ? 36 : cols);

    // Size
    w = (cols * OSD_FONT_W) + 2;
    h = (virtual_rows * OSD_FONT_H) + 2 + (!menu_footer.empty() ? OSD_FONT_H : 0);

    // Position
    if (menu_level == 0) {
        x = (Config::aspect_16_9 ? 24 : 8);
        y = 8;
    } else {
        x = (Config::aspect_16_9 ? 24 : 8) + (60 * menu_level);
        if (x + w > scrW) x = scrW - w;
        if (menu_saverect) {
            y += (8 + (8 * menu_prevopt));
            if (y + h >= scrH) y = scrH - h;
            prev_y[menu_level] = y;
        } else {
            y = prev_y[menu_level];
        }
    }

    WindowDraw(); // Draw menu outline

    // Draw footer hint line if set
    if (!menu_footer.empty()) {
        int fy = y + 1 + virtual_rows * OSD_FONT_H;
        VIDEO::vga.fillRect(x + 1, fy, w - 2, OSD_FONT_H, zxColor(5, 1));
        VIDEO::vga.setTextColor(zxColor(0, 1), zxColor(5, 1));
        VIDEO::vga.setCursor(x + OSD_FONT_W, fy);
        string fs = menu_footer;
        if ((int)fs.length() > cols - 2) fs = fs.substr(0, cols - 2);
        while ((int)fs.length() < cols - 2) fs += ' ';
        VIDEO::vga.print(fs.c_str());
    }

    // Calculate begin_row so menu_curopt is visible
    if (menu_saverect || begin_row + virtual_rows - 1 > real_rows || begin_row < 1) {
        // First open or begin_row invalid for this menu: recalculate
        if (menu_curopt >= virtual_rows) {
            begin_row = menu_curopt - virtual_rows + 2;
            if (begin_row + virtual_rows - 1 > real_rows)
                begin_row = real_rows - virtual_rows + 1;
        } else {
            begin_row = 1;
        }
    }
    // Ensure focus is within visible range
    focus = menu_curopt - begin_row + 1;
    if (focus < 1) { focus = 1; begin_row = menu_curopt; }
    if (focus >= virtual_rows) { begin_row = menu_curopt - virtual_rows + 2; focus = virtual_rows - 1; }
    last_begin_row = last_focus = 0;

    menuRedraw(); // Draw menu content

    while (1) {
        // Process external keyboard
        if (ESPectrum::PS2Controller.keyboard()->virtualKeyAvailable()) {
            if (ESPectrum::readKbd(&Menukey)) {
                if (!Menukey.down) continue;
                if (is_up(Menukey.vk)) {
                    if (focus == 1 and begin_row > 1) {
                        menuScroll(DOWN);
                    } else {
                        last_focus = focus;
                        focus--;
                        if (focus < 1) {
                            focus = virtual_rows - 1;
                            last_begin_row = begin_row;
                            begin_row = real_rows - virtual_rows + 1;
                            menuRedraw();
                            menuPrintRow(focus, IS_FOCUSED);
                        }
                        else {
                            menuPrintRow(focus, IS_FOCUSED);
                            menuPrintRow(last_focus, IS_NORMAL);
                        }
                    }
                    click();
                } else if (is_down(Menukey.vk)) {
                    if (focus == virtual_rows - 1 && virtual_rows + begin_row - 1 < real_rows) {                
                        menuScroll(UP);
                    } else {
                        last_focus = focus;
                        focus++;
                        if (focus > virtual_rows - 1) {
                            focus = 1;
                            last_begin_row = begin_row;
                            begin_row = 1;
                            menuRedraw();
                            menuPrintRow(focus, IS_FOCUSED);
                        }
                        else {
                            menuPrintRow(focus, IS_FOCUSED);
                            menuPrintRow(last_focus, IS_NORMAL);                
                        }
                    }
                    click();
                } else if (Menukey.vk == fabgl::VK_PAGEUP) {
                    if (begin_row > virtual_rows) {
                        focus = 1;
                        begin_row -= virtual_rows - 1;
                    } else {
                        focus = 1;
                        begin_row = 1;
                    }
                    menuRedraw();
                    click();
                } else if (Menukey.vk == fabgl::VK_PAGEDOWN) {
                    if (real_rows - begin_row  - virtual_rows > virtual_rows) {
                        focus = 1;
                        begin_row += virtual_rows - 1;
                    } else {
                        focus = virtual_rows - 1;
                        begin_row = real_rows - virtual_rows + 1;
                    }
                    menuRedraw();
                    click();
                } else if (is_home(Menukey.vk)) {
                    focus = 1;
                    begin_row = 1;
                    menuRedraw();
                    click();
                } else if (Menukey.vk == fabgl::VK_END) {
                    focus = virtual_rows - 1;
                    begin_row = real_rows - virtual_rows + 1;
                    menuRedraw();
                    click();
                } else if (is_enter(Menukey.vk)) {
                    click();
                    menu_prevopt = menuRealRowFor(focus);
                    menu_del_pressed = false;
                    menu_rename_pressed = false;
                    menu_quicksave_pressed = false;
                    menu_quickload_pressed = false;
                    menu_footer = "";
                    return menu_prevopt;
                } else if (Menukey.vk == fabgl::VK_F8 || Menukey.vk == fabgl::VK_DELETE) {
                    click();
                    menu_prevopt = menuRealRowFor(focus);
                    menu_del_pressed = true;
                    menu_rename_pressed = false;
                    menu_quicksave_pressed = false;
                    menu_quickload_pressed = false;
                    menu_footer = "";
                    return menu_prevopt;
                } else if (Menukey.vk == fabgl::VK_F4) {
                    click();
                    menu_prevopt = menuRealRowFor(focus);
                    menu_del_pressed = false;
                    menu_rename_pressed = false;
                    menu_quicksave_pressed = true;
                    menu_quickload_pressed = false;
                    menu_footer = "";
                    return menu_prevopt;
                } else if (Menukey.vk == fabgl::VK_F3) {
                    click();
                    menu_prevopt = menuRealRowFor(focus);
                    menu_del_pressed = false;
                    menu_rename_pressed = false;
                    menu_quicksave_pressed = false;
                    menu_quickload_pressed = true;
                    menu_footer = "";
                    return menu_prevopt;
                } else if (Menukey.vk == fabgl::VK_F6) {
                    click();
                    menu_prevopt = menuRealRowFor(focus);
                    menu_del_pressed = false;
                    menu_rename_pressed = true;
                    menu_footer = "";
                    return menu_prevopt;
                } else if (is_back(Menukey.vk)) {
                    if (menu_level != 0) {
                        // Restore backbuffer data
                        VIDEO::SaveRect.restore_last();
                        menu_saverect = false;
                    }
                    click();
                    menu_footer = "";
                    return 0;
                }
            }
        }
        sleep_ms(5);
    }
}

// Run a new menu
unsigned short OSD::simpleMenuRun(const string& new_menu, uint16_t posx, uint16_t posy, uint8_t max_rows, uint8_t max_cols) {

    fabgl::VirtualKeyItem Menukey;    

    menu = new_menu;

    x = posx;
    y = posy;

    // Rows
    real_rows = rowCount(menu);
    virtual_rows = real_rows > max_rows ? max_rows : real_rows;

    // Columns
    cols = max_cols;

    // Size
    w = (cols * OSD_FONT_W) + 2;
    h = (virtual_rows * OSD_FONT_H) + 2;

    // Set font
    VIDEO::vga.setFont(Font6x8);

    if (menu_saverect) {
        if (menu_level == 0) VIDEO::SaveRect.clear();
        // Save backbuffer data
        VIDEO::SaveRect.save(x, y, w, h);
    }

    // Menu border
    VIDEO::vga.rect(x, y, w, h, zxColor(0, 0));

    // Title
    PrintRow(0, IS_TITLE);

    begin_row = 1;
    focus = menu_curopt;        
    last_begin_row = last_focus = 0;

    menuRedraw(); // Draw menu content

    while (1) {
        // Process external keyboard
        if (ESPectrum::PS2Controller.keyboard()->virtualKeyAvailable()) {
            if (ESPectrum::readKbd(&Menukey)) {
                if (!Menukey.down) continue;
                if (is_up(Menukey.vk)) {
                    if (focus == 1 and begin_row > 1) {
                        menuScroll(DOWN);
                    } else {
                        last_focus = focus;
                        focus--;
                        if (focus < 1) {
                            focus = virtual_rows - 1;
                            last_begin_row = begin_row;
                            begin_row = real_rows - virtual_rows + 1;
                            menuRedraw();
                            menuPrintRow(focus, IS_FOCUSED);
                        }
                        else {
                            menuPrintRow(focus, IS_FOCUSED);
                            menuPrintRow(last_focus, IS_NORMAL);
                        }
                    }
                    click();
                } else if (is_down(Menukey.vk)) {
                    if (focus == virtual_rows - 1 && virtual_rows + begin_row - 1 < real_rows) {                
                        menuScroll(UP);
                    } else {
                        last_focus = focus;
                        focus++;
                        if (focus > virtual_rows - 1) {
                            focus = 1;
                            last_begin_row = begin_row;
                            begin_row = 1;
                            menuRedraw();
                            menuPrintRow(focus, IS_FOCUSED);
                        }
                        else {
                            menuPrintRow(focus, IS_FOCUSED);
                            menuPrintRow(last_focus, IS_NORMAL);                
                        }
                    }
                    click();
                } else if (Menukey.vk == fabgl::VK_PAGEUP) {
                    if (begin_row > virtual_rows) {
                        focus = 1;
                        begin_row -= virtual_rows - 1;
                    } else {
                        focus = 1;
                        begin_row = 1;
                    }
                    menuRedraw();
                    click();
                } else if (Menukey.vk == fabgl::VK_PAGEDOWN) {
                    if (real_rows - begin_row  - virtual_rows > virtual_rows) {
                        focus = 1;
                        begin_row += virtual_rows - 1;
                    } else {
                        focus = virtual_rows - 1;
                        begin_row = real_rows - virtual_rows + 1;
                    }
                    menuRedraw();
                    click();
                } else if (is_home(Menukey.vk)) {
                    focus = 1;
                    begin_row = 1;
                    menuRedraw();
                    click();
                } else if (Menukey.vk == fabgl::VK_END) {
                    focus = virtual_rows - 1;
                    begin_row = real_rows - virtual_rows + 1;
                    menuRedraw();
                    click();
                } else if (is_enter(Menukey.vk)) {
                    VIDEO::SaveRect.restore_last();
                    menu_saverect = false;                        
                    click();
                    menu_prevopt = menuRealRowFor(focus);
                    return menu_prevopt;
                } else if (is_back(Menukey.vk)) {
                    VIDEO::SaveRect.restore_last();
                    menu_saverect = false;                        
                    click();
                    return 0;
                }
            }
        }
        sleep_ms(5);
    }
}

// Build a slot-status row: "Label\tbasename, WP" or "Label\t<empty>".
// For esxDOS slots (showWP=false) the ", WP" tag is omitted.
// Basename is capped at 10 chars so the ", WP" tag always fits.
// The right part deliberately does NOT start with '[' — that would make
// menuPrintRow right-align the row and leave a big gap between the label
// and the value. Without '[' it falls into the hotkey branch which aligns
// the value at tab_col (just past the longest label).
string OSD::formatSlotRow(const string& label, const string& fname,
                          bool wp, bool showWP) {
    static const size_t BASENAME_MAX = 10;
    string right;
    if (fname.empty()) {
        right = OSD_DISK_EMPTY[Config::lang];
    } else {
        size_t slash = fname.find_last_of("/\\");
        string base = (slash == string::npos) ? fname : fname.substr(slash + 1);
        if (base.length() > BASENAME_MAX) base = base.substr(0, BASENAME_MAX);
        right = base;
        if (showWP && wp) right += OSD_DISK_WP_TAG[Config::lang];
    }
    return label + "\t" + right;
}

namespace {
    // Iface-local helpers for the slot popup.
    inline uint8_t slotCount(DiskIface iface) {
        switch (iface) {
            case IFACE_BETA: return 4;
#if !PICO_RP2040
            case IFACE_MB02: return 4;
            case IFACE_ZXD:  return ZxDisk::drives();
            case IFACE_ESX:
                // Slots visible in popup depend on the active esxDOS interface.
                if (Config::esxdos == 1) return 1; // DivMMC: hd0
                if (Config::esxdos == 2) return 2; // DivIDE: hd0+hd1
                return 0;                          // OFF / DivSD: no slots
#endif
            default: return 0;
        }
    }
    inline bool slotHasWP(DiskIface iface) { return iface != IFACE_ESX; }
    inline string slotLabel(DiskIface iface, uint8_t idx) {
        if (iface == IFACE_BETA) return string("Drive ") + (char)('A' + idx);
#if !PICO_RP2040
        if (iface == IFACE_MB02 || iface == IFACE_ZXD) {
            char b[12]; snprintf(b, sizeof(b), "Drive %u", (unsigned)(idx + 1));
            return string(b);
        }
        if (iface == IFACE_ESX) {
            char b[8]; snprintf(b, sizeof(b), "hd%u", (unsigned)idx);
            return string(b);
        }
#endif
        return "";
    }
    inline string slotFname(DiskIface iface, uint8_t idx) {
        if (iface == IFACE_BETA) {
            return ESPectrum::fdd.disk[idx] ? ESPectrum::fdd.disk[idx]->fname : "";
        }
#if !PICO_RP2040
        if (iface == IFACE_MB02) {
            return ESPectrum::mb02_fdd.disk[idx] ? ESPectrum::mb02_fdd.disk[idx]->fname : "";
        }
        if (iface == IFACE_ESX) return Config::esxdos_hdf_image[idx];
        if (iface == IFACE_ZXD) return ZxDisk::fname(idx);
#endif
        return "";
    }
    inline bool slotWP(DiskIface iface, uint8_t idx) {
        if (iface == IFACE_BETA) return Config::driveWP[idx];
#if !PICO_RP2040
        if (iface == IFACE_MB02) return Config::mb02WP[idx];
        if (iface == IFACE_ZXD) return ZxDisk::wp(idx);
#endif
        return false;
    }
    // Toggle stored WP and mirror to live disk; caller persists via Config::save.
    inline void slotToggleWP(DiskIface iface, uint8_t idx) {
        if (iface == IFACE_BETA) {
            Config::driveWP[idx] = !Config::driveWP[idx];
            if (ESPectrum::fdd.disk[idx])
                ESPectrum::fdd.disk[idx]->writeprotect = Config::driveWP[idx];
        }
#if !PICO_RP2040
        else if (iface == IFACE_MB02) {
            Config::mb02WP[idx] = !Config::mb02WP[idx];
            if (ESPectrum::mb02_fdd.disk[idx])
                ESPectrum::mb02_fdd.disk[idx]->writeprotect = Config::mb02WP[idx];
        }
        else if (iface == IFACE_ZXD) ZxDisk::toggleWP(idx);
#endif
    }
    // Eject the disk/image currently mounted in `idx`. No-op for empty slots.
    inline void slotEject(DiskIface iface, uint8_t idx) {
        if (iface == IFACE_BETA) {
            if (ESPectrum::fdd.disk[idx]) wdDiskEject(&ESPectrum::fdd, idx);
        }
#if !PICO_RP2040
        else if (iface == IFACE_MB02) {
            if (ESPectrum::mb02_fdd.disk[idx]) {
                wdDiskEject(&ESPectrum::mb02_fdd, idx);
                MB02::signalDiskChange();
            }
        }
        else if (iface == IFACE_ESX) {
            Config::esxdos_hdf_image[idx].clear();
            DivMMC::init();
        }
        else if (iface == IFACE_ZXD) ZxDisk::eject(idx);
#endif
    }
    // Mount `fname` into `idx`; seed WP from the per-slot Config flag.
    // For esxDOS this triggers DivMMC::init() but not a full emulator reset —
    // the popup stays open so the user can see the result; the machine is only
    // reset after the popup closes (if anything was mounted).
    inline void slotMount(DiskIface iface, uint8_t idx, const std::string& fname) {
        if (fname.empty()) return;
        if (iface == IFACE_BETA) {
            rvmWD1793InsertDisk(&ESPectrum::fdd, idx, fname);
            if (ESPectrum::fdd.disk[idx])
                ESPectrum::fdd.disk[idx]->writeprotect = Config::driveWP[idx];
        }
#if !PICO_RP2040
        else if (iface == IFACE_MB02) {
            rvmWD1793InsertDisk(&ESPectrum::mb02_fdd, idx, fname);
            if (ESPectrum::mb02_fdd.disk[idx])
                ESPectrum::mb02_fdd.disk[idx]->writeprotect = Config::mb02WP[idx];
            ESPectrum::mb02_fdd.diskLoadedCyl = -1;
            ESPectrum::mb02_fdd.diskLoadedSide = -1;
            MB02::signalDiskChange();
        }
        else if (iface == IFACE_ESX) {
            Config::esxdos_hdf_image[idx] = fname;
            DivMMC::init();
        }
        else if (iface == IFACE_ZXD && !ZxDisk::mount(idx, fname))
            OSD::osdCenteredMsg("Not an image for this interface", LEVEL_WARN, 2000);
#endif
    }
}

// F5 slot picker. Reuses menuRun layout primitives but runs its own input loop
// so F2 (WP toggle) / F8 (eject) / Enter (mount) can keep the popup open.
int OSD::diskSlotDialog(DiskIface iface, uint8_t initialSlot, const string& fname) {
    const uint8_t slots = slotCount(iface);
    if (slots == 0) return -1;
    if (initialSlot >= slots) initialSlot = 0;
    const bool showWP = slotHasWP(iface);

    auto buildMenu = [&]() {
        string m = OSD_LOAD_TO_TITLE[Config::lang];
        for (uint8_t i = 0; i < slots; i++) {
            m += formatSlotRow(slotLabel(iface, i), slotFname(iface, i),
                               slotWP(iface, i), showWP);
            m += "\n";
        }
        return m;
    };

    menu = buildMenu();
    menu_footer = showWP ? OSD_LOAD_HINT_WP[Config::lang]
                         : OSD_LOAD_HINT_NOWP[Config::lang];

    real_rows = rowCount(menu);
    virtual_rows = real_rows;

    // Fixed popup geometry: width is sized for the longest possible row
    // (label + capped basename + ", WP") so the dialog does not grow/shrink
    // as slots get filled or emptied. Any shorter row is padded on render.
    //   label "Drive A" / "hd0"   -> longest is 7 ("Drive N" family)
    //   right "XXXXXXXXXX, WP"    -> 14 (BASENAME_MAX=10 + tag ", WP")
    //   extra padding for frame and margins                     -> +6
    tab_col = 7 + 2;           // longest label + gap before value
    max_right = 14;
    cols = tab_col + max_right + 6;

    w = (cols * OSD_FONT_W) + 2;
    bool hasFooter = !menu_footer.empty();
    h = (virtual_rows * OSD_FONT_H) + 2 + (hasFooter ? OSD_FONT_H : 0);

    // Center on screen
    x = ((int)scrW - (int)w) / 2; if (x < 0) x = 0;
    y = ((int)scrH - (int)h) / 2; if (y < 0) y = 0;

    // Popup always saves backing rect (F5 is called from overlay or direct).
    bool prev_saverect = menu_saverect;
    menu_saverect = true;
    WindowDraw();
    menu_saverect = prev_saverect;

    if (hasFooter) {
        int fy = y + 1 + virtual_rows * OSD_FONT_H;
        VIDEO::vga.fillRect(x + 1, fy, w - 2, OSD_FONT_H, zxColor(5, 1));
        VIDEO::vga.setTextColor(zxColor(0, 1), zxColor(5, 1));
        VIDEO::vga.setCursor(x + OSD_FONT_W, fy);
        string fs = menu_footer;
        if ((int)fs.length() > cols - 2) fs = fs.substr(0, cols - 2);
        while ((int)fs.length() < cols - 2) fs += ' ';
        VIDEO::vga.print(fs.c_str());
    }

    begin_row = 1;
    focus = initialSlot + 1; // row 0 is title, slot 0 is row 1
    last_focus = last_begin_row = 0;
    menuRedraw();

    fabgl::VirtualKeyItem Menukey;
    while (1) {
        if (ESPectrum::PS2Controller.keyboard()->virtualKeyAvailable()) {
            if (ESPectrum::readKbd(&Menukey)) {
                if (!Menukey.down) continue;
                if (is_up(Menukey.vk)) {
                    last_focus = focus;
                    focus--;
                    if (focus < 1) focus = virtual_rows - 1;
                    menuPrintRow(focus, IS_FOCUSED);
                    if (last_focus != focus) menuPrintRow(last_focus, IS_NORMAL);
                    click();
                } else if (is_down(Menukey.vk)) {
                    last_focus = focus;
                    focus++;
                    if (focus >= virtual_rows) focus = 1;
                    menuPrintRow(focus, IS_FOCUSED);
                    if (last_focus != focus) menuPrintRow(last_focus, IS_NORMAL);
                    click();
                } else if (Menukey.vk == fabgl::VK_F2 && showWP) {
                    uint8_t idx = focus - 1;
                    slotToggleWP(iface, idx);
                    Config::save();
                    // Rebuild menu with fresh WP status and redraw this row.
                    menu = buildMenu();
                    menuPrintRow(focus, IS_FOCUSED);
                    click();
                } else if (Menukey.vk == fabgl::VK_F8 || Menukey.vk == fabgl::VK_DELETE) {
                    uint8_t idx = focus - 1;
                    slotEject(iface, idx);
                    Config::save();
                    menu = buildMenu();
                    menuPrintRow(focus, IS_FOCUSED);
                    click();
                } else if (is_enter(Menukey.vk)) {
                    if (!fname.empty()) {
                        // Enter mounts the file into the focused slot and keeps the
                        // popup open — user can now eject, toggle WP, or move to
                        // another slot.
                        uint8_t idx = focus - 1;
                        slotMount(iface, idx, fname);
                        Config::save();
                        menu = buildMenu();
                        menuPrintRow(focus, IS_FOCUSED);
                        click();
                    } else {
                        // Legacy callers without a fname still get a slot back.
                        VIDEO::SaveRect.restore_last();
                        menu_footer = "";
                        click();
                        return focus - 1;
                    }
                } else if (is_back(Menukey.vk)) {
                    VIDEO::SaveRect.restore_last();
                    menu_footer = "";
                    click();
                    return -1;
                }
            }
        }
        sleep_ms(5);
    }
}

// Scroll
void OSD::menuScroll(bool dir) {
    if ((dir == DOWN) && (begin_row > 1)) {
        last_begin_row = begin_row;
        begin_row--;
    } else if (dir == UP and (begin_row + virtual_rows - 1) < real_rows) {
        last_begin_row = begin_row;
        begin_row++;
    } else {
        return;
    }
    menuRedraw();
}

// Redraw inside rows
void OSD::menuRedraw() {
    if ((focus != last_focus) || (begin_row != last_begin_row)) {
        for (uint8_t row = 1; row < virtual_rows; row++) {
            if (row == focus) {
                menuPrintRow(row, IS_FOCUSED);
            } else {
                menuPrintRow(row, IS_NORMAL);
            }
        }
        menuScrollBar(begin_row);
        last_focus = focus;
        last_begin_row = begin_row;
    }
}

// Draw menu scroll bar
void OSD::menuScrollBar(unsigned short br) {

    if (real_rows > virtual_rows) {
        // Top handle
        menuAt(1, -1);
        if (br > 1) {
            VIDEO::vga.setTextColor(zxColor(7, 0), zxColor(0, 0));
            VIDEO::vga.print("+");
        } else {
            VIDEO::vga.setTextColor(zxColor(7, 0), zxColor(0, 0));
            VIDEO::vga.print("-");
        }

        // Complete bar
        unsigned short holder_x = x + (OSD_FONT_W * (cols - 1)) + 1;
        unsigned short holder_y = y + (OSD_FONT_H * 2);
        unsigned short holder_h = OSD_FONT_H * (virtual_rows - 3);
        unsigned short holder_w = OSD_FONT_W;
        VIDEO::vga.fillRect(holder_x, holder_y, holder_w, holder_h + 1, zxColor(7, 0));
        holder_y++;

        // Scroll bar
        unsigned long shown_pct = round(((float)virtual_rows / (float)real_rows) * 100.0);
        unsigned long begin_pct = round(((float)(br - 1) / (float)real_rows) * 100.0);
        unsigned long bar_h = round(((float)holder_h / 100.0) * (float)shown_pct);
        unsigned long bar_y = round(((float)holder_h / 100.0) * (float)begin_pct);
        
        while ((bar_y + bar_h) >= holder_h) {
            bar_h--;
        }

        if (bar_h == 0) bar_h = 1;

        VIDEO::vga.fillRect(holder_x + 1, holder_y + bar_y, holder_w - 2, bar_h, zxColor(0, 0));

        // Bottom handle
        menuAt(-1, -1);
        if ((br + virtual_rows - 1) < real_rows) {
            VIDEO::vga.setTextColor(zxColor(7, 0), zxColor(0, 0));
            VIDEO::vga.print("+");
        } else {
            VIDEO::vga.setTextColor(zxColor(7, 0), zxColor(0, 0));
            VIDEO::vga.print("-");
        }
    }
}

// Print a virtual row
void OSD::PrintRow(uint8_t virtual_row_num, uint8_t line_type) {
    uint8_t margin;
    string line = rowGet(menu, virtual_row_num);
    switch (line_type) {
    case IS_TITLE:
        VIDEO::vga.setTextColor(zxColor(7, 1), zxColor(0, 0));
        margin = 2;
        break;
    case IS_FOCUSED:
        VIDEO::vga.setTextColor(zxColor(0, 1), zxColor(5, 1));
        margin = (real_rows > virtual_rows ? 3 : 2);
        break;
    default:
        VIDEO::vga.setTextColor(zxColor(0, 1), zxColor(7, 1));
        margin = (real_rows > virtual_rows ? 3 : 2);
    }

    if (line.find(ASCII_TAB) != line.npos) {
        string left = line.substr(0, line.find(ASCII_TAB));
        string right = line.substr(line.find(ASCII_TAB) + 1);
        // If an unrelated (non-hotkey) line is wider than the hotkey column
        // needs, cols grows past tab_col+max_right — shift the WHOLE hotkey
        // block right by that same "extra" so every hotkey row stays aligned
        // to the same column (only the block's position changes, not its
        // internal alignment), instead of right-flushing each row on its own
        // (which would stagger start columns whenever hotkey text lengths differ,
        // e.g. "A+F5" vs "A+F10").
        int hotkey_extra = (int)cols - ((int)tab_col + (int)max_right + 2);
        if (hotkey_extra < 0) hotkey_extra = 0;
        if (!right.empty() && right[0] != '[' && right != ">" && right != " >") {
            // hotkey — left-align at tab_col (+ extra, see above)
            int pad = (int)tab_col - (int)left.length() + hotkey_extra;
            if (pad < 1) pad = 1;
            line = left + string(pad, ' ') + right;
        } else if ((right == ">" || right == " >") && tab_col > 2) {
            // submenu arrow in menu with hotkeys — align with hotkey ">" position
            int pad = (int)tab_col + (int)max_right - (int)right.length() - (int)left.length() + hotkey_extra;
            if (pad < 1) pad = 1;
            line = left + string(pad, ' ') + right;
        } else {
            // options or submenu arrow — right-align
            int pad = cols - margin - left.length() - right.length();
            line = left + string(pad > 0 ? pad : 1, ' ') + right;
        }
    }

    menuAt(virtual_row_num, 0);

    VIDEO::vga.print(" ");

    if ((virtual_row_num == 0) && (line.substr(0,9) == "ESPectrum")) {
        VIDEO::vga.setTextColor(zxColor(16,0), zxColor(0, 0));
        VIDEO::vga.print("ESP");        
        VIDEO::vga.setTextColor(zxColor(7, 1), zxColor(0, 0));        
        VIDEO::vga.print(("ectrum " + Config::arch).c_str());
        for (uint8_t i = line.length(); i < (cols - margin); i++)
            VIDEO::vga.print(" ");
    } else {
        if (line.length() < cols - margin) {
        VIDEO::vga.print(line.c_str());
        for (uint8_t i = line.length(); i < (cols - margin); i++)
            VIDEO::vga.print(" ");
        } else {
            VIDEO::vga.print(line.substr(0, cols - margin).c_str());
        }
    }

    VIDEO::vga.print(" ");

}

// Redraw inside rows
void OSD::tapemenuRedraw(const string& title) {

    if ((focus != last_focus) || (begin_row != last_begin_row)) {

        // Read bunch of rows
        menu = title + "\n";
        for (int i = begin_row - 1; i < virtual_rows + begin_row - 2; i++) {
            if (i > Tape::tapeNumBlocks) break;
            if (Tape::tapeFileType == TAPE_FTYPE_TAP)
                menu += Tape::tapeBlockReadData(i);
            else if (Tape::tapeFileType == TAPE_FTYPE_PZX)
                menu += Tape::pzxBlockReadData(i);
            else
                menu += Tape::tzxBlockReadData(i);
        }

        for (uint8_t row = 1; row < virtual_rows; row++) {
            if (row == focus) {
                PrintRow(row, IS_FOCUSED);
            } else {
                PrintRow(row, IS_NORMAL);
            }
        }
        
        menuScrollBar(begin_row);
        
        last_focus = focus;
        last_begin_row = begin_row;

    }
}

// Tape Browser Menu
int OSD::menuTape(const string& title) {

    fabgl::VirtualKeyItem Menukey;

    uint32_t tapeBckPos = f_tell(&Tape::tape);

    // Tape::TapeListing.erase(Tape::TapeListing.begin(),Tape::TapeListing.begin() + 2);

    real_rows = Tape::tapeNumBlocks + 1;
    virtual_rows = (real_rows > 19 ? 19 : real_rows);
    // begin_row = last_begin_row = last_focus = focus = 1;
    
    if (Tape::tapeCurBlock > 17) {
        begin_row = Tape::tapeCurBlock - 16;
        focus = 18;
    } else{
        begin_row = 1;    
        focus = Tape::tapeCurBlock + 1;
    }
    // last_focus = focus;
    // last_begin_row = begin_row;
    menu_curopt = focus;

    // // Get first bunch of rows
    // menu = title + "\n";
    // for (int i = (begin_row - 1); i < (begin_row - 1) + (virtual_rows - 1); i++) {
    //     if (i > Tape::tapeNumBlocks) break;
    //     menu += tapeBlockReadData(i);
    // }

    // printf(menu.c_str());

    // Position
    if (menu_level == 0) {
        x = (Config::aspect_16_9 ? 24 : 8);
        y = 8;
    } else {
        x = (Config::aspect_16_9 ? 24 : 8) + (60 * menu_level);
        y = 8 + (16 * menu_level);
    }

    // Columns
    cols = 39; // 36 for block info + 2 pre and post space + 1 for scrollbar

    // Size
    w = (cols * OSD_FONT_W) + 2;
    h = (virtual_rows * OSD_FONT_H) + 2;

    menu = title + "\n";
    WindowDraw();

    last_begin_row = last_focus = 0;

    tapemenuRedraw(title);

    // zxDelay = REPDEL;
    // lastzxKey = 0;

    while (1) {
        // Process external keyboard
        if (ESPectrum::PS2Controller.keyboard()->virtualKeyAvailable()) {
            if (ESPectrum::readKbd(&Menukey)) {
                if (!Menukey.down) continue;
                if (is_up(Menukey.vk)) {
                    if (focus == 1 and begin_row > 1) {
                        if (begin_row > 1) {
                            last_begin_row = begin_row;
                            begin_row--;
                        }
                        tapemenuRedraw(title);
                        click();                        
                    } else if (focus > 1) {
                        last_focus = focus;
                        focus--;
                        PrintRow(focus, IS_FOCUSED);
                        PrintRow(focus + 1, IS_NORMAL);
                        click();
                    }
                } else if (is_down(Menukey.vk)) {
                    if (focus == virtual_rows - 1) {
                        if ((begin_row + virtual_rows - 1) < real_rows) {
                            last_begin_row = begin_row;
                            begin_row++;
                            tapemenuRedraw(title);
                            click();
                        }
                    } else if (focus < virtual_rows - 1) {
                        last_focus = focus;
                        focus++;
                        PrintRow(focus, IS_FOCUSED);
                        PrintRow(focus - 1, IS_NORMAL);
                        click();
                    }
                } else if (Menukey.vk == fabgl::VK_PAGEUP) {
                    // printf("%u\n",begin_row);
                    if (begin_row > virtual_rows) {
                        last_focus = focus;
                        last_begin_row = begin_row;                    
                        focus = 1;
                        begin_row -= virtual_rows - 1;
                        tapemenuRedraw(title);
                        click();
                    } else {
                        last_focus = focus;
                        last_begin_row = begin_row;                    
                        focus = 1;
                        begin_row = 1;
                        tapemenuRedraw(title);
                        click();
                    }
                } else if (Menukey.vk == fabgl::VK_PAGEDOWN) {
                    if (real_rows - begin_row  - virtual_rows > virtual_rows) {
                        last_focus = focus;
                        last_begin_row = begin_row;                    
                        focus = 1;
                        begin_row += virtual_rows - 1;
                        tapemenuRedraw(title);
                        click();
                    } else {
                        last_focus = focus;
                        last_begin_row = begin_row;                    
                        focus = virtual_rows - 1;
                        begin_row = real_rows - virtual_rows + 1;
                        tapemenuRedraw(title);
                        click();
                    }
                } else if (Menukey.vk == fabgl::VK_HOME) {
                    last_focus = focus;
                    last_begin_row = begin_row;                    
                    focus = 1;
                    begin_row = 1;
                    tapemenuRedraw(title);
                    click();
                } else if (Menukey.vk == fabgl::VK_END) {
                    last_focus = focus;
                    last_begin_row = begin_row;                    
                    focus = virtual_rows - 1;
                    begin_row = real_rows - virtual_rows + 1;
                    tapemenuRedraw(title);
                    click();
                } else if (is_enter(Menukey.vk)) {
                    click();
                    if (Tape::tapeFileType == TAPE_FTYPE_TAP)
                        Tape::CalcTapBlockPos(begin_row + focus - 2);
                    else
                        Tape::CalcTZXBlockPos(begin_row + focus - 2);
                    // printf("Ret value: %d\n", begin_row + focus - 2);
                    return (begin_row + focus - 2);
                } else if (is_back(Menukey.vk)) {
                    f_lseek(&Tape::tape, tapeBckPos);
                    // Restore backbuffer data
                    VIDEO::SaveRect.restore_last();
                    menu_saverect = false;
                    click();
                    return -1;
                }
            }
        }
        sleep_ms(5);    
    }
}
