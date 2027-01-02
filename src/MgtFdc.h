// Ported from pico-speccy (SamFdc there). WD1770 / WD1772 and the two drives of the MGT Plus D
// and the Opus Discovery, at sector level.
//
// Model: SimCoupe Base/Drive.cpp + Disk.cpp (Simon Owen, GPL-2.0+), the semantics ported, not
// the code. A command is executed on the next status / data read; read data comes from a buffer
// filled at once; 16 status polls with DRQ up and no data read = LOST DATA.
//
// Media: .mgt (80 x 2 x 10 x 512 = 819200 B, or the 9-sector 737280 B) and Opus .opd / .opu
// (40 x 1, 80 x 1, 80 x 2 cylinders of 18 x 256 B sectors numbered from 0). Writes go straight
// to the file. RP2350 only.
#pragma once

#include <stdint.h>
#include <string>

#if !PICO_RP2040

namespace MgtFdc {
    // Registers: 0 command/status, 1 track, 2 sector, 3 data. One controller for two drives:
    // shareRegs on a drive switch, the registers follow and each head stays where it is.
    uint8_t inReg(uint8_t drive, uint8_t reg);
    void    outReg(uint8_t drive, uint8_t reg, uint8_t v);
    void    setSide(uint8_t drive, uint8_t side);
    void    shareRegs(uint8_t from, uint8_t to);
    bool    drq(uint8_t drive);                            // the Opus's NMI line
    void    reset();                                       // the controller, not the disks
    void    frameEnd();                                    // motor timeout, activity decay
    void    sync();
    void    reopen();                                      // the card is back

    bool    mount(uint8_t drive, const std::string& path, bool wp);   // false = not such an image
    void    eject(uint8_t drive);
    bool    mounted(uint8_t drive);
    const std::string& fname(uint8_t drive);
    void    setWriteProtect(uint8_t drive, bool wp);
    bool    isOpdPath(const std::string& path);
    bool    createBlank(const std::string& path);          // .mgt or .opd: FORMAT lays it out

    bool    active();                                      // a command ran recently
    bool    wroteRecently();
    void    statLine(char* out, int n);
}
#endif
