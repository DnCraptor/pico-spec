// WD1770 / WD1772 sector-level controller (see MgtFdc.h for the model and its source).
// Flash code: reached from PlusD::portIn/Out and Opus::memRead/Write only.

#include "MgtFdc.h"

#if !PICO_RP2040

#include <new>
#include <stdio.h>
#include <string.h>

#include "Buffer.h"
#include "Debug.h"
#include "FileUtils.h"
#include "ff.h"

extern "C" size_t getLargestAllocatable(void);

namespace MgtFdc {

// ---------------------------------------------------------------------------
// VL1772 definitions (SimCoupe VL1772.h)

static constexpr uint8_t BUSY = 0x01, DRQ = 0x02, INDEX_PULSE = 0x02, TRACK00 = 0x04,
                         LOST_DATA = 0x04, CRC_ERROR = 0x08, RECORD_NOT_FOUND = 0x10,
                         SPIN_UP = 0x20, DELETED_DATA = 0x20, WRITE_PROTECT = 0x40,
                         MOTOR_ON = 0x80;
static constexpr uint8_t CMD_MASK = 0xF0;
static constexpr uint8_t RESTORE = 0x00, SEEK = 0x10, STEP_NUPD = 0x20, STEP_UPD = 0x30,
                         STEP_IN_NUPD = 0x40, STEP_IN_UPD = 0x50, STEP_OUT_NUPD = 0x60,
                         STEP_OUT_UPD = 0x70, READ_1SECTOR = 0x80, READ_MSECTOR = 0x90,
                         WRITE_1SECTOR = 0xA0, WRITE_MSECTOR = 0xB0, READ_ADDRESS = 0xC0,
                         FORCE_INTERRUPT = 0xD0, READ_TRACK = 0xE0, WRITE_TRACK = 0xF0;
static constexpr uint8_t F_SPINUP = 0x08, F_UPDATE = 0x10, F_DIR = 0x20, F_STEPDIR = 0x40,
                         F_MULTIPLE = 0x10;
static constexpr uint32_t MAX_TRACK_SIZE = 6250;
static constexpr uint16_t MOTOR_TIMEOUT = 100;   // (10 / (300 / 60)) * 50 frames
static constexpr uint8_t  ACTIVE_FRAMES = 5;

enum Kind : uint8_t { K_NONE, K_MGT, K_OPD };   // K_OPD: Opus Discovery, sectors 0-17 x 256 B

struct Id { uint8_t cyl, head, sector, size, crc1, crc2; };

// Controller registers: always present, a disk or not (the ROM probes them).
struct Regs {
    uint8_t command, status, cyl, sector, data;
    bool    dirOut;
    uint8_t headCyl;       // where the head physically is (SimCoupe m_cyl)
    uint8_t head;          // side, A2 of the last access
    uint8_t state;
    uint8_t dataStatus;
    uint8_t secIndex;
    uint8_t pollsWithData;
    uint16_t motorOff;
    uint8_t  activeFrames;
    bool     wrote;
    uint16_t bufPos, bufLen;
};
static Regs s_r[2];
static uint8_t  s_lastDrive = 0;   // the drive the last command went to (F8 stats)

// Media: heap, only while a disk is in.
struct Media {
    Kind     kind;
    FIL*     fp;
    bool     wp;           // effective: user flag || read-only file
    bool     ro;           // the file opened read-only
    uint8_t  cyls, heads, spt;
    uint16_t secSize;
    std::string path;
    uint8_t* buf;          // sector / track buffer, MAX_TRACK_SIZE
};
static Media* s_m[2] = {nullptr, nullptr};

static const std::string s_empty;

// ---------------------------------------------------------------------------
// CRC-CCITT (x^16 + x^12 + x^5 + 1, init 0xFFFF), as the 1772 computes it.

static uint16_t crcBlock(const uint8_t* p, uint32_t n, uint16_t crc = 0xFFFF) {
    while (n--) {
        crc ^= (uint16_t)(*p++) << 8;
        for (int b = 0; b < 8; b++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static void idCrc(Id& id) {
    static const uint8_t mark[4] = {0xA1, 0xA1, 0xA1, 0xFE};
    uint16_t c = crcBlock(mark, 4);
    const uint8_t f[4] = {id.cyl, id.head, id.sector, id.size};
    c = crcBlock(f, 4, c);
    id.crc1 = (uint8_t)(c >> 8); id.crc2 = (uint8_t)c;
}

// ---------------------------------------------------------------------------
// The image file

static bool fsRd(FIL* f, uint32_t off, void* dst, uint32_t n) {
    UINT br = 0;
    return f && f_lseek(f, off) == FR_OK && f_read(f, dst, n, &br) == FR_OK && br == n;
}
static bool fsWr(FIL* f, uint32_t off, const void* src, uint32_t n) {
    UINT bw = 0;
    return f && f_lseek(f, off) == FR_OK && f_write(f, src, n, &bw) == FR_OK && bw == n;
}

// ---------------------------------------------------------------------------
// Media access (SimCoupe Disk::GetSector / ReadData / WriteData per image type)

// ID field of the sector at `index` on (cyl, head); RECORD_NOT_FOUND past the last.
static uint8_t getSector(Media* m, uint8_t cyl, uint8_t head, uint8_t index, Id& id) {
    memset(&id, 0, sizeof(id));
    if (!m) return RECORD_NOT_FOUND;
    if (cyl >= m->cyls || head >= m->heads || index >= m->spt) return RECORD_NOT_FOUND;
    id.cyl = cyl; id.head = head;
    id.sector = (uint8_t)(m->kind == K_OPD ? index : index + 1);   // Opus numbers from 0 (Fuse disk.c)
    id.size = m->kind == K_OPD ? 1 : 2;
    idCrc(id);
    return 0;
}

static uint32_t flatOffset(const Media* m, uint8_t cyl, uint8_t head, uint8_t index) {
    return (((uint32_t)cyl * m->heads + head) * m->spt + index) * m->secSize;
}

// Sector data into dst (room for 1024 B); returns the status bits, *len the size.
static uint8_t readData(Media* m, uint8_t cyl, uint8_t head, uint8_t index, uint8_t* dst, uint16_t* len) {
    *len = 0;
    Id id;
    const uint8_t st = getSector(m, cyl, head, index, id);
    if (st & RECORD_NOT_FOUND) return RECORD_NOT_FOUND;
    const uint16_t n = m->secSize;
    if (!fsRd(m->fp, flatOffset(m, cyl, head, index), dst, n)) memset(dst, 0, n);
    *len = n;
    return 0;
}

static uint8_t writeData(Media* m, uint8_t cyl, uint8_t head, uint8_t index, const uint8_t* src, uint16_t n) {
    Id id;
    if (getSector(m, cyl, head, index, id) & RECORD_NOT_FOUND) return RECORD_NOT_FOUND;
    if (m->wp) return WRITE_PROTECT;
    if (n != m->secSize) return RECORD_NOT_FOUND;
    return fsWr(m->fp, flatOffset(m, cyl, head, index), src, n) ? 0 : WRITE_PROTECT;
}

// ---------------------------------------------------------------------------
// Controller (SimCoupe Drive)

static void modifyStatus(Regs& r, uint8_t set, uint8_t reset) {
    if (set & MOTOR_ON) r.motorOff = MOTOR_TIMEOUT;
    r.status |= set;
    r.status &= (uint8_t)~reset;
}

static void modifyReadStatus(Regs& r) {
    if (r.dataStatus & (uint8_t)~CRC_ERROR) modifyStatus(r, r.dataStatus, BUSY);
    else                                    modifyStatus(r, DRQ, 0);
}

// Search two revolutions for the sector the registers ask for.
static bool findSector(uint8_t d, Id& out) {
    Regs& r = s_r[d];
    Media* m = s_m[d];
    r.secIndex = 0;
    for (int revs = 0; revs < 2;) {
        Id id;
        const uint8_t st = getSector(m, r.headCyl, r.head, r.secIndex, id);
        if (st & RECORD_NOT_FOUND) { revs++; r.secIndex = 0; continue; }
        if (id.cyl == r.cyl && id.sector == r.sector) { out = id; return true; }
        r.secIndex++;
    }
    return false;
}

static void readSectorIntoBuffer(uint8_t d) {
    Regs& r = s_r[d];
    uint16_t len = 0;
    r.dataStatus = readData(s_m[d], r.headCyl, r.head, r.secIndex, s_m[d]->buf, &len);
    r.bufLen = len;
    r.bufPos = 0;
    modifyReadStatus(r);
}

static void readTrackIntoBuffer(uint8_t d) {
    Regs& r = s_r[d];
    Media* m = s_m[d];
    uint8_t* b = m->buf;
    uint32_t n = 0;
    auto add = [&](uint8_t v, uint32_t c) { while (c-- && n < MAX_TRACK_SIZE) b[n++] = v; };
    add(0x4E, 32);
    for (uint8_t i = 0;; i++) {
        Id id;
        const uint8_t st = getSector(m, r.headCyl, r.head, i, id);
        if (st & RECORD_NOT_FOUND) break;
        add(0x4E, 22); add(0x00, 12); add(0xA1, 3); add(0xFE, 1);
        add(id.cyl, 1); add(id.head, 1); add(id.sector, 1); add(id.size, 1);
        add(id.crc1, 1); add(id.crc2, 1);
        add(0x4E, 22); add(0x00, 8);
        if (st & CRC_ERROR) continue;
        const uint32_t secLen = 128u << (id.size & 3);
        if (n + 4 + secLen + 2 > MAX_TRACK_SIZE) break;
        const uint32_t start = n;
        add(0xA1, 3);
        const uint32_t markAt = n;
        add(0xFB, 1);
        uint16_t len = 0;
        const uint8_t ds = readData(m, r.headCyl, r.head, i, b + n, &len);
        n += len;
        if (ds & DELETED_DATA) b[markAt] = 0xF8;
        uint16_t crc = crcBlock(b + start, n - start);
        crc ^= (ds & CRC_ERROR);
        add((uint8_t)(crc >> 8), 1); add((uint8_t)crc, 1);
    }
    add(0x4E, MAX_TRACK_SIZE);
    r.bufLen = (uint16_t)MAX_TRACK_SIZE;
    r.bufPos = 0;
}

struct FmtSec { uint8_t c, h, r, n; };

// WRITE TRACK: parse the formatted track and lay the sectors into the image
// (SimCoupe Drive::WriteTrack).
static uint8_t writeTrack(uint8_t d) {
    Regs& r = s_r[d];
    Media* m = s_m[d];
    if (!m || m->wp) return WRITE_PROTECT;
    const uint8_t* p = m->buf;
    const uint8_t* end = p + r.bufPos;
    auto expect = [&](uint8_t v, int mn, int mx) {
        int c = 0;
        while (p < end && *p == v && c < mx) { p++; c++; }
        return c >= mn;
    };
    p = (const uint8_t*)memchr(p, 0x4E, (size_t)(end - p));
    if (!p || !expect(0x4E, 32, 1 << 30)) return WRITE_PROTECT;
    FmtSec list[32];
    const uint8_t* data[32];
    uint8_t sc = 0;
    while (p < end && sc < 32) {
        bool ok = expect(0x00, 12, 12) && expect(0xF5, 3, 3) && expect(0xFE, 1, 1) && (p + 4 <= end);
        if (!ok) break;
        FmtSec s = {p[0], p[1], p[2], p[3]};
        p += 4;
        ok = expect(0xF7, 1, 1) && expect(0x4E, 22, 1 << 30) && expect(0x00, 8, 1 << 30) &&
             expect(0xF5, 3, 3) && (expect(0xFB, 1, 1) || expect(0xF8, 1, 1));
        const uint32_t size = 128u << (s.n & 3);
        if (!ok || p + size >= end) break;
        list[sc] = s; data[sc] = p; sc++;
        p += size;
        if (!expect(0xF7, 1, 1) || !expect(0x4E, 16, 1 << 30)) break;
    }
    if (!sc) return WRITE_PROTECT;
    // Flat images: the track must be exactly the image's own layout.
    if (sc != m->spt) return WRITE_PROTECT;
    const uint8_t base = (m->kind == K_OPD) ? 0 : 1;
    for (uint8_t i = 0; i < sc; i++) {
        if (list[i].c != r.headCyl || list[i].h != r.head || (128u << (list[i].n & 3)) != m->secSize ||
            list[i].r < base || list[i].r >= m->spt + base) return WRITE_PROTECT;
    }
    for (uint8_t i = 0; i < sc; i++)
        if (!fsWr(m->fp, flatOffset(m, r.headCyl, r.head, (uint8_t)(list[i].r - base)), data[i], m->secSize))
            return WRITE_PROTECT;
    return 0;
}

static void executeNext(uint8_t d) {
    Regs& r = s_r[d];
    Media* m = s_m[d];
    if (!m) return;
    switch (r.command & CMD_MASK) {
    case READ_1SECTOR:
    case READ_MSECTOR: {
        Id id;
        if (findSector(d, id)) readSectorIntoBuffer(d);
        else modifyStatus(r, RECORD_NOT_FOUND, BUSY);
        break;
    }
    case WRITE_1SECTOR:
    case WRITE_MSECTOR: {
        if (r.state == 0) {
            Id id;
            if (findSector(d, id)) {
                if (m->wp) modifyStatus(r, WRITE_PROTECT, BUSY);
                else {
                    r.bufLen = (uint16_t)(128u << (id.size & 3));
                    r.bufPos = 0;
                    modifyStatus(r, DRQ, 0);
                    r.state++;
                }
            } else modifyStatus(r, RECORD_NOT_FOUND, BUSY);
        } else modifyStatus(r, 0, BUSY);
        break;
    }
    case READ_ADDRESS: {
        Id id;
        uint8_t st = getSector(m, r.headCyl, r.head, r.secIndex++, id);
        if (st & RECORD_NOT_FOUND) { r.secIndex = 0; st = getSector(m, r.headCyl, r.head, r.secIndex++, id); }
        if (!(st & (LOST_DATA | CRC_ERROR | RECORD_NOT_FOUND))) {
            r.sector = id.cyl;
            const uint8_t f[6] = {id.cyl, id.head, id.sector, id.size, id.crc1, id.crc2};
            memcpy(m->buf, f, 6);
            r.bufLen = 6; r.bufPos = 0;
            modifyStatus(r, DRQ, 0);
        } else {
            modifyStatus(r, st, BUSY);
            r.bufPos = 0;
        }
        break;
    }
    case READ_TRACK:
        readTrackIntoBuffer(d);
        modifyStatus(r, DRQ, 0);
        break;
    case WRITE_TRACK:
        if (m->wp) modifyStatus(r, WRITE_PROTECT, BUSY);
        else if (r.state == 0) {
            r.bufLen = (uint16_t)MAX_TRACK_SIZE; r.bufPos = 0;
            modifyStatus(r, DRQ, 0);
            r.state++;
        } else modifyStatus(r, 0, BUSY);
        break;
    default: break;
    }
}

uint8_t inReg(uint8_t d, uint8_t reg) {
    Regs& r = s_r[d & 1];
    Media* m = s_m[d & 1];
    if ((r.status & (BUSY | DRQ)) == BUSY) executeNext(d & 1);

    switch (reg & 3) {
    default:
    case 0: {
        uint8_t st = r.status;
        if ((r.command & CMD_MASK) <= STEP_OUT_UPD) {
            if (r.headCyl == 0) { st |= TRACK00; r.cyl = 0; }
            if (m) {
                if (m->wp) st |= WRITE_PROTECT;
                if (!(r.command & F_SPINUP)) st |= SPIN_UP;
                static uint32_t reads = 0;
                if ((r.status & MOTOR_ON) && !(++reads % 1024u)) st |= INDEX_PULSE;
            }
            return st;
        }
        // 16 polls with DRQ up and no data read = LOST DATA (SimCoupe).
        if ((r.status & DRQ) && ++r.pollsWithData == 0x10) {
            modifyStatus(r, LOST_DATA, BUSY | DRQ);
            r.secIndex = 0;
            r.pollsWithData = 0;
        }
        return r.status;
    }
    case 1: return r.cyl;
    case 2: return r.sector;
    case 3:
        if ((r.status & DRQ) && m && r.bufPos < r.bufLen) {
            r.data = m->buf[r.bufPos++];
            r.pollsWithData = 0;
            if (r.bufPos == r.bufLen) {
                modifyStatus(r, 0, BUSY | DRQ);
                switch (r.command & CMD_MASK) {
                case READ_TRACK: modifyStatus(r, RECORD_NOT_FOUND, 0); break;
                case READ_1SECTOR: modifyStatus(r, r.dataStatus, 0); break;
                case READ_MSECTOR:
                    modifyStatus(r, r.dataStatus, 0);
                    if (!r.dataStatus) {
                        r.sector++;
                        Id id;
                        if (findSector(d & 1, id)) readSectorIntoBuffer(d & 1);
                    }
                    break;
                default: break;
                }
            }
        }
        return r.data;
    }
}

void setSide(uint8_t d, uint8_t side) { s_r[d & 1].head = side & 1; }

bool drq(uint8_t d) {
    Regs& r = s_r[d & 1];
    if ((r.status & (BUSY | DRQ)) == BUSY) executeNext(d & 1);
    return (r.status & DRQ) != 0;
}

void shareRegs(uint8_t from, uint8_t to) {
    from &= 1; to &= 1;
    if (from == to) return;
    const Regs& a = s_r[from];
    Regs& b = s_r[to];
    b.command = a.command; b.status = a.status; b.cyl = a.cyl; b.sector = a.sector;
    b.data = a.data; b.dirOut = a.dirOut; b.state = a.state; b.dataStatus = a.dataStatus;
    b.motorOff = a.motorOff;
    b.pollsWithData = 0; b.bufPos = 0; b.bufLen = 0;
    // A transfer cannot move to the other drive's buffer: end it as lost data.
    if (b.status & (BUSY | DRQ)) { b.status = (uint8_t)((b.status & ~(BUSY | DRQ)) | LOST_DATA); b.state = 0; }
}

void outReg(uint8_t d, uint8_t reg, uint8_t v) {
    d &= 1;
    Regs& r = s_r[d];
    Media* m = s_m[d];

    switch (reg & 3) {
    case 0: {
        r.command = v;
        s_lastDrive = d;
        const uint8_t cmd = v & CMD_MASK;
        if ((r.status & BUSY) && cmd != FORCE_INTERRUPT) return;
        r.activeFrames = ACTIVE_FRAMES;
        r.wrote = (cmd == WRITE_1SECTOR || cmd == WRITE_MSECTOR || cmd == WRITE_TRACK);
        r.status &= MOTOR_ON;
        modifyStatus(r, MOTOR_ON, 0);
        r.state = 0;
        switch (cmd) {
        case RESTORE: r.cyl = r.headCyl = 0; break;
        case SEEK:
            r.dirOut = (r.data > r.cyl);
            r.cyl = r.headCyl = r.data;
            break;
        case STEP_UPD: case STEP_NUPD: case STEP_IN_UPD: case STEP_IN_NUPD:
        case STEP_OUT_UPD: case STEP_OUT_NUPD:
            if (r.command & F_STEPDIR) r.dirOut = (r.command & F_DIR) != 0;
            if (!r.dirOut) r.headCyl++;
            else if (r.headCyl > 0) r.headCyl--;
            if (r.command & F_UPDATE) r.cyl = r.headCyl;
            break;
        case READ_1SECTOR: case READ_MSECTOR: case WRITE_1SECTOR: case WRITE_MSECTOR:
        case READ_ADDRESS: case READ_TRACK: case WRITE_TRACK:
            modifyStatus(r, BUSY, 0);
            break;
        case FORCE_INTERRUPT:
            r.status &= MOTOR_ON;
            modifyStatus(r, MOTOR_ON, 0);
            r.command = 0;
            r.bufPos = 0;
            break;
        }
        break;
    }
    case 1: if (!(r.status & BUSY)) r.cyl = v; break;
    case 2: if (!(r.status & BUSY)) r.sector = v; break;
    case 3:
        r.data = v;
        if ((r.status & DRQ) && m && r.bufPos < r.bufLen) {
            m->buf[r.bufPos++] = v;
            r.pollsWithData = 0;
            if (r.bufPos == r.bufLen) {
                modifyStatus(r, 0, BUSY | DRQ);
                switch (r.command & CMD_MASK) {
                case WRITE_1SECTOR:
                case WRITE_MSECTOR: {
                    modifyStatus(r, writeData(m, r.headCyl, r.head, r.secIndex, m->buf, r.bufLen), 0);
                    if (r.command & F_MULTIPLE) {
                        r.sector++;
                        Id id;
                        if (findSector(d, id)) {
                            r.bufLen = (uint16_t)(128u << (id.size & 3));
                            r.bufPos = 0;
                            modifyStatus(r, DRQ, 0);
                        }
                    }
                    break;
                }
                case WRITE_TRACK: modifyStatus(r, writeTrack(d), 0); break;
                default: break;
                }
            }
        }
        break;
    }
}

static void regsReset(Regs& r) {
    memset(&r, 0, sizeof(r));
    r.cyl = 0xFF;
    r.sector = 1;
}

void reset() {
    for (int d = 0; d < 2; d++) regsReset(s_r[d]);
}

void sync() {
    for (int d = 0; d < 2; d++) {
        Media* m = s_m[d];
        if (!m || !m->fp) continue;
        f_sync(m->fp);
    }
}

void frameEnd() {
    for (int d = 0; d < 2; d++) {
        Regs& r = s_r[d];
        if (r.activeFrames) r.activeFrames--;
        if (r.motorOff && !--r.motorOff) {
            r.status &= (uint8_t)~MOTOR_ON;
            Media* m = s_m[d];
            if (m && m->fp) {
                f_sync(m->fp);
            }
        }
    }
}

bool active() { return s_r[0].activeFrames || s_r[1].activeFrames; }
bool wroteRecently() {
    return (s_r[0].activeFrames && s_r[0].wrote) || (s_r[1].activeFrames && s_r[1].wrote);
}

// ---------------------------------------------------------------------------
// Mounting

bool isOpdPath(const std::string& path) {
    const size_t n = path.size();
    if (n < 4 || path[n - 4] != '.') return false;
    const char a = (char)(path[n - 3] | 0x20), b = (char)(path[n - 2] | 0x20), c = (char)(path[n - 1] | 0x20);
    return a == 'o' && b == 'p' && (c == 'd' || c == 'u');
}

bool createBlank(const std::string& path) {
    const bool opd = isOpdPath(path);
    const uint32_t size = opd ? 184320u : 819200u;
    FIL* f = fopen2(path.c_str(), FA_WRITE | FA_CREATE_NEW);
    if (!f) return false;
    uint8_t z[512]; memset(z, opd ? 0xE5 : 0, sizeof(z));
    bool ok = true;
    for (uint32_t off = 0; ok && off < size; off += sizeof(z)) {
        UINT bw = 0;
        ok = f_write(f, z, sizeof(z), &bw) == FR_OK && bw == sizeof(z);
    }
    fclose2(f);
    if (!ok) f_unlink(path.c_str());
    return ok;
}

bool mounted(uint8_t d) { return d < 2 && s_m[d]; }
const std::string& fname(uint8_t d) { return (d < 2 && s_m[d]) ? s_m[d]->path : s_empty; }

void setWriteProtect(uint8_t d, bool wp) {
    if (d < 2 && s_m[d]) s_m[d]->wp = wp || s_m[d]->ro;
}

// The card is back: the same files again, at the same state.
void reopen() {
    for (Media* m : s_m) {
        if (!m) continue;
        if (m->fp) fclose2(m->fp);
        m->fp = fopen2(m->path.c_str(), m->ro ? FA_READ : FA_READ | FA_WRITE);
    }
}

void eject(uint8_t d) {
    if (d >= 2 || !s_m[d]) return;
    Media* m = s_m[d];
    if (m->fp) fclose2(m->fp);
    if (m->buf) Buffer::pfree(m->buf);
    delete m;
    s_m[d] = nullptr;
}

bool mount(uint8_t d, const std::string& path, bool wp) {
    if (d >= 2 || path.empty()) return false;
    eject(d);
    bool ro = false;
    FIL* fp = fopen2(path.c_str(), FA_READ | FA_WRITE);
    if (!fp) { fp = fopen2(path.c_str(), FA_READ); ro = true; }
    if (!fp) return false;
    const uint32_t size = (uint32_t)f_size(fp);
    Kind k = K_NONE;
    if (isOpdPath(path)) { if (size == 184320u || size == 368640u || size == 737280u) k = K_OPD; }
    else if (size == 819200u || size == 737280u) k = K_MGT;
    if (k == K_NONE || getLargestAllocatable() < sizeof(Media) + 64) {
        Debug::log("[MGT] %s: %u bytes, not mounted", path.c_str(), (unsigned)size);
        fclose2(fp);
        return false;
    }
    uint8_t* buf = (uint8_t*)Buffer::palloc(MAX_TRACK_SIZE, Buffer::NEED_POINTER | Buffer::PREFER_PSRAM);
    if (!buf) { fclose2(fp); return false; }

    Media* m = new Media();
    m->kind = k; m->fp = fp; m->path = path; m->ro = ro; m->wp = ro || wp; m->buf = buf;
    if (k == K_OPD) {
        // Fuse open_img_mgt_opd: 40 x 1, 80 x 1 (not 40 x 2: the size cannot tell), 80 x 2;
        // sides interleaved per cylinder ("alt"), 18 x 256 B.
        m->heads = (size == 737280u) ? 2 : 1;
        m->cyls = (size == 184320u) ? 40 : 80;
        m->spt = 18; m->secSize = 256;
    } else {
        m->cyls = 80; m->heads = 2; m->secSize = 512;
        m->spt = (size == 737280u) ? 9 : 10;
    }
    s_m[d] = m;
    Debug::log("[MGT] drive %u = %s (%s%s)", (unsigned)(d + 1), path.c_str(),
               k == K_MGT ? "MGT" : "OPD", m->wp ? ", write-protected" : "");
    return true;
}

// F8 stats, the Betadisk line's format plus the drive: a command is executed lazily
// and a seek at once, so a recent command (the lamp's window) names the state too.
void statLine(char* out, int n) {
    const uint8_t d = s_lastDrive & 1;
    const Regs& r = s_r[d];
    const char* st;
    if ((r.status & BUSY) || r.activeFrames) {
        switch (r.command & CMD_MASK) {
        case RESTORE:                          st = "RESTOR"; break;
        case SEEK:                             st = "SEEK";   break;
        case READ_1SECTOR: case READ_MSECTOR:  st = "READ";   break;
        case WRITE_1SECTOR: case WRITE_MSECTOR: st = "WRITE"; break;
        case READ_ADDRESS:                     st = "RDADR";  break;
        case READ_TRACK:                       st = "RDTRK";  break;
        case WRITE_TRACK:                      st = "FORMAT"; break;
        case FORCE_INTERRUPT:                  st = "INTRQ";  break;
        default:                               st = "STEP";   break;
        }
    } else st = r.motorOff ? "IDLE" : "STOP";
    snprintf(out, n, "D%u %-6sTR:#%02X/SEC:#%02X ", (unsigned)(d + 1), st, r.headCyl, r.sector);
}

} // namespace MgtFdc
#endif
