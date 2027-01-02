// See ZxDisk.h. Flash code.

#include "ZxDisk.h"

#if !PICO_RP2040

#include "Config.h"
#include "DivMMC.h"
#include "ESPectrum.h"
#include "FileUtils.h"
#include "MB02.h"
#include "MgtFdc.h"
#include "Multiface.h"

extern "C" size_t getLargestAllocatable(void);

namespace ZxDisk {

uint8_t live = OFF;

static constexpr uint8_t s_first[KINDS] = { 0, 0, 2, 4 };    // in Config::zxdFile
static const std::string s_none;

const char* name(uint8_t k) {
    static const char* const n[KINDS] = { "Off", "MGT Plus D", "Opus Discovery", "ZX Interface 1" };
    return n[k < KINDS ? k : 0];
}
const char* ext(uint8_t k) { return k == IF1 ? ".mdr" : k == OPUS ? ".opd" : ".mgt"; }

uint8_t kindForExt(const std::string& e) {
    if (e == "mgt") return PLUSD;
    if (e == "opd" || e == "opu") return OPUS;
    if (e == "mdr") return IF1;
    return OFF;
}

uint8_t drives(uint8_t k) { return k == OFF ? 0 : k == IF1 ? If1::DRIVES : 2; }

static std::string& slot(uint8_t i) { return Config::zxdFile[s_first[live] + i]; }

static void ejectAll() {             // the files only: Config keeps their names
    for (uint8_t i = 0; i < 2; i++) MgtFdc::eject(i);
    for (uint8_t i = 0; i < If1::DRIVES; i++) If1::eject(i);
}

bool init() {
    // Multiface::machineOk: a 48K / 128K bus whose board does not page ROM there itself.
    const uint8_t want = Config::zxdisk < KINDS && Multiface::machineOk()
                         && !Config::esxdos && !Config::mb02 ? Config::zxdisk : OFF;
    static std::string s_machine;    // another machine = a power cycle: the RAM is zeroed
    const bool power = s_machine != Config::romSet;
    if (power) s_machine = Config::romSet;
    const bool change = want != live;
    if (change) { ejectAll(); live = OFF; }
    PlusD::init(want == PLUSD);
    Opus::init(want == OPUS);
    If1::init(want == IF1);
    live = PlusD::enabled ? PLUSD : Opus::enabled ? OPUS : If1::enabled ? IF1 : OFF;
    if (power) { PlusD::powerOn(); Opus::powerOn(); }
    if (change && FileUtils::fsMount) mountAll();
    return live == want;
}

void reset() { PlusD::reset(); Opus::reset(); If1::reset(); }

void frameEnd() {
    if (live == IF1) If1::frameEnd();
    else if (live != OFF) MgtFdc::frameEnd();
}

void pageOut() {
    if (PlusD::paged) PlusD::pageOut();
    if (Opus::paged) Opus::reset();
    if (If1::paged) If1::reset();
}

void remap() {
    if (PlusD::paged) PlusD::pageIn();
    else if (Opus::paged) Opus::remap();
    else if (If1::paged) If1::remap();
}

bool paged() { return PlusD::paged || Opus::paged || If1::paged; }

static bool insert(uint8_t i, const std::string& path) {
    if (i >= drives() || getLargestAllocatable() < 4096) return false;   // a FIL and the drive
    return live == IF1 ? If1::mount(i, path) : MgtFdc::mount(i, path, Config::zxdWP[s_first[live] + i]);
}

bool mount(uint8_t i, const std::string& path) {
    if (!insert(i, path)) { if (i < drives()) slot(i).clear(); return false; }
    slot(i) = path;
    for (uint8_t k = 0; k < drives(); k++)      // one file, one drive
        if (k != i && slot(k) == path) eject(k);
    return true;
}

void mountAll() {
    for (uint8_t i = 0; i < drives(); i++) {
        const std::string& f = slot(i);
        if (!f.empty() && fname(i) != f && FileUtils::waitVolumeReady(f)) insert(i, f);
    }
}

void eject(uint8_t i) {
    if (i >= drives()) return;
    if (live == IF1) If1::eject(i); else MgtFdc::eject(i);
    slot(i).clear();
}

std::string fname(uint8_t i) {
    return i >= drives() ? s_none : live == IF1 ? If1::fname(i) : MgtFdc::fname(i);
}

bool wp(uint8_t i) {
    if (i >= drives()) return false;
    return live == IF1 ? If1::writeProtected(i) : Config::zxdWP[s_first[live] + i];
}

void toggleWP(uint8_t i) {
    if (i >= drives()) return;
    if (live == IF1) { If1::toggleWP(i); return; }
    bool& w = Config::zxdWP[s_first[live] + i];
    w = !w;
    MgtFdc::setWriteProtect(i, w);
}

void reopen() { MgtFdc::reopen(); If1::reopen(); }

bool createBlank(const std::string& path, const char* label) {
    return live == IF1 ? If1::createBlank(path, label) : MgtFdc::createBlank(path);
}

bool uses(const char* path) {
    for (uint8_t i = 0; i < drives(); i++) if (fname(i) == path) return true;
    return false;
}

void release(const char* path) {
    for (uint8_t i = 0; i < drives(); i++) if (fname(i) == path) eject(i);
}

bool launch(const std::string& path) {
    const uint8_t k = kindForExt(FileUtils::getLCaseExt(path));
    if (k == OFF || !Multiface::machineOk()) return false;
    if (live == k) return mount(0, path);
    if (Config::esxdos) { Config::esxdos = 0; DivMMC::init(); }
    if (Config::mb02)   { Config::mb02 = 0;   MB02::init(); }
    const uint8_t was = Config::zxdisk;
    Config::zxdisk = k;
    if (!init() || !mount(0, path)) { Config::zxdisk = was; init(); return false; }
    Config::save();
    ESPectrum::reset();
    return true;
}

bool active() { return live == IF1 ? If1::active() : live != OFF && MgtFdc::active(); }
bool wroteRecently() { return live == IF1 ? If1::wroteRecently() : live != OFF && MgtFdc::wroteRecently(); }
void statLine(char* out, int n) {
    if (live == IF1) If1::statLine(out, n); else MgtFdc::statLine(out, n);
}

} // namespace ZxDisk
#endif
