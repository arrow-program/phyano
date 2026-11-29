#include "midi_in.h"

#include <windows.h>
#include <mmsystem.h>

#include "../core/engine.h"

static void CALLBACK midiProc(HMIDIIN, UINT msg, DWORD_PTR inst, DWORD_PTR p1, DWORD_PTR) {
    if (msg != MIM_DATA) return;
    auto* eng = (phy::Engine*)inst;
    int st = (int)(p1 & 0xFF), a = (int)((p1 >> 8) & 0x7F), b = (int)((p1 >> 16) & 0x7F);
    int hi = st & 0xF0;
    auto key = [](int m) {
        while (m < phy::kFirstMidi) m += 12;
        while (m > phy::kFirstMidi + phy::kNumKeys - 1) m -= 12;
        return m - phy::kFirstMidi;
    };
    if (hi == 0x90 && b > 0) eng->liveNote(key(a), b);
    else if (hi == 0x80 || (hi == 0x90 && b == 0)) eng->liveNote(key(a), 0);
    else if (hi == 0xB0 && (a == 64 || a == 66 || a == 67)) eng->livePedal(a, b);
}

std::vector<std::string> MidiIn::devices() {
    std::vector<std::string> v;
    UINT n = midiInGetNumDevs();
    for (UINT i = 0; i < n; ++i) {
        MIDIINCAPSW caps{};
        if (midiInGetDevCapsW(i, &caps, sizeof(caps)) == MMSYSERR_NOERROR) {
            char buf[128];
            WideCharToMultiByte(CP_UTF8, 0, caps.szPname, -1, buf, sizeof(buf), nullptr, nullptr);
            v.push_back(buf);
        }
    }
    return v;
}

bool MidiIn::open(int index, phy::Engine* eng) {
    close();
    HMIDIIN h = nullptr;
    if (midiInOpen(&h, index, (DWORD_PTR)midiProc, (DWORD_PTR)eng, CALLBACK_FUNCTION) != MMSYSERR_NOERROR) return false;
    midiInStart(h);
    handle_ = h;
    index_ = index;
    return true;
}

void MidiIn::close() {
    if (handle_) {
        midiInStop((HMIDIIN)handle_);
        midiInClose((HMIDIIN)handle_);
        handle_ = nullptr;
    }
    index_ = -1;
}
