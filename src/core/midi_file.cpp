#include "midi_file.h"

#include <algorithm>
#include <cstdio>
#include <map>

#include "params.h"
#include "i18n.h"

namespace phy {

namespace {

struct Reader {
    const unsigned char* p;
    const unsigned char* end;
    bool ok() const { return p < end; }
    uint32_t be32() {
        if (end - p < 4) { p = end; return 0; }
        uint32_t v = (p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3];
        p += 4;
        return v;
    }
    uint16_t be16() {
        if (end - p < 2) { p = end; return 0; }
        uint16_t v = (uint16_t)((p[0] << 8) | p[1]);
        p += 2;
        return v;
    }
    uint8_t u8() { return p < end ? *p++ : 0; }
    uint32_t vlq() {
        uint32_t v = 0;
        for (int i = 0; i < 4 && p < end; ++i) {
            uint8_t b = *p++;
            v = (v << 7) | (b & 0x7f);
            if (!(b & 0x80)) break;
        }
        return v;
    }
};

struct RawEv {
    uint64_t tick;
    int order;
    int type;   // 0 note on, 1 note off, 2 cc, 3 tempo
    int ch, a, b;
    uint32_t tempo;
};

int mapKey(int midi) {
    while (midi < kFirstMidi) midi += 12;
    while (midi > kFirstMidi + kNumKeys - 1) midi -= 12;
    return midi - kFirstMidi;
}

}  // namespace

std::shared_ptr<Song> loadMidiMemory(const unsigned char* data, size_t size, std::string& error) {
    Reader r{data, data + size};
    if (size < 14 || r.be32() != 0x4D546864) { error = tr("MThd ヘッダがありません"); return nullptr; }
    uint32_t hlen = r.be32();
    int format = r.be16();
    int ntrk = r.be16();
    int division = r.be16();
    r.p += hlen > 6 ? hlen - 6 : 0;
    (void)format;
    std::vector<RawEv> evs;
    int order = 0;
    for (int t = 0; t < ntrk && r.ok(); ++t) {
        // find next MTrk
        uint32_t id = r.be32();
        uint32_t len = r.be32();
        if (id != 0x4D54726B) { r.p += len; --t; if (!r.ok()) break; continue; }
        Reader tr{r.p, std::min(r.p + len, r.end)};
        r.p += len;
        uint64_t tick = 0;
        int running = 0;
        while (tr.ok()) {
            tick += tr.vlq();
            int st = tr.u8();
            if (st < 0x80) { tr.p--; st = running; }
            else if (st < 0xF0) running = st;
            if (st == 0xFF) {
                int type = tr.u8();
                uint32_t l = tr.vlq();
                if (type == 0x51 && l >= 3) {
                    uint32_t tempo = (tr.p[0] << 16) | (tr.p[1] << 8) | tr.p[2];
                    evs.push_back({tick, order++, 3, 0, 0, 0, tempo});
                }
                if (type == 0x2F) break;
                tr.p += l;
            } else if (st == 0xF0 || st == 0xF7) {
                uint32_t l = tr.vlq();
                tr.p += l;
            } else {
                int hi = st & 0xF0, ch = st & 0x0F;
                int a = tr.u8();
                int b = (hi == 0xC0 || hi == 0xD0) ? 0 : tr.u8();
                if (hi == 0x90 && b > 0) evs.push_back({tick, order++, 0, ch, a, b, 0});
                else if (hi == 0x80 || (hi == 0x90 && b == 0)) evs.push_back({tick, order++, 1, ch, a, b, 0});
                else if (hi == 0xB0 && (a == 64 || a == 66 || a == 67)) evs.push_back({tick, order++, 2, ch, a, b, 0});
                else if (st < 0x80) break;  // corrupt
            }
        }
    }
    if (evs.empty()) { error = tr("ノートがありません"); return nullptr; }
    std::stable_sort(evs.begin(), evs.end(), [](const RawEv& x, const RawEv& y) {
        if (x.tick != y.tick) return x.tick < y.tick;
        // note-offs before note-ons at the same tick
        int px = x.type == 1 ? 0 : (x.type == 3 ? -1 : 1), py = y.type == 1 ? 0 : (y.type == 3 ? -1 : 1);
        if (px != py) return px < py;
        return x.order < y.order;
    });
    auto song = std::make_shared<Song>();
    // tick -> seconds
    double tempo = 500000.0;
    double secPerTick;
    bool smpte = (division & 0x8000) != 0;
    if (smpte) {
        int fps = -(int8_t)(division >> 8);
        int tpf = division & 0xFF;
        secPerTick = 1.0 / (std::max(1, fps) * std::max(1, tpf));
    } else {
        secPerTick = tempo * 1e-6 / std::max(1, division);
    }
    uint64_t lastTick = 0;
    double now = 0;
    std::map<int, std::vector<std::pair<double, int>>> open;  // (ch*128+key) -> (t0, vel)
    for (const auto& e : evs) {
        now += (double)(e.tick - lastTick) * secPerTick;
        lastTick = e.tick;
        if (e.type == 3) {
            if (!smpte) secPerTick = e.tempo * 1e-6 / std::max(1, division);
        } else if (e.type == 0) {
            if (e.ch == 9) continue;  // percussion channel
            open[e.ch * 128 + e.a].push_back({now, e.b});
        } else if (e.type == 1) {
            auto it = open.find(e.ch * 128 + e.a);
            if (it == open.end() || it->second.empty()) continue;
            auto [t0, vel] = it->second.front();
            it->second.erase(it->second.begin());
            song->notes.push_back({t0, std::max(now, t0 + 0.01), mapKey(e.a), vel, e.ch});
        } else if (e.type == 2) {
            song->ctrls.push_back({now, e.a, e.b});
        }
    }
    for (auto& [k, v] : open)
        for (auto& [t0, vel] : v) song->notes.push_back({t0, now + 0.5, mapKey(k % 128), vel, k / 128});
    std::sort(song->notes.begin(), song->notes.end(), [](const SongNote& a, const SongNote& b) { return a.t0 < b.t0; });
    for (auto& n : song->notes) song->length = std::max(song->length, n.t1);
    for (auto& c : song->ctrls) song->length = std::max(song->length, c.t);
    if (song->notes.empty()) { error = tr("ノートがありません"); return nullptr; }
    return song;
}

std::shared_ptr<Song> loadMidiFile(const std::wstring& path, std::string& error) {
    FILE* f = _wfopen(path.c_str(), L"rb");
    if (!f) { error = tr("ファイルを開けません"); return nullptr; }
    std::vector<unsigned char> data;
    fseek(f, 0, SEEK_END);
    long sz = ftell(f);
    fseek(f, 0, SEEK_SET);
    if (sz > 0) {
        data.resize(sz);
        fread(data.data(), 1, sz, f);
    }
    fclose(f);
    auto s = loadMidiMemory(data.data(), data.size(), error);
    if (s) {
        size_t slash = path.find_last_of(L"\\/");
        std::wstring base = slash == std::wstring::npos ? path : path.substr(slash + 1);
        std::string u8;
        for (wchar_t wc : base) {
            uint32_t c = wc;
            if (c < 0x80) u8 += (char)c;
            else if (c < 0x800) { u8 += (char)(0xC0 | (c >> 6)); u8 += (char)(0x80 | (c & 0x3F)); }
            else { u8 += (char)(0xE0 | (c >> 12)); u8 += (char)(0x80 | ((c >> 6) & 0x3F)); u8 += (char)(0x80 | (c & 0x3F)); }
        }
        s->name = u8;
    }
    return s;
}

// A short original demo: broken-chord progression, melody, staccato, pedal changes and a final chord.
std::shared_ptr<Song> makeDemoSong() {
    auto s = std::make_shared<Song>();
    s->name = tr("デモ曲 (内蔵)");
    const double beat = 0.42;
    auto K = [](int midi) { return midi - kFirstMidi; };
    // chords: root, third, fifth (MIDI)
    const int prog[8][3] = {{48, 52, 55}, {45, 48, 52}, {41, 45, 48}, {43, 47, 50},
                            {48, 52, 55}, {40, 43, 47}, {41, 45, 48}, {43, 47, 50}};
    const int mel[32] = {76, 74, 72, 74, 76, 76, 76, 0, 74, 74, 72, 74, 72, 71, 69, 0,
                         72, 76, 79, 77, 76, 74, 72, 0, 71, 72, 74, 77, 76, 74, 71, 0};
    double t = 0.2;
    for (int bar = 0; bar < 8; ++bar) {
        double b0 = t + bar * 4 * beat;
        s->ctrls.push_back({b0 + 0.02, 64, 0});
        s->ctrls.push_back({b0 + 0.08, 64, 127});
        s->notes.push_back({b0, b0 + 4 * beat, K(prog[bar][0] - 12), 78, 0});
        for (int i = 0; i < 8; ++i) {
            int idx = i % 4 == 3 ? 1 : i % 4;
            int note = prog[bar][idx] + (i >= 4 ? 12 : 0);
            s->notes.push_back({b0 + i * beat * 0.5, b0 + i * beat * 0.5 + beat * 0.45, K(note), 52 + (i % 4 == 0 ? 10 : 0), 0});
        }
        for (int i = 0; i < 4; ++i) {
            int m = mel[bar * 4 + i];
            if (!m) continue;
            s->notes.push_back({b0 + i * beat, b0 + (i + 0.95) * beat, K(m), 88 - (i % 2) * 10, 1});
        }
    }
    t += 8 * 4 * beat;
    s->ctrls.push_back({t - 0.05, 64, 0});
    // staccato run (no pedal) to show dampers
    const int run[12] = {60, 62, 64, 65, 67, 69, 71, 72, 74, 76, 77, 79};
    for (int i = 0; i < 12; ++i) s->notes.push_back({t + i * 0.13, t + i * 0.13 + 0.07, K(run[i]), 70 + i * 3, 0});
    t += 12 * 0.13 + 0.3;
    // final chord with pedal
    s->ctrls.push_back({t - 0.02, 64, 127});
    const int fin[7] = {24, 36, 48, 55, 64, 72, 84};
    for (int i = 0; i < 7; ++i) s->notes.push_back({t + i * 0.012, t + 2.5, K(fin[i]), 112, 0});
    s->ctrls.push_back({t + 6.0, 64, 0});
    std::sort(s->notes.begin(), s->notes.end(), [](const SongNote& a, const SongNote& b) { return a.t0 < b.t0; });
    std::sort(s->ctrls.begin(), s->ctrls.end(), [](const SongCtrl& a, const SongCtrl& b) { return a.t < b.t; });
    s->length = t + 6.5;
    return s;
}

}  // namespace phy
