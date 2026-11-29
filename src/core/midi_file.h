// Standard MIDI File reader (format 0/1, tempo map, running status, pedals).
#pragma once
#include <memory>
#include <string>
#include <vector>

namespace phy {

struct SongNote {
    double t0, t1;   // seconds
    int key;         // 0..87
    int vel;         // 1..127
    int channel;
};
struct SongCtrl {
    double t;
    int cc;          // 64 sustain, 66 sostenuto, 67 soft
    int value;
};
struct Song {
    std::string name;
    std::vector<SongNote> notes;   // sorted by t0
    std::vector<SongCtrl> ctrls;   // sorted by t
    double length = 0;
};

std::shared_ptr<Song> loadMidiFile(const std::wstring& path, std::string& error);
std::shared_ptr<Song> loadMidiMemory(const unsigned char* data, size_t size, std::string& error);
std::shared_ptr<Song> makeDemoSong();

}  // namespace phy
