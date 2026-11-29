// Live MIDI keyboard input (WinMM).
#pragma once
#include <string>
#include <vector>

namespace phy { class Engine; }

class MidiIn {
public:
    ~MidiIn() { close(); }
    static std::vector<std::string> devices();
    bool open(int index, phy::Engine* eng);
    void close();
    int current() const { return index_; }

private:
    void* handle_ = nullptr;
    int index_ = -1;
};
