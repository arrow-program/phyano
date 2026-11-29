#include "settings.h"

#include <windows.h>
#include <shlobj.h>

#include <filesystem>
#include <fstream>

static std::filesystem::path settingsPath() {
    PWSTR dir = nullptr;
    std::filesystem::path p;
    if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_RoamingAppData, 0, nullptr, &dir))) p = std::filesystem::path(dir) / L"Phyano";
    CoTaskMemFree(dir);
    return p / L"settings.ini";
}

AppSettings loadSettings() {
    AppSettings s;
    std::ifstream f(settingsPath());
    std::string line;
    while (std::getline(f, line)) {
        auto eq = line.find('=');
        if (eq == std::string::npos) continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        while (!v.empty() && (v.back() == '\r' || v.back() == ' ')) v.pop_back();
        if (k == "lang") s.lang = v == "ja" ? 0 : v == "en" ? 1 : -1;
        else if (k == "checkUpdates") s.checkUpdates = v != "0";
        else if (k == "skipVersion") s.skipVersion = v;
    }
    return s;
}

void saveSettings(const AppSettings& s) {
    auto p = settingsPath();
    std::error_code ec;
    std::filesystem::create_directories(p.parent_path(), ec);
    std::ofstream f(p, std::ios::trunc);
    f << "lang=" << (s.lang == 0 ? "ja" : s.lang == 1 ? "en" : "auto") << "\n";
    f << "checkUpdates=" << (s.checkUpdates ? 1 : 0) << "\n";
    f << "skipVersion=" << s.skipVersion << "\n";
}
