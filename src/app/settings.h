// Per-user application settings (%APPDATA%\Phyano\settings.ini): UI language and update checks.
#pragma once
#include <string>

struct AppSettings {
    int lang = -1;               // -1: follow the Windows UI language
    bool checkUpdates = true;    // look for a new release on GitHub at start-up
    std::string skipVersion;     // release the user chose to skip
};

AppSettings loadSettings();
void saveSettings(const AppSettings& s);
