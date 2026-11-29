// Update check / install from GitHub Releases (portable zip next to the exe).
#pragma once
#include <atomic>
#include <string>

#ifndef PHYANO_VERSION
#define PHYANO_VERSION "0.0.0-dev"
#endif

#define PHYANO_REPO "arrow-program/phyano"

struct ReleaseInfo {
    std::string tag;       // "v1.2.3"
    std::string version;   // "1.2.3"
    std::string notes;     // release body (markdown)
    std::string pageUrl;   // release page
    std::string zipUrl;    // phyano-*-win64.zip asset
};

const char* appVersion();
// <0 if a < b, 0 if equal, >0 if a > b ("1.10.0" > "1.9.2"; a leading "v" is ignored)
int compareVersions(const std::string& a, const std::string& b);
bool fetchLatestRelease(ReleaseInfo& out, std::string& err);
bool downloadFile(const std::string& url, const std::wstring& path, std::atomic<float>* progress, std::string& err);
// unpack the zip, then start a helper script that waits for this process to exit, copies the new files over
// the install folder (user presets are kept) and starts the new version. The caller should quit right after.
bool installUpdate(const std::wstring& zipPath, std::string& err);
