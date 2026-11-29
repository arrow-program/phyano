#include "updater.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <winhttp.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <vector>

namespace fs = std::filesystem;

const char* appVersion() { return PHYANO_VERSION; }

static std::vector<int> versionParts(std::string v) {
    if (!v.empty() && (v[0] == 'v' || v[0] == 'V')) v.erase(0, 1);
    std::vector<int> r;
    int cur = 0;
    bool any = false;
    for (char c : v) {
        if (c >= '0' && c <= '9') { cur = cur * 10 + (c - '0'); any = true; }
        else if (c == '.') { r.push_back(cur); cur = 0; any = false; }
        else break;  // "-dev" etc.
    }
    if (any || !r.empty()) r.push_back(cur);
    return r;
}

int compareVersions(const std::string& a, const std::string& b) {
    auto x = versionParts(a), y = versionParts(b);
    size_t n = std::max(x.size(), y.size());
    for (size_t i = 0; i < n; ++i) {
        int p = i < x.size() ? x[i] : 0, q = i < y.size() ? y[i] : 0;
        if (p != q) return p < q ? -1 : 1;
    }
    return 0;
}

static std::wstring widen(const std::string& s) {
    int n = MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), nullptr, 0);
    std::wstring w(n, L' ');
    MultiByteToWideChar(CP_UTF8, 0, s.c_str(), (int)s.size(), w.data(), n);
    return w;
}

static std::string narrow(const std::wstring& w) {
    int n = WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), nullptr, 0, nullptr, nullptr);
    std::string s(n, ' ');
    WideCharToMultiByte(CP_UTF8, 0, w.c_str(), (int)w.size(), s.data(), n, nullptr, nullptr);
    return s;
}

// HTTPS GET (redirects followed); body goes to `sink`
template <class Sink>
static bool httpGet(const std::string& url, const wchar_t* accept, Sink&& sink, std::atomic<float>* progress, std::string& err) {
    std::wstring wurl = widen(url);
    URL_COMPONENTS uc{sizeof(uc)};
    wchar_t host[256], path[2048];
    uc.lpszHostName = host; uc.dwHostNameLength = 256;
    uc.lpszUrlPath = path; uc.dwUrlPathLength = 2048;
    wchar_t extra[2048];
    uc.lpszExtraInfo = extra; uc.dwExtraInfoLength = 2048;
    if (!WinHttpCrackUrl(wurl.c_str(), 0, 0, &uc)) { err = "bad url"; return false; }
    std::wstring full = std::wstring(path, uc.dwUrlPathLength) + std::wstring(extra, uc.dwExtraInfoLength);
    std::wstring ua = L"Phyano-Updater/" + widen(appVersion());
    HINTERNET ses = WinHttpOpen(ua.c_str(), WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    if (!ses) { err = "WinHttpOpen failed"; return false; }
    WinHttpSetTimeouts(ses, 10000, 10000, 15000, 30000);
    bool ok = false;
    HINTERNET con = WinHttpConnect(ses, std::wstring(host, uc.dwHostNameLength).c_str(), uc.nPort, 0);
    HINTERNET req = con ? WinHttpOpenRequest(con, L"GET", full.c_str(), nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES,
                                             uc.nScheme == INTERNET_SCHEME_HTTPS ? WINHTTP_FLAG_SECURE : 0)
                        : nullptr;
    if (req) {
        std::wstring hdr = std::wstring(L"Accept: ") + accept + L"\r\n";
        if (WinHttpSendRequest(req, hdr.c_str(), (DWORD)-1, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) && WinHttpReceiveResponse(req, nullptr)) {
            DWORD status = 0, sz = sizeof(status);
            WinHttpQueryHeaders(req, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &status, &sz,
                                WINHTTP_NO_HEADER_INDEX);
            DWORD total = 0;
            sz = sizeof(total);
            WinHttpQueryHeaders(req, WINHTTP_QUERY_CONTENT_LENGTH | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &total, &sz,
                                WINHTTP_NO_HEADER_INDEX);
            if (status != 200) {
                err = "HTTP " + std::to_string(status);
            } else {
                ok = true;
                uint64_t got = 0;
                std::vector<char> buf(1 << 16);
                for (;;) {
                    DWORD n = 0;
                    if (!WinHttpReadData(req, buf.data(), (DWORD)buf.size(), &n)) { ok = false; err = "read failed"; break; }
                    if (n == 0) break;
                    if (!sink(buf.data(), n)) { ok = false; err = "write failed"; break; }
                    got += n;
                    if (progress && total) *progress = (float)got / total;
                }
            }
        } else {
            err = "connection failed (" + std::to_string(GetLastError()) + ")";
        }
        WinHttpCloseHandle(req);
    } else {
        err = "connection failed";
    }
    if (con) WinHttpCloseHandle(con);
    WinHttpCloseHandle(ses);
    return ok;
}

// value of the first "key": "string" after position `from` (minimal JSON string decoding)
static std::string jsonString(const std::string& js, const std::string& key, size_t from = 0, size_t* at = nullptr) {
    std::string pat = "\"" + key + "\"";
    size_t p = js.find(pat, from);
    if (p == std::string::npos) return {};
    p = js.find(':', p + pat.size());
    if (p == std::string::npos) return {};
    p = js.find_first_not_of(" \t\r\n", p + 1);
    if (p == std::string::npos || js[p] != '"') return {};
    std::string out;
    for (size_t i = p + 1; i < js.size(); ++i) {
        char c = js[i];
        if (c == '"') { if (at) *at = i; return out; }
        if (c != '\\') { out += c; continue; }
        char e = js[++i];
        switch (e) {
            case 'n': out += '\n'; break;
            case 'r': break;
            case 't': out += '\t'; break;
            case 'u': {
                unsigned cp = (unsigned)std::strtoul(js.substr(i + 1, 4).c_str(), nullptr, 16);
                i += 4;
                if (cp < 0x80) out += (char)cp;
                else if (cp < 0x800) { out += (char)(0xC0 | (cp >> 6)); out += (char)(0x80 | (cp & 0x3F)); }
                else { out += (char)(0xE0 | (cp >> 12)); out += (char)(0x80 | ((cp >> 6) & 0x3F)); out += (char)(0x80 | (cp & 0x3F)); }
                break;
            }
            default: out += e;
        }
    }
    return {};
}

bool fetchLatestRelease(ReleaseInfo& out, std::string& err) {
    std::string js;
    if (!httpGet("https://api.github.com/repos/" PHYANO_REPO "/releases/latest", L"application/vnd.github+json",
                 [&](const char* d, DWORD n) { js.append(d, n); return js.size() < (8u << 20); }, nullptr, err))
        return false;
    out.tag = jsonString(js, "tag_name");
    if (out.tag.empty()) { err = "no release"; return false; }
    out.version = out.tag[0] == 'v' || out.tag[0] == 'V' ? out.tag.substr(1) : out.tag;
    out.pageUrl = jsonString(js, "html_url");
    out.notes = jsonString(js, "body");
    out.zipUrl.clear();
    size_t pos = 0;
    for (;;) {
        size_t at = 0;
        std::string u = jsonString(js, "browser_download_url", pos, &at);
        if (u.empty()) break;
        if (u.size() > 10 && u.compare(u.size() - 10, 10, "-win64.zip") == 0) { out.zipUrl = u; break; }
        pos = at;
    }
    if (out.zipUrl.empty()) { err = "no win64 zip in the release"; return false; }
    return true;
}

bool downloadFile(const std::string& url, const std::wstring& path, std::atomic<float>* progress, std::string& err) {
    std::ofstream f(fs::path(path), std::ios::binary | std::ios::trunc);
    if (!f) { err = "cannot write " + narrow(path); return false; }
    bool ok = httpGet(url, L"application/octet-stream", [&](const char* d, DWORD n) { f.write(d, n); return (bool)f; }, progress, err);
    f.close();
    if (!ok) { std::error_code ec; fs::remove(fs::path(path), ec); }
    return ok;
}

static bool runWait(std::wstring cmd, DWORD& code) {
    STARTUPINFOW si{sizeof(si)};
    PROCESS_INFORMATION pi{};
    if (!CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, FALSE, CREATE_NO_WINDOW, nullptr, nullptr, &si, &pi)) return false;
    WaitForSingleObject(pi.hProcess, INFINITE);
    GetExitCodeProcess(pi.hProcess, &code);
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return true;
}

bool installUpdate(const std::wstring& zipPath, std::string& err) {
    wchar_t exe[MAX_PATH];
    DWORD n = GetModuleFileNameW(nullptr, exe, MAX_PATH);
    fs::path installDir = fs::path(std::wstring(exe, n)).parent_path();
    fs::path work = fs::temp_directory_path() / L"phyano_update";
    std::error_code ec;
    fs::remove_all(work / L"files", ec);
    fs::create_directories(work / L"files", ec);
    // tar.exe ships with Windows 10 1803+ and reads zip files
    wchar_t sys[MAX_PATH];
    GetSystemDirectoryW(sys, MAX_PATH);
    DWORD code = 1;
    std::wstring cmd = L"\"" + std::wstring(sys) + L"\\tar.exe\" -xf \"" + zipPath + L"\" -C \"" + (work / L"files").wstring() + L"\"";
    if (!runWait(cmd, code) || code != 0) { err = "unpacking the update failed"; return false; }
    if (!fs::exists(work / L"files" / L"phyano.exe")) { err = "phyano.exe missing in the update"; return false; }
    // helper script: wait for this process, copy, restart
    fs::path script = work / L"install.cmd";
    {
        std::ofstream f(script, std::ios::binary | std::ios::trunc);
        const std::string pid = std::to_string(GetCurrentProcessId());
        const std::string src = narrow((work / L"files").wstring()), dst = narrow(installDir.wstring());
        f << "@echo off\r\nchcp 65001 >nul\r\n"
          << ":wait\r\n"
          << "tasklist /FI \"PID eq " << pid << "\" 2>nul | find \"" << pid << "\" >nul && (ping -n 2 127.0.0.1 >nul & goto wait)\r\n"
          << "robocopy \"" << src << "\" \"" << dst << "\" /E /R:5 /W:1 /NFL /NDL /NJH /NJS /NP >nul\r\n"
          << "start \"\" \"" << dst << "\\phyano.exe\"\r\n"
          << "rmdir /s /q \"" << src << "\"\r\n"
          << "del \"" << narrow(zipPath) << "\" >nul 2>&1\r\n";
        if (!f) { err = "cannot write the install script"; return false; }
    }
    STARTUPINFOW si{sizeof(si)};
    PROCESS_INFORMATION pi{};
    std::wstring c2 = L"cmd.exe /c \"\"" + script.wstring() + L"\"\"";
    // leave any job object we run in (otherwise the helper may be killed together with us)
    const DWORD flags = CREATE_NO_WINDOW | CREATE_NEW_PROCESS_GROUP;
    if (!CreateProcessW(nullptr, c2.data(), nullptr, nullptr, FALSE, flags | CREATE_BREAKAWAY_FROM_JOB, nullptr, nullptr, &si, &pi) &&
        !CreateProcessW(nullptr, c2.data(), nullptr, nullptr, FALSE, flags, nullptr, nullptr, &si, &pi)) {
        err = "cannot start the installer";
        return false;
    }
    CloseHandle(pi.hThread);
    CloseHandle(pi.hProcess);
    return true;
}
