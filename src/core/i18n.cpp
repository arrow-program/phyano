#include "i18n.h"

#include <windows.h>

#include <atomic>
#include <string_view>
#include <unordered_map>

namespace phy {

namespace {

std::atomic<int> g_lang{LangJa};

struct Pair {
    const char* ja;
    const char* en;
};
const Pair kEnglish[] = {
#include "i18n_en.inc"
};

const std::unordered_map<std::string_view, const char*>& english() {
    static const auto m = [] {
        std::unordered_map<std::string_view, const char*> t;
        for (const Pair& p : kEnglish) t.emplace(p.ja, p.en);
        return t;
    }();
    return m;
}

}  // namespace

void setLanguage(int lang) { g_lang = (lang >= 0 && lang < LangCount) ? lang : LangJa; }
int language() { return g_lang; }

int systemLanguage() { return PRIMARYLANGID(GetUserDefaultUILanguage()) == LANG_JAPANESE ? LangJa : LangEn; }

const char* tr(const char* ja) {
    if (!ja || g_lang != LangEn) return ja;
    const auto& t = english();
    auto it = t.find(ja);
    return it == t.end() ? ja : it->second;
}

}  // namespace phy
