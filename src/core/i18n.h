// UI language: the source text is Japanese; tr() returns the English text when English is selected.
#pragma once

namespace phy {

enum Language { LangJa = 0, LangEn = 1, LangCount };

void setLanguage(int lang);
int language();
int systemLanguage();  // Japanese on a Japanese Windows UI, English otherwise
// Japanese text -> text in the current language (unknown text, e.g. user preset names, is returned as is)
const char* tr(const char* ja);

}  // namespace phy
