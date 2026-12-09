// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file file_dialog.cpp
// @brief GetOpenFileNameW wrapper with UTF-16 → UTF-8 conversion on Windows;
//        a std::nullopt stub elsewhere (see file_dialog.hpp).
#include "gui/file_dialog.hpp"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <commdlg.h>  // after windows.h, which it depends on
#endif

#include <string>

namespace pcb::gui {

#ifdef _WIN32

namespace {

/// UTF-16 (Windows wide string) → UTF-8. Two-pass WideCharToMultiByte: the
/// first call measures, the second converts; invalid surrogates are
/// replaced (no WC_ERR_INVALID_CHARS), so a path the dialog returned always
/// converts. Empty on failure. O(n).
[[nodiscard]] std::string utf16_to_utf8(const wchar_t* w) {
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 1) return {};  // n counts the terminating NUL
    std::string out(static_cast<std::size_t>(n), '\0');
    if (WideCharToMultiByte(CP_UTF8, 0, w, -1, out.data(), n, nullptr, nullptr) != n) return {};
    out.resize(static_cast<std::size_t>(n - 1));  // drop the NUL
    return out;
}

}  // namespace

std::optional<std::string> open_schematic_file_dialog(void* native_owner) noexcept {
    try {
        // 32 K wide chars: the long-path limit, so deep OneDrive folders fit.
        static constexpr DWORD kMaxPath = 32768;
        std::wstring file(kMaxPath, L'\0');
        // Filter pairs, each NUL-terminated, the list ending in a double NUL
        // (the literal's own terminator supplies the last one).
        static constexpr wchar_t kFilter[] = L"LTspice Schematics (*.asc)\0*.asc\0All Files (*.*)\0*.*\0";

        OPENFILENAMEW ofn{};
        ofn.lStructSize = sizeof ofn;
        ofn.hwndOwner = static_cast<HWND>(native_owner);
        ofn.lpstrFilter = kFilter;
        ofn.nFilterIndex = 1;
        ofn.lpstrFile = file.data();
        ofn.nMaxFile = kMaxPath;
        ofn.lpstrTitle = L"Open LTspice Schematic";
        ofn.lpstrDefExt = L"asc";
        // NOCHANGEDIR: the dialog must not move the process's working directory.
        ofn.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR | OFN_EXPLORER | OFN_HIDEREADONLY;
        if (GetOpenFileNameW(&ofn) == FALSE) return std::nullopt;  // cancelled (or CommDlgExtendedError())
        std::string utf8 = utf16_to_utf8(file.c_str());
        if (utf8.empty()) return std::nullopt;
        return utf8;
    } catch (...) {  // std::bad_alloc from the buffers: report "no file"
        return std::nullopt;
    }
}

#else

std::optional<std::string> open_schematic_file_dialog(void* /*native_owner*/) noexcept { return std::nullopt; }

#endif

}  // namespace pcb::gui
