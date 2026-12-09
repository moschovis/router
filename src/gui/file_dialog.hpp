// SPDX-License-Identifier: TBD (MIT or Apache-2.0, see spec §3.1)
//
// @file file_dialog.hpp
// @brief Native "Open schematic" dialog behind the GUI's [ Browse... ]
//        button (Phase 6A).
//
// Platform model
//   * Windows: the classic Win32 common dialog, GetOpenFileNameW (comdlg32),
//     filtered to LTspice schematics (*.asc) with an "All Files" fallback.
//     The wide-character API is used so paths with non-ASCII characters
//     (Greek user names, OneDrive folders) survive; the UTF-16 result is
//     converted to UTF-8 with WideCharToMultiByte(CP_UTF8), the encoding
//     Dear ImGui and GuiState::load_schematic() expect. comdlg32.dll is a
//     Windows system DLL, so the fully static build (PCB_STATIC_LINK) still
//     needs no MSYS2 runtime.
//   * Elsewhere: no native dialog is linked (no GTK / portal dependency);
//     the function returns std::nullopt and the user types the path or
//     drags the file onto the window. Headless CI never builds this file.
//
// Threading
//   Modal and blocking: call on the UI thread only. The frame loop is paused
//   while the dialog is open (the OS dialog pumps its own messages); a
//   pipeline worker keeps running, but the button is disabled during a run.
//   OFN_NOCHANGEDIR keeps the process working directory unchanged.
//
// Units / coordinates: none (paths only).
//
// Callers / dependencies
//   gui/app_window ([ Browse... ]). Depends on <windows.h> + <commdlg.h> on
//   Windows (link comdlg32), nothing elsewhere.
#pragma once

#include <optional>
#include <string>

namespace pcb::gui {

/// @brief Shows the native open-file dialog for an LTspice schematic.
/// @param native_owner Owner window handle (HWND on Windows) so the dialog
///        is modal to the application window; nullptr for none. Ignored on
///        other platforms.
/// @return The chosen file as a UTF-8 path, or std::nullopt if the user
///         cancelled, the dialog failed, or the platform has no native
///         dialog. Never throws. O(path length) after the dialog closes.
[[nodiscard]] std::optional<std::string> open_schematic_file_dialog(void* native_owner = nullptr) noexcept;

/// @return true if this build has a native file dialog (Windows). O(1).
[[nodiscard]] constexpr bool has_native_file_dialog() noexcept {
#ifdef _WIN32
    return true;
#else
    return false;
#endif
}

}  // namespace pcb::gui
