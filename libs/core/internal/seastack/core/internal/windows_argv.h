/*********************************************************************
 * @file  windows_argv.h
 * @brief Build a Windows command line from an argument vector.
 *
 * Internal utility shared by the external-module launcher
 * (libs/external) and the campaign runner (apps/seastack). It is not
 * part of the public API: libs/core/internal is a private include
 * directory of those targets and is neither installed nor exported.
 *********************************************************************/
#ifndef SEASTACK_CORE_INTERNAL_WINDOWS_ARGV_H
#define SEASTACK_CORE_INTERNAL_WINDOWS_ARGV_H

#include <string>
#include <vector>

namespace seastack {
namespace internal {

/// Encode argv for the Windows C runtime, without an intervening command shell.
/// Backslashes are special only before a quote or at the end of a quoted argument.
inline std::wstring WindowsCommandLine(const std::vector<std::wstring>& argv) {
    std::wstring line;
    for (const auto& arg : argv) {
        if (!line.empty()) line += L' ';
        line += L'"';
        std::size_t slashes = 0;
        for (wchar_t c : arg) {
            if (c == L'\\') {
                ++slashes;
                continue;
            }
            line.append(c == L'"' ? 2 * slashes + 1 : slashes, L'\\');
            line += c;
            slashes = 0;
        }
        line.append(2 * slashes, L'\\');
        line += L'"';
    }
    return line;
}

}  // namespace internal
}  // namespace seastack

#endif  // SEASTACK_CORE_INTERNAL_WINDOWS_ARGV_H
