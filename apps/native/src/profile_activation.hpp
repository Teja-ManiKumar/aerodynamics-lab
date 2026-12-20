#pragma once

#ifdef _WIN32
#include <windows.h>
#include <cstdint>
#include <cwchar>
#include <filesystem>
#include <iterator>
#include <string>

namespace aerolab {

// A named auto-reset event is both the profile's lifetime marker and its
// activation mailbox. Only the primary polls it, on the GLFW event thread.
class ProfileActivation {
public:
    enum class Result { primary, notified, failed };

    ProfileActivation() = default;
    ProfileActivation(const ProfileActivation&) = delete;
    ProfileActivation& operator=(const ProfileActivation&) = delete;
    ~ProfileActivation() {
        if (event_) CloseHandle(event_);
    }

    Result start(const std::filesystem::path &profile) {
        if (event_ || profile.empty()) return Result::failed;
        // Windows path spelling can differ while startup still uses the same
        // directory. Bind activation to the directory object itself.
        const HANDLE directory = CreateFileW(profile.c_str(), 0,
            FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
            OPEN_EXISTING, FILE_FLAG_BACKUP_SEMANTICS, nullptr);
        if (directory == INVALID_HANDLE_VALUE) return Result::failed;

        // NT volume names also resolve directory aliases mounted through a different drive letter.
        constexpr DWORD path_flags = FILE_NAME_NORMALIZED | VOLUME_NAME_NT;
        const DWORD capacity = GetFinalPathNameByHandleW(directory, nullptr, 0, path_flags);
        std::wstring normalized(capacity, L'\0');
        const DWORD length = capacity
            ? GetFinalPathNameByHandleW(directory, normalized.data(), capacity, path_flags) : 0;
        CloseHandle(directory);
        if (length == 0 || length >= capacity) return Result::failed;

        normalized.resize(length);
        std::uint64_t hash = 14695981039346656037ULL;
        for (wchar_t character : normalized) {
            hash ^= static_cast<std::uint16_t>(character);
            hash *= 1099511628211ULL;
        }
        wchar_t name[96]{};
        std::swprintf(name, std::size(name), L"Local\\AerodynamicsLab_Profile_%016llX",
                      static_cast<unsigned long long>(hash));

        HANDLE event = CreateEventW(nullptr, FALSE, FALSE, name);
        if (!event) return Result::failed;
        if (GetLastError() == ERROR_ALREADY_EXISTS) {
            const bool sent = SetEvent(event) != FALSE;
            CloseHandle(event);
            return sent ? Result::notified : Result::failed;
        }
        event_ = event;
        return Result::primary;
    }

    bool requested() const {
        return event_ && WaitForSingleObject(event_, 0) == WAIT_OBJECT_0;
    }

private:
    HANDLE event_ = nullptr;
};
} // namespace aerolab
#endif
