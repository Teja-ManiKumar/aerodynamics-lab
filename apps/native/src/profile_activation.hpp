#pragma once

#ifdef _WIN32
#include <windows.h>
#include <cstdint>
#include <cwchar>
#include <string_view>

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

    Result start(std::u8string_view profile) {
        if (event_ || profile.empty()) return Result::failed;
        std::uint64_t hash = 14695981039346656037ULL;
        for (unsigned char c : profile) {
            hash ^= c;
            hash *= 1099511628211ULL;
        }
        wchar_t name[96]{};
        std::swprintf(name, 96, L"Local\\AerodynamicsLab_Activate_%016llX",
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
