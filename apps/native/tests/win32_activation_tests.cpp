// A different GLFW instance can use the same property name on an active
// Win32 window. Use a live local pointer as a safe, observable stand-in.
#define GLFW_INCLUDE_NONE
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3.h>
#include <GLFW/glfw3native.h>
#include <cstdio>
#include <string>
#include "../src/profile_activation.hpp"

namespace {
bool check_profile_activation(GLFWwindow* window) {
    using Activation = aerolab::ProfileActivation;
    using Result = Activation::Result;
    const auto suffix = std::to_string(GetCurrentProcessId());
    const std::u8string id(suffix.begin(), suffix.end());
    const auto primary = u8"activation-test/main-" + id;
    const auto another = u8"activation-test/other-" + id;
    Activation other;
    if (other.start(another) != Result::primary) return false;
    {
        Activation owner;
        if (owner.start(primary) != Result::primary || owner.requested()) return false;
        for (int i = 0; i < 20; ++i) {
            Activation secondary;
            if (secondary.start(primary) != Result::notified || other.requested()) return false;
            if (!owner.requested() || owner.requested() || secondary.requested()) return false;
        }
        glfwIconifyWindow(window);
        glfwPollEvents();
        if (!IsIconic(glfwGetWin32Window(window))) return false;
        Activation restore;
        if (restore.start(primary) != Result::notified || !owner.requested()) return false;
        glfwRestoreWindow(window);
        glfwPollEvents();
        if (IsIconic(glfwGetWin32Window(window))) return false;
    }
    Activation replacement;
    return replacement.start(primary) == Result::primary && !replacement.requested();
}


bool check_activation(GLFWwindow* window, HWND other) {
    HWND own = glfwGetWin32Window(window);
    HANDLE property = GetPropW(own, L"GLFW");
    if (!property || !SetPropW(other, L"GLFW", property)) return false;
    ShowWindow(other, SW_SHOWNOACTIVATE);
    SetActiveWindow(other);
    glfwPollEvents();
    if (GetActiveWindow() != other || (GetKeyState(VK_LSHIFT) & 0x8000)) return false;

    // A down message without the physical key held triggers GLFW's sticky
    // modifier workaround. It must only run for the exact active HWND.
    SendMessageW(own, WM_KEYDOWN, VK_SHIFT, 1 | (0x2a << 16));
    if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) != GLFW_PRESS) return false;
    glfwPollEvents();
    if (GetActiveWindow() != other) return false;
    if (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) != GLFW_PRESS) {
        std::fputs("Unrelated active HWND released a local modifier\n", stderr);
        return false;
    }
    SetActiveWindow(own);
    glfwPollEvents();
    return GetActiveWindow() == own &&
           glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_RELEASE;
}
}

int main() {
    if (!glfwInit()) return 1;
    glfwWindowHint(GLFW_CLIENT_API, GLFW_NO_API);
    glfwWindowHint(GLFW_FOCUSED, GLFW_FALSE);
    GLFWwindow* window = glfwCreateWindow(160, 80, "Activation test", nullptr, nullptr);
    HWND other = CreateWindowExW(0, L"STATIC", L"Other instance", WS_OVERLAPPEDWINDOW,
                                 0, 0, 160, 80, nullptr, nullptr, GetModuleHandleW(nullptr), nullptr);
    const bool ok = window && other && check_activation(window, other) && check_profile_activation(window);
    if (other) {
        RemovePropW(other, L"GLFW");
        DestroyWindow(other);
    }
    glfwTerminate();
    return ok ? 0 : 1;
}
