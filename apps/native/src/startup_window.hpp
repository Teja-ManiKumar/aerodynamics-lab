#pragma once

#include <algorithm>

namespace aerolab {

struct WindowAxis {
    int position;
    int size;
};

// GLFW reports client coordinates. Reserve the native frame on both edges
// in the same coordinate system, after GLFW has applied monitor scaling.
constexpr WindowAxis fit_startup_window_axis(WindowAxis client, WindowAxis work,
                                            int leading_frame, int trailing_frame) {
    const int available = work.size - leading_frame - trailing_frame;
    if (available <= 0 || client.size <= 0) return client;
    const int size = std::min(client.size, available);
    const int first = work.position + leading_frame;
    return {std::clamp(client.position, first, first + (available - size)), size};
}

} // namespace aerolab
