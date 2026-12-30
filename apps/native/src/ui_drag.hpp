#pragma once

#include <imgui_internal.h>
#include <cmath>

namespace aerolab {

// ImGui records maximum drag distance only on frames with the button down.
// A quick movement can arrive in the same frame as the button-up event.
inline bool released_drag(ImGuiMouseButton button) {
    const auto &io = ImGui::GetIO();
    if (!io.MouseReleased[button] || !ImGui::IsMousePosValid()) return false;
    const auto origin = io.MouseClickedPos[button];
    return ImGui::IsMouseDragPastThreshold(button) ||
           std::hypot(io.MousePos.x - origin.x, io.MousePos.y - origin.y) >= io.MouseDragThreshold;
}

inline bool item_dragging_left() {
    return (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left)) ||
           (ImGui::IsItemDeactivated() && released_drag(ImGuiMouseButton_Left));
}

} // namespace aerolab
