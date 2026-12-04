#pragma once

#include <cstddef>
#include <cstdint>

namespace aerolab {

constexpr int kLogoIcon32Size = 32;
constexpr int kLogoIcon64Size = 64;
constexpr int kLogoEmblemSize = 192;

const std::uint8_t *logo_icon_32_rgba() noexcept;
const std::uint8_t *logo_icon_64_rgba() noexcept;
const std::uint8_t *logo_emblem_rgba() noexcept;

std::size_t logo_icon_32_bytes() noexcept;
std::size_t logo_icon_64_bytes() noexcept;
std::size_t logo_emblem_bytes() noexcept;

} // namespace aerolab
