#pragma once

#include <chrono>
#include <cstdint>

namespace Temperal_voxel_map {

struct Voxel {
    using Clock = std::chrono::steady_clock;

    bool occupied{false};
    float z_height{0.0F};
    std::uint32_t ground_hits{0};
    std::uint32_t obstacle_hits{0};
    Clock::time_point last_update{};
};

}  // namespace Temperal_voxel_map
