#include <chrono>
#include <cmath>
#include <concepts>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "Temperal_voxel_map/Temperal_voxel_map.hpp"

template <typename T>
concept HasGlobalOccupancyApi = requires(
    const T& map, const finenav::common::Position3D& position) {
    { map.isOccupiedGlobal(position) } -> std::same_as<bool>;
    map.globalMap();
};

static_assert(!HasGlobalOccupancyApi<Temperal_voxel_map::TemperalVoxelMap>);

namespace {

sensor_msgs::msg::PointCloud2 pointCloud(const std::vector<Eigen::Vector3d>& points) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = "map";
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(points.size());
    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(msg, "z");
    for (const auto& point : points) {
        *ix = static_cast<float>(point.x());
        *iy = static_cast<float>(point.y());
        *iz = static_cast<float>(point.z());
        ++ix;
        ++iy;
        ++iz;
    }
    return msg;
}

sensor_msgs::msg::PointCloud2 onePointCloud(const std::string& frame,
                                            float x, float y, float z) {
    sensor_msgs::msg::PointCloud2 msg;
    msg.header.frame_id = frame;
    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2FieldsByString(1, "xyz");
    modifier.resize(1);
    sensor_msgs::PointCloud2Iterator<float> ix(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iy(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iz(msg, "z");
    *ix = x;
    *iy = y;
    *iz = z;
    return msg;
}

Temperal_voxel_map::TemperalVoxelMap configuredMap() {
    Temperal_voxel_map::TemperalVoxelMap map;
    Temperal_voxel_map::Params cfg;
    cfg.map_length = 10.0;
    cfg.resolution = 1.0;
    cfg.input_frame = "base_link";
    cfg.map_frame = "map";
    cfg.decay_time_sec = 1.0;
    map.configure(cfg);
    return map;
}

finenav::core::RobotState identityState() {
    finenav::core::RobotState state;
    state.pose.orientation.w = 1.0;
    return state;
}

TEST(TemperalVoxelMap, InsertsCloudAlreadyInMapFrame) {
    auto map = configuredMap();
    const auto now = Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{};
    map.insertPointCloud(onePointCloud("map", 1.0F, 2.0F, 3.0F), identityState(), now);

    EXPECT_TRUE(map.isOccupied({1.0, 2.0, 3.0}));
    EXPECT_EQ(map.occupiedCellCount(), 1U);
}

TEST(TemperalVoxelMap, TransformsCloudFromInputFrameUsingRobotStatePose) {
    auto map = configuredMap();
    auto state = identityState();
    state.pose.position.x = 2.0;
    state.pose.position.y = 3.0;
    state.pose.orientation.w = std::sqrt(0.5);
    state.pose.orientation.z = std::sqrt(0.5);
    const auto now = Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{};

    map.insertPointCloud(onePointCloud("base_link", 1.0F, 0.0F, 0.0F), state, now);

    EXPECT_TRUE(map.isOccupied({2.0, 4.0, 0.0}));
}

TEST(TemperalVoxelMap, RejectsUnexpectedCloudFrame) {
    auto map = configuredMap();
    map.insertPointCloud(onePointCloud("camera_link", 1.0F, 2.0F, 3.0F), identityState(),
                         Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{});

    EXPECT_EQ(map.occupiedCellCount(), 0U);
}

TEST(TemperalVoxelMap, PrunesCellsPastConfiguredLifetime) {
    auto map = configuredMap();
    const auto t0 = Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{};
    map.insertPointCloud(onePointCloud("map", 1.0F, 2.0F, 3.0F), identityState(), t0);

    map.pruneExpiredCells(t0 + std::chrono::milliseconds(1100));

    EXPECT_FALSE(map.isOccupied({1.0, 2.0, 3.0}));
    EXPECT_EQ(map.occupiedCellCount(), 0U);
}

TEST(TemperalVoxelMap, UpdatesActiveIndicesWhenWindowRolls) {
    auto map = configuredMap();
    const auto t0 = Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{};
    map.insertPointCloud(onePointCloud("map", 1.0F, 0.0F, 0.0F), identityState(), t0);

    map.shiftWindowTo({3.0, 0.0, 0.0});
    EXPECT_TRUE(map.isOccupied({1.0, 0.0, 0.0}));
    EXPECT_EQ(map.occupiedCellCount(), 1U);

    map.pruneExpiredCells(t0 + std::chrono::milliseconds(1100));
    EXPECT_EQ(map.occupiedCellCount(), 0U);
}

TEST(TemperalVoxelMap, SupportsIndependentMapHeight) {
    Temperal_voxel_map::TemperalVoxelMap map;
    Temperal_voxel_map::Params params;
    params.map_length = 10.0;
    params.map_height = 4.0;
    params.resolution = 0.2;
    params.decay_time_sec = 1.0;
    map.configure(params);

    const auto bounds = map.getWindowBounds();
    EXPECT_NEAR(bounds.max.x - bounds.min.x, 10.0, 0.25);
    EXPECT_NEAR(bounds.max.z - bounds.min.z, 4.0, 0.25);
    EXPECT_TRUE(map.isInside({4.0, 0.0, 1.5}));
    EXPECT_FALSE(map.isInside({0.0, 0.0, 3.0}));
}

TEST(TemperalVoxelMap, ForEachOccupiedVisitsActiveVoxels) {
    auto map = configuredMap();
    const auto t0 = Temperal_voxel_map::TemperalVoxelMap::Clock::time_point{};
    map.insertPointCloud(onePointCloud("map", 1.0F, 2.0F, 3.0F), identityState(), t0);

    std::size_t count = 0;
    finenav::common::Position3D visited{};
    map.forEachOccupied([&](const finenav::common::Position3D& p) {
        ++count;
        visited = p;
    });
    EXPECT_EQ(count, 1U);
    EXPECT_NEAR(visited.x, 1.0, 1e-6);
    EXPECT_NEAR(visited.y, 2.0, 1e-6);
    EXPECT_NEAR(visited.z, 3.0, 1e-6);

    map.pruneExpiredCells(t0 + std::chrono::milliseconds(1100));
    count = 0;
    map.forEachOccupied([&](const finenav::common::Position3D&) { ++count; });
    EXPECT_EQ(count, 0U);
}


TEST(TemperalVoxelMap, GroundFilterRemovesTenDegreeRampAndKeepsSideRailings) {
    Temperal_voxel_map::TemperalVoxelMap map;
    Temperal_voxel_map::Params cfg;
    cfg.map_length = 10.0;
    cfg.map_height = 4.0;
    cfg.resolution = 0.1;
    cfg.ground_filter_enabled = true;
    cfg.sensor_height = 0.125;
    cfg.ground_uprightness_thr = 0.94;
    cfg.ground_th_dist = 0.08;
    cfg.ground_min_sector_points = 5;
    map.configure(cfg);
    ASSERT_TRUE(map.groundFilterEnabled());

    std::vector<Eigen::Vector3d> points;
    constexpr double slope = 0.1763269807;
    for (int i = 0; i < 10; ++i) {
        const double x = 0.63 + 0.02 * i;
        const double y = 0.08 + 0.02 * i;
        points.emplace_back(x, y, slope * x);
        points.emplace_back(x, y + 0.30, slope * x + 0.65);
    }

    auto state = identityState();
    state.pose.position.z = 0.125;
    map.insertPointCloud(pointCloud(points), state);

    for (int i = 0; i < 10; ++i) {
        const double x = 0.63 + 0.02 * i;
        const double y = 0.08 + 0.02 * i;
        EXPECT_FALSE(map.isOccupied({x, y, slope * x}));
        EXPECT_TRUE(map.isOccupied({x, y + 0.30, slope * x + 0.65}));
    }
}

TEST(TemperalVoxelMap, GroundFilterRescuesWallAdjacentRampEdges) {
    Temperal_voxel_map::TemperalVoxelMap map;
    Temperal_voxel_map::Params cfg;
    cfg.map_length = 10.0;
    cfg.map_height = 4.0;
    cfg.resolution = 0.05;
    cfg.ground_filter_enabled = true;
    cfg.sensor_height = 0.0;
    cfg.ground_uprightness_thr = 0.94;
    cfg.ground_th_dist = 0.08;
    cfg.ground_min_sector_points = 5;
    map.configure(cfg);

    std::vector<Eigen::Vector3d> points;
    constexpr double slope = 0.1763269807;
    for (double x = 0.50; x <= 3.50; x += 0.025) {
        for (double y = -0.25; y <= 0.25; y += 0.025) {
            points.emplace_back(x, y, slope * x);
        }
        for (double y : {-0.35, -0.325, -0.30, -0.28, 0.28, 0.30, 0.325, 0.35}) {
            for (double z = slope * x + 0.15; z <= slope * x + 0.90; z += 0.05)
                points.emplace_back(x, y, z);
        }
    }
    auto state = identityState();
    state.pose.position.z = 0.0;
    map.insertPointCloud(pointCloud(points), state);

    int edge_occupied = 0;
    int edge_count = 0;
    for (double x = 0.50; x <= 3.50; x += 0.025) {
        for (double y : {-0.25, -0.225, -0.20, -0.175, 0.175, 0.20, 0.225, 0.25}) {
            ++edge_count;
            edge_occupied += map.isOccupied({x, y, slope * x});
        }
    }
    int wall_occupied = 0;
    for (double x : {0.60, 1.00, 2.00, 3.00, 3.40}) {
        for (double y : {-0.35, -0.30, 0.30, 0.35})
            wall_occupied += map.isOccupied({x, y, slope * x + 0.50});
    }
    EXPECT_LE(edge_occupied, static_cast<int>(std::floor(0.10 * edge_count)));
    EXPECT_GT(wall_occupied, 0);
}

TEST(TemperalVoxelMap, GroundFilterCatchesFloatingTabletopAndIgnoresSparseSector) {
    Temperal_voxel_map::TemperalVoxelMap map;
    Temperal_voxel_map::Params cfg;
    cfg.map_length = 10.0;
    cfg.map_height = 4.0;
    cfg.resolution = 0.1;
    cfg.ground_filter_enabled = true;
    cfg.sensor_height = 0.125;
    cfg.ground_uprightness_thr = 0.94;
    cfg.ground_th_dist = 0.08;
    cfg.ground_min_sector_points = 5;
    map.configure(cfg);

    std::vector<Eigen::Vector3d> points;
    points.emplace_back(0.83, 0.23, 0.65);
    points.emplace_back(0.87, 0.23, 0.65);
    points.emplace_back(0.91, 0.23, 0.65);
    points.emplace_back(0.85, 0.27, 0.65);
    points.emplace_back(0.89, 0.27, 0.65);
    points.emplace_back(-1.40, 1.00, 0.0);
    points.emplace_back(-1.42, 1.03, 0.0);
    points.emplace_back(-1.44, 1.06, 0.0);

    auto state = identityState();
    state.pose.position.z = 0.125;
    map.insertPointCloud(pointCloud(points), state);

    std::size_t occupied = 0;
    bool tabletop_occupied = false;
    map.forEachOccupied([&](const auto& p) {
        ++occupied;
        tabletop_occupied |= p.x > 0.7 && p.x < 1.1 && p.y > 0.1 && p.y < 0.4 && p.z > 0.5;
    });
    EXPECT_GT(occupied, 0U);
    EXPECT_TRUE(tabletop_occupied);
    EXPECT_FALSE(map.isOccupied({-1.40, 1.00, 0.0}));
    EXPECT_FALSE(map.isOccupied({-1.42, 1.03, 0.0}));
    EXPECT_FALSE(map.isOccupied({-1.44, 1.06, 0.0}));
}

}  // namespace
