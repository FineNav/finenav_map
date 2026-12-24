#include "Temperal_voxel_map/Temperal_voxel_map.hpp"

#include <cmath>
#include <limits>

#include <Eigen/Geometry>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace Temperal_voxel_map {

void TemperalVoxelMap::configure(const ConfigType& config) {
    const double resolved_height = config.map_height > 0.0 ? config.map_height : config.map_length;
    const bool shape_changed = !configured_ || map_length_ != config.map_length ||
                               map_height_ != resolved_height ||
                               resolution_ != config.resolution;

    cloud_topic_ = config.cloud_topic;
    input_frame_ = config.input_frame;
    map_frame_ = config.map_frame;
    map_length_ = config.map_length;
    map_height_ = resolved_height;
    resolution_ = config.resolution;
    decay_time_sec_ = config.decay_time_sec;
    ground_filter_enabled_ = config.ground_filter_enabled;
    ground_obstacle_min_hits_ =
        static_cast<std::uint32_t>(std::max<int64_t>(1, config.ground_obstacle_min_hits));
    ground_params_.sensor_height = config.sensor_height;
    ground_params_.uprightness_thr = config.ground_uprightness_thr;
    ground_params_.th_dist = config.ground_th_dist;
    ground_params_.min_sector_points = config.ground_min_sector_points;
    observation_policy_.max_buffer_size =
        config.max_buffer_size > 0
            ? static_cast<std::size_t>(config.max_buffer_size)
            : 0U;
    observation_policy_.observation_keep_time_sec = config.observation_keep_time_sec;
    observation_policy_.source_timeout_sec = config.source_timeout_sec;
    observation_policy_.expected_update_rate_hz = config.expected_update_rate_hz;

    if (shape_changed) {
        grid_.configure(GridMapConfig{
            {map_length_, map_length_, map_height_}, resolution_, {0.0, 0.0, 0.0}});
        active_cells_.clear();
    }
    configured_ = true;

    RCLCPP_INFO(logger_,
                "TemperalVoxelMap configured: topic='%s', frames='%s'/'%s', size=%.2fx%.2fx%.2f m, "
                "resolution=%.3f m, decay=%.2f s",
                cloud_topic_.c_str(), input_frame_.c_str(), map_frame_.c_str(),
                map_length_, map_length_, map_height_, resolution_, decay_time_sec_);
}

void TemperalVoxelMap::selfManage(finenav::core::MapRuntime& runtime) {
    runtime.addObservationSource<sensor_msgs::msg::PointCloud2>(
        "point_cloud", cloud_topic_, rclcpp::SensorDataQoS(), observation_policy_,
        [this](const sensor_msgs::msg::PointCloud2& cloud,
               const rclcpp::Time&, const finenav::core::RobotState& state) {
            insertPointCloud(cloud, state);
        });

    runtime.registerPreUpdateHook([this](const finenav::core::RobotState&) {
        pruneExpiredCells();
    });
}

void TemperalVoxelMap::insertPointCloud(const sensor_msgs::msg::PointCloud2& cloud,
                               const finenav::core::RobotState& state,
                               Clock::time_point now) {
    if (!configured_) {
        RCLCPP_WARN(logger_, "TemperalVoxelMap received a point cloud before configure(); dropping it.");
        return;
    }

    const bool in_map_frame = cloud.header.frame_id == map_frame_;
    const bool in_input_frame = cloud.header.frame_id == input_frame_;
    if (!in_map_frame && !in_input_frame) {
        RCLCPP_WARN(
            logger_,
            "TemperalVoxelMap: dropping cloud in unexpected frame '%s' (expected '%s' or '%s').",
            cloud.header.frame_id.c_str(), input_frame_.c_str(), map_frame_.c_str());
        return;
    }

    Eigen::Quaterniond orientation(
        state.pose.orientation.w, state.pose.orientation.x,
        state.pose.orientation.y, state.pose.orientation.z);
    if (orientation.norm() < std::numeric_limits<double>::epsilon()) {
        orientation = Eigen::Quaterniond::Identity();
    } else {
        orientation.normalize();
    }
    const Eigen::Vector3d translation(
        state.pose.position.x, state.pose.position.y, state.pose.position.z);

    try {
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(cloud, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(cloud, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(cloud, "z");
        if (!ground_filter_enabled_) {
            for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
                if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) ||
                    !std::isfinite(*iter_z)) {
                    continue;
                }
                Eigen::Vector3d point(*iter_x, *iter_y, *iter_z);
                if (in_input_frame) {
                    point = orientation * point + translation;
                }
                insertPoint({point.x(), point.y(), point.z()}, now);
            }
            return;
        }

        std::vector<Eigen::Vector3d> pts_map;
        pts_map.reserve(cloud.width * cloud.height);
        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
            if (!std::isfinite(*iter_x) || !std::isfinite(*iter_y) ||
                !std::isfinite(*iter_z)) {
                continue;
            }
            Eigen::Vector3d point(*iter_x, *iter_y, *iter_z);
            if (in_input_frame) {
                point = orientation * point + translation;
            }
            pts_map.push_back(point);
        }

        const auto result = segmentGroundPolar(pts_map, translation, ground_params_);
        for (std::size_t i = 0; i < pts_map.size(); ++i) {
            const uint8_t lbl = result.labels[i];
            if (lbl == static_cast<uint8_t>(PointSemantic::kUnlabeled)) {
                continue;
            }
            const finenav::common::Position3D pos{pts_map[i].x(), pts_map[i].y(), pts_map[i].z()};
            if (!grid_.isInside(pos)) {
                continue;
            }
            const GridIndex index = grid_.getIndex(pos);
            auto& voxel = grid_.at(index);
            // Reset stale votes if this voxel expired before being pruned.
            if (decay_time_sec_ > 0.0 && voxel.last_update != Clock::time_point{} &&
                std::chrono::duration<double>(now - voxel.last_update).count() > decay_time_sec_) {
                voxel = Voxel{};
            }
            constexpr std::uint32_t kMaxVote = 12;
            if (lbl == static_cast<uint8_t>(PointSemantic::kGround)) {
                if (voxel.ground_hits < kMaxVote) ++voxel.ground_hits;
                if (voxel.obstacle_hits > 0) --voxel.obstacle_hits;
            } else {
                if (voxel.obstacle_hits < kMaxVote) ++voxel.obstacle_hits;
                if (voxel.ground_hits > 0) --voxel.ground_hits;
            }
            voxel.z_height = static_cast<float>(pos.z);
            voxel.last_update = now;
            const bool is_obs = (voxel.obstacle_hits >= ground_obstacle_min_hits_ &&
                                 voxel.obstacle_hits > voxel.ground_hits);
            voxel.occupied = is_obs;
            if (is_obs) {
                active_cells_.insert(index);
            } else {
                active_cells_.erase(index);
            }
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN(logger_, "TemperalVoxelMap: dropping malformed PointCloud2: %s", error.what());
    }
}

void TemperalVoxelMap::insertPoint(const finenav::common::Position3D& position,
                          Clock::time_point now) {
    if (!grid_.isInside(position)) {
        return;
    }
    const GridIndex index = grid_.getIndex(position);
    auto& voxel = grid_.at(index);
    voxel.occupied = true;
    voxel.z_height = static_cast<float>(position.z);
    voxel.last_update = now;
    active_cells_.insert(index);
}

void TemperalVoxelMap::pruneExpiredCells(Clock::time_point now) {
    if (!configured_ || decay_time_sec_ <= 0.0) {
        return;
    }

    for (auto it = active_cells_.begin(); it != active_cells_.end();) {
        const GridIndex index = *it;
        if (!grid_.isInside(index)) {
            it = active_cells_.erase(it);
            continue;
        }

        const Voxel& voxel = grid_.at(index);
        const double age = std::chrono::duration<double>(now - voxel.last_update).count();
        if (!voxel.occupied || age > decay_time_sec_) {
            grid_.at(index) = Voxel{};
            it = active_cells_.erase(it);
        } else {
            ++it;
        }
    }
}

void TemperalVoxelMap::shiftWindowTo(const finenav::common::Position3D& position) {
    const auto old_center = grid_.getWindowCenter();
    const auto resolution = grid_.getResolution();
    const GridIndex shift{
        static_cast<int>(std::lround((position.x - old_center.x) / resolution)),
        static_cast<int>(std::lround((position.y - old_center.y) / resolution)),
        static_cast<int>(std::lround((position.z - old_center.z) / resolution)),
    };
    if (shift == GridIndex{}) {
        return;
    }

    grid_.shiftWindowTo(position);

    std::unordered_set<GridIndex, ActiveIndexHash> shifted_cells;
    shifted_cells.reserve(active_cells_.size());
    for (const auto& old_index : active_cells_) {
        const GridIndex new_index = old_index - shift;
        if (grid_.isInside(new_index) && grid_.at(new_index).occupied) {
            shifted_cells.insert(new_index);
        }
    }
    active_cells_ = std::move(shifted_cells);
}

void TemperalVoxelMap::forEachOccupied(
    const std::function<void(const finenav::common::Position3D&)>& fn) const {
    for (const auto& index : active_cells_) {
        if (grid_.isInside(index) && grid_.at(index).occupied) {
            fn(grid_.getPosition(index));
        }
    }
}

bool TemperalVoxelMap::isOccupied(const finenav::common::Position3D& position) const {
    if (!grid_.isInside(position)) {
        return false;
    }
    return grid_.at(grid_.getIndex(position)).occupied;
}

}  // namespace Temperal_voxel_map
