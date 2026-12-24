// Copyright 2026 FineNav contributors. Licensed under Apache-2.0.
#pragma once

#include <cstdint>
#include <vector>

#include <Eigen/Core>

namespace Temperal_voxel_map {

/// Parameters for Concentric Zone Model (CZM) + Regional Ground Plane Fitting (R-GPF),
/// inspired by Patchwork++ (Lee et al., IROS 2022).
struct PolarGroundParams {
    double sensor_height = 0.65;       // Nominal height of sensor/base above ground (m) if robot_z is ground-anchored, set 0
    double min_range = 0.30;           // Ignore self-returns closer than this (m)
    double max_range = 12.0;           // Max segmentation range (m)
    double uprightness_thr = 0.866;    // min |n_z| (~cos(30 deg)) for a valid ground plane
    double max_ground_height_diff = 0.35;  // Max elevation jump above local anchor for a sector plane (m)
    double th_seeds = 0.15;            // Initial seed band above lowest-point-representative (m)
    double th_dist = 0.08;             // Point-to-plane distance threshold for ground inliers (m)
    double max_flatness_var = 0.0025;  // Max smallest eigenvalue lambda_0 (std <= 5cm) for a flat ground plane
    int num_lpr = 15;                  // Number of lowest points used to compute initial LPR seed
    int num_iter = 3;                  // Iterative R-GPF refinement iterations
    int min_sector_points = 5;         // Minimum points in a polar sector to fit a plane
};

/// 3-state semantic label produced by CZM + R-GPF.
enum class PointSemantic : uint8_t {
    kUnlabeled = 0,   // Sector too sparse (< min_sector_points) or out of range — not accused of being an obstacle
    kGround = 1,      // Inlier of a GLE-validated ground plane
    kNonGround = 2,   // Actively rejected (above validated ground plane, or populated sector failed GLE)
};

/// Result of per-frame polar ground segmentation (1-to-1 with input point array).
struct GroundSegResult {
    std::vector<uint8_t> is_ground;    // 1 = GROUND, 0 = otherwise (backwards-compatible view)
    std::vector<uint8_t> labels;       // PointSemantic: 0 = UNLABELED, 1 = GROUND, 2 = NON_GROUND
    double elapsed_ms = 0.0;
};

/// Segment a single scan (already in gravity-aligned map frame) into GROUND vs NON_GROUND
/// using a 4-zone Concentric Zone Model + Iterative Regional Ground Plane Fitting (R-GPF).
///
/// @param pts_map   Points in gravity-aligned map frame (N x 3).
/// @param robot_pos Robot ground-anchor position (x, y, anchor_z) in map frame.
/// @param params    CZM + R-GPF parameters.
GroundSegResult segmentGroundPolar(const std::vector<Eigen::Vector3d>& pts_map,
                                   const Eigen::Vector3d& robot_pos,
                                   const PolarGroundParams& params);

}  // namespace Temperal_voxel_map
